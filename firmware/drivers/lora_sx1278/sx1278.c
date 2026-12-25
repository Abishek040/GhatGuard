#include "sx1278.h"
#include <math.h>
#include <string.h>

float sx1278_time_on_air_s(uint8_t payload_bytes,
                           uint8_t sf,
                           uint32_t bw_hz,
                           uint8_t cr,
                           uint16_t preamble_len,
                           bool crc_enable,
                           bool implicit_header) {
    if (sf < 6U) sf = 6U;
    if (sf > 12U) sf = 12U;
    if (bw_hz == 0U) return 0.0f;
    if (cr < 5U) cr = 5U;
    if (cr > 8U) cr = 8U;

    float t_sym = (float)(1U << sf) / (float)bw_hz;
    float t_preamble = ((float)preamble_len + 4.25f) * t_sym;

    /* Enable low-data-rate optimization when symbol duration > 16 ms */
    float de = (t_sym > 0.016f) ? 1.0f : 0.0f;
    float ih = implicit_header ? 1.0f : 0.0f;
    float crc = crc_enable ? 1.0f : 0.0f;

    float num = 8.0f * (float)payload_bytes - 4.0f * (float)sf + 28.0f + 16.0f * crc - 20.0f * ih;
    float den = 4.0f * ((float)sf - 2.0f * de);
    float term = ceilf(num / den) * (float)(cr);
    if (term < 0.0f) term = 0.0f;

    float payload_sym = 8.0f + term;
    return t_preamble + payload_sym * t_sym;
}

#ifndef GG_HOST_TEST

#include "gg_config.h"
#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"

/* SX1278 LoRa Register Map (Semtech SX1276/77/78/79 Rev 7) */
#define REG_FIFO                 0x00U
#define REG_OP_MODE              0x01U
#define REG_FRF_MSB              0x06U
#define REG_FRF_MID              0x07U
#define REG_FRF_LSB              0x08U
#define REG_PA_CONFIG            0x09U
#define REG_OCP                  0x0BU
#define REG_LNA                  0x0CU
#define REG_FIFO_ADDR_PTR        0x0DU
#define REG_FIFO_TX_BASE_ADDR    0x0EU
#define REG_FIFO_RX_BASE_ADDR    0x0FU
#define REG_FIFO_RX_CURRENT_ADDR 0x10U
#define REG_IRQ_FLAGS            0x12U
#define REG_RX_NB_BYTES          0x13U
#define REG_PKT_SNR_VALUE        0x19U
#define REG_PKT_RSSI_VALUE       0x1AU
#define REG_MODEM_CONFIG_1       0x1DU
#define REG_MODEM_CONFIG_2       0x1EU
#define REG_PREAMBLE_MSB         0x20U
#define REG_PREAMBLE_LSB         0x21U
#define REG_PAYLOAD_LENGTH       0x22U
#define REG_MODEM_CONFIG_3       0x26U
#define REG_SYNC_WORD            0x39U
#define REG_DIO_MAPPING_1        0x40U
#define REG_VERSION              0x42U
#define REG_PA_DAC               0x4DU

/* Operating modes */
#define MODE_LONG_RANGE_MODE     0x80U
#define MODE_LOW_FREQ_MODE       0x08U  /* LF band (< 525 MHz, 433 MHz!) */
#define MODE_SLEEP               0x00U
#define MODE_STDBY               0x01U
#define MODE_TX                  0x03U
#define MODE_RX_CONTINUOUS       0x05U

/* IRQ flags */
#define IRQ_TX_DONE_MASK         0x08U
#define IRQ_PAYLOAD_CRC_ERR_MASK 0x20U
#define IRQ_RX_DONE_MASK         0x40U

/* PA_BOOST */
#define PA_BOOST                 0x80U

static inline void cs_select(void)   { gpio_put(GG_LORA_PIN_CS, 0); }
static inline void cs_deselect(void) { gpio_put(GG_LORA_PIN_CS, 1); }

static uint8_t reg_read(uint8_t addr) {
    uint8_t tx[2] = { (uint8_t)(addr & 0x7FU), 0x00U };
    uint8_t rx[2] = { 0 };
    cs_select();
    spi_write_read_blocking(GG_LORA_SPI_PORT, tx, rx, 2);
    cs_deselect();
    return rx[1];
}

static void reg_write(uint8_t addr, uint8_t val) {
    uint8_t tx[2] = { (uint8_t)(addr | 0x80U), val };
    cs_select();
    spi_write_blocking(GG_LORA_SPI_PORT, tx, 2);
    cs_deselect();
}

static void reg_write_burst(uint8_t addr, const uint8_t *buf, uint8_t len) {
    uint8_t hdr = (uint8_t)(addr | 0x80U);
    cs_select();
    spi_write_blocking(GG_LORA_SPI_PORT, &hdr, 1);
    if (len > 0U) {
        spi_write_blocking(GG_LORA_SPI_PORT, buf, len);
    }
    cs_deselect();
}

static void reg_read_burst(uint8_t addr, uint8_t *buf, uint8_t len) {
    uint8_t hdr = (uint8_t)(addr & 0x7FU);
    cs_select();
    spi_write_blocking(GG_LORA_SPI_PORT, &hdr, 1);
    if (len > 0U) {
        spi_read_blocking(GG_LORA_SPI_PORT, 0x00U, buf, len);
    }
    cs_deselect();
}

static uint8_t bw_to_reg(uint32_t bw_hz) {
    if (bw_hz <= 7800UL)   return 0U;
    if (bw_hz <= 10400UL)  return 1U;
    if (bw_hz <= 15600UL)  return 2U;
    if (bw_hz <= 20800UL)  return 3U;
    if (bw_hz <= 31250UL)  return 4U;
    if (bw_hz <= 41700UL)  return 5U;
    if (bw_hz <= 62500UL)  return 6U;
    if (bw_hz <= 125000UL) return 7U;
    if (bw_hz <= 250000UL) return 8U;
    return 9U; /* 500 kHz */
}

static void set_tx_power(int8_t level_dbm) {
    if (level_dbm > 20) level_dbm = 20;
    if (level_dbm < 2)  level_dbm = 2;

    if (level_dbm > 17) {
        /* +20 dBm mode: OCP 140 mA, PA_DAC high power */
        reg_write(REG_PA_DAC, 0x87U);
        reg_write(REG_OCP, (uint8_t)(0x20U | 0x11U)); /* ~140 mA */
        reg_write(REG_PA_CONFIG, (uint8_t)(PA_BOOST | (level_dbm - 5)));
    } else {
        reg_write(REG_PA_DAC, 0x84U);
        reg_write(REG_OCP, (uint8_t)(0x20U | 0x0BU)); /* 100 mA */
        reg_write(REG_PA_CONFIG, (uint8_t)(PA_BOOST | (level_dbm - 2)));
    }
}

static void hw_reset(void) {
    gpio_put(GG_LORA_PIN_RESET, 0);
    sleep_ms(10);
    gpio_put(GG_LORA_PIN_RESET, 1);
    sleep_ms(10);
}

uint8_t sx1278_read_version(void) {
    return reg_read(REG_VERSION);
}

void sx1278_sleep(sx1278_t *dev) {
    (void)dev;
    reg_write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_LOW_FREQ_MODE | MODE_SLEEP);
}

void sx1278_start_rx(sx1278_t *dev) {
    if (!dev || !dev->initialized) return;
    reg_write(REG_DIO_MAPPING_1, 0x00U); /* DIO0 = RxDone */
    reg_write(REG_FIFO_ADDR_PTR, 0x00U);
    reg_write(REG_IRQ_FLAGS, 0xFFU);
    reg_write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_LOW_FREQ_MODE | MODE_RX_CONTINUOUS);
}

bool sx1278_init(sx1278_t *dev, const sx1278_cfg_t *cfg) {
    if (!dev || !cfg) return false;
    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    dev->last_rssi_dbm = -140;

    spi_init(GG_LORA_SPI_PORT, GG_LORA_SPI_BAUD_HZ);
    spi_set_format(GG_LORA_SPI_PORT, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(GG_LORA_PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(GG_LORA_PIN_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(GG_LORA_PIN_MOSI, GPIO_FUNC_SPI);

    gpio_init(GG_LORA_PIN_CS);
    gpio_set_dir(GG_LORA_PIN_CS, GPIO_OUT);
    cs_deselect();

    gpio_init(GG_LORA_PIN_RESET);
    gpio_set_dir(GG_LORA_PIN_RESET, GPIO_OUT);
    gpio_put(GG_LORA_PIN_RESET, 1);

    gpio_init(GG_LORA_PIN_DIO0);
    gpio_set_dir(GG_LORA_PIN_DIO0, GPIO_IN);
    gpio_pull_down(GG_LORA_PIN_DIO0);

    hw_reset();

    uint8_t ver = sx1278_read_version();
    dev->chip_version = ver;
    if (ver != 0x12U) {
        dev->initialized = false;
        return false;
    }

    /* Enter Sleep in LoRa LF mode before writing configuration registers */
    reg_write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_LOW_FREQ_MODE | MODE_SLEEP);
    sleep_ms(5);

    /* Frequency synthesis: Frf = (freq_hz * 2^19) / 32e6 */
    uint64_t frf = ((uint64_t)cfg->freq_hz << 19) / 32000000ULL;
    reg_write(REG_FRF_MSB, (uint8_t)((frf >> 16) & 0xFFU));
    reg_write(REG_FRF_MID, (uint8_t)((frf >> 8)  & 0xFFU));
    reg_write(REG_FRF_LSB, (uint8_t)(frf & 0xFFU));

    /* FIFO base addresses */
    reg_write(REG_FIFO_TX_BASE_ADDR, 0x00U);
    reg_write(REG_FIFO_RX_BASE_ADDR, 0x00U);

    /* Enable LNA boost */
    reg_write(REG_LNA, (uint8_t)(reg_read(REG_LNA) | 0x03U));

    /* Auto AGC + LDRO if symbol time > 16 ms */
    uint8_t sf = cfg->sf;
    if (sf < 7U) sf = 7U;
    if (sf > 12U) sf = 12U;
    float t_sym = (float)(1U << sf) / (float)cfg->bw_hz;
    uint8_t mc3 = 0x04U; /* AGC auto on */
    if (t_sym > 0.016f) mc3 |= 0x08U; /* LowDataRateOptimize */
    reg_write(REG_MODEM_CONFIG_3, mc3);

    /* ModemConfig1: BW [7:4], CR [3:1], Explicit Header [0]=0 */
    uint8_t bw_reg = bw_to_reg(cfg->bw_hz);
    uint8_t cr_val = (cfg->cr >= 5U && cfg->cr <= 8U) ? (uint8_t)(cfg->cr - 4U) : 1U;
    reg_write(REG_MODEM_CONFIG_1, (uint8_t)((bw_reg << 4) | (cr_val << 1) | 0x00U));

    /* ModemConfig2: SF [7:4], RxPayloadCrcOn [2] */
    uint8_t mc2 = (uint8_t)((sf << 4) | (cfg->crc_enable ? 0x04U : 0x00U));
    reg_write(REG_MODEM_CONFIG_2, mc2);

    /* Preamble length & sync word */
    reg_write(REG_PREAMBLE_MSB, (uint8_t)((cfg->preamble_len >> 8) & 0xFFU));
    reg_write(REG_PREAMBLE_LSB, (uint8_t)(cfg->preamble_len & 0xFFU));
    reg_write(REG_SYNC_WORD, cfg->sync_word);

    /* TX power */
    set_tx_power(cfg->tx_power_dbm);

    /* Standby, then continuous RX */
    reg_write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_LOW_FREQ_MODE | MODE_STDBY);
    dev->initialized = true;
    sx1278_start_rx(dev);
    return true;
}

bool sx1278_transmit(sx1278_t *dev,
                     const uint8_t *data,
                     uint8_t len,
                     uint32_t timeout_ms) {
    if (!dev || !dev->initialized || !data || len == 0U) return false;

    reg_write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_LOW_FREQ_MODE | MODE_STDBY);
    reg_write(REG_DIO_MAPPING_1, 0x40U); /* DIO0 = TxDone */
    reg_write(REG_IRQ_FLAGS, 0xFFU);
    reg_write(REG_FIFO_ADDR_PTR, 0x00U);
    reg_write(REG_PAYLOAD_LENGTH, len);
    reg_write_burst(REG_FIFO, data, len);

    reg_write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_LOW_FREQ_MODE | MODE_TX);

    uint32_t start = to_ms_since_boot(get_absolute_time());
    bool done = false;
    while ((to_ms_since_boot(get_absolute_time()) - start) < timeout_ms) {
        uint8_t irq = reg_read(REG_IRQ_FLAGS);
        if (irq & IRQ_TX_DONE_MASK) {
            reg_write(REG_IRQ_FLAGS, IRQ_TX_DONE_MASK);
            done = true;
            break;
        }
        sleep_us(250);
    }

    if (done) {
        dev->tx_ok++;
    } else {
        dev->tx_timeout++;
    }

    sx1278_start_rx(dev);
    return done;
}

uint8_t sx1278_poll_rx(sx1278_t *dev,
                       uint8_t *buf,
                       uint8_t max_len,
                       int16_t *out_rssi_dbm,
                       float *out_snr_db,
                       bool *out_crc_err) {
    if (out_crc_err) *out_crc_err = false;
    if (!dev || !dev->initialized || !buf || max_len == 0U) return 0U;

    uint8_t irq = reg_read(REG_IRQ_FLAGS);
    if (!(irq & IRQ_RX_DONE_MASK)) {
        return 0U;
    }

    /* Always clear RX IRQ flags */
    reg_write(REG_IRQ_FLAGS, (uint8_t)(IRQ_RX_DONE_MASK | IRQ_PAYLOAD_CRC_ERR_MASK));

    int8_t snr_raw = (int8_t)reg_read(REG_PKT_SNR_VALUE);
    float snr_db = (float)snr_raw * 0.25f;
    uint8_t rssi_raw = reg_read(REG_PKT_RSSI_VALUE);
    /* SX1278 datasheet (Section 5.5.5): LF port (<=525 MHz) RSSI offset = -164 dBm */
    int16_t rssi_dbm = (int16_t)((int16_t)rssi_raw - 164);
    if (snr_db < 0.0f) {
        rssi_dbm = (int16_t)(rssi_dbm + (int16_t)snr_db);
    }
    dev->last_rssi_dbm = rssi_dbm;
    dev->last_snr_db   = snr_db;
    if (out_rssi_dbm) *out_rssi_dbm = rssi_dbm;
    if (out_snr_db)   *out_snr_db   = snr_db;

    if (irq & IRQ_PAYLOAD_CRC_ERR_MASK) {
        dev->rx_crc_err++;
        if (out_crc_err) *out_crc_err = true;
        return 0U;
    }

    uint8_t nb = reg_read(REG_RX_NB_BYTES);
    uint8_t cur = reg_read(REG_FIFO_RX_CURRENT_ADDR);
    reg_write(REG_FIFO_ADDR_PTR, cur);

    uint8_t copy_len = (nb <= max_len) ? nb : max_len;
    reg_read_burst(REG_FIFO, buf, copy_len);
    dev->rx_ok++;
    return copy_len;
}

#endif /* GG_HOST_TEST */
