#ifndef SX1278_H
#define SX1278_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Semtech SX1278 / Ai-Thinker RA-02 (433 MHz) LoRa Driver for RP2040
 *
 * Voltage warning: RA-02 supply MUST be 3.3 V (2.5-3.7 V max). Logic pins
 * are NOT 5 V tolerant. Connect directly to RP2040 3.3 V GPIO only.
 * Always attach a 433 MHz antenna BEFORE transmitting.
 * ============================================================================ */

typedef struct {
    uint32_t freq_hz;       /* e.g. 433000000 */
    int8_t   tx_power_dbm;  /* +2..+17 (safe PA_BOOST), up to +20 with OCP */
    uint8_t  sf;            /* Spreading factor: 7..12 */
    uint32_t bw_hz;         /* Bandwidth: 125000, 250000, 500000 */
    uint8_t  cr;            /* Coding rate denom: 5..8 (4/5..4/8) */
    uint16_t preamble_len;  /* e.g. 8 */
    uint8_t  sync_word;     /* e.g. 0x12 (private) */
    bool     crc_enable;    /* Hardware payload CRC */
} sx1278_cfg_t;

typedef struct {
    bool     initialized;
    uint8_t  chip_version;
    uint32_t tx_ok;
    uint32_t tx_timeout;
    uint32_t rx_ok;
    uint32_t rx_crc_err;
    int16_t  last_rssi_dbm;
    float    last_snr_db;
    sx1278_cfg_t cfg;
} sx1278_t;

/* Pure math helper: LoRa packet Time-on-Air in seconds (Semtech AN1200.13) */
float sx1278_time_on_air_s(uint8_t payload_bytes,
                           uint8_t sf,
                           uint32_t bw_hz,
                           uint8_t cr,
                           uint16_t preamble_len,
                           bool crc_enable,
                           bool implicit_header);

#ifndef GG_HOST_TEST
/* Initialize SPI0 pins, reset RA-02, verify version 0x12, configure LoRa modem */
bool sx1278_init(sx1278_t *dev, const sx1278_cfg_t *cfg);

/* Enter continuous receive mode */
void sx1278_start_rx(sx1278_t *dev);

/* Blocking transmit with timeout (returns to continuous RX afterwards) */
bool sx1278_transmit(sx1278_t *dev,
                     const uint8_t *data,
                     uint8_t len,
                     uint32_t timeout_ms);

/* Non-blocking poll for a received packet.
 * Returns number of payload bytes copied (0 if none or CRC error). */
uint8_t sx1278_poll_rx(sx1278_t *dev,
                       uint8_t *buf,
                       uint8_t max_len,
                       int16_t *out_rssi_dbm,
                       float *out_snr_db,
                       bool *out_crc_err);

/* Put modem into low-power sleep */
void sx1278_sleep(sx1278_t *dev);

/* Read current silicon version register (expected: 0x12) */
uint8_t sx1278_read_version(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SX1278_H */
