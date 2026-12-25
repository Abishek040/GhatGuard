#ifndef GG_CONFIG_H
#define GG_CONFIG_H

#include <stdint.h>

/* ============================================================================
 * GHATGUARD — Project Configuration (RP2040 / Raspberry Pi Pico H)
 * Institution: Ramco Institute of Technology (Dept. of ECE)
 * ============================================================================ */

#define GG_PROJECT_NAME         "GHATGUARD"
#define GG_FIRMWARE_VERSION     "1.0.0"
#define GG_PROTOCOL_VERSION     0x01U

/* Vehicle identity: set at compile time via -DGG_VEHICLE_ID=1 (A) or 2 (B) */
#define GG_VEHICLE_ID_A         1U
#define GG_VEHICLE_ID_B         2U
#ifndef GG_VEHICLE_ID
#define GG_VEHICLE_ID           GG_VEHICLE_ID_A
#endif

/* ============================================================================
 * Verified Raspberry Pi Pico H (RP2040) GPIO Pin Mapping
 * ============================================================================ */

/* SPI0 — Ai-Thinker RA-02 (Semtech SX1278) 433 MHz LoRa Transceiver */
#define GG_LORA_SPI_PORT        spi0
#define GG_LORA_PIN_MISO        16U     /* Physical pin 21: SPI0 RX  */
#define GG_LORA_PIN_CS          17U     /* Physical pin 22: SPI0 CSn (SW CS) */
#define GG_LORA_PIN_SCK         18U     /* Physical pin 24: SPI0 SCK */
#define GG_LORA_PIN_MOSI        19U     /* Physical pin 25: SPI0 TX  */
#define GG_LORA_PIN_RESET       20U     /* Physical pin 26: Active-LOW reset */
#define GG_LORA_PIN_DIO0        21U     /* Physical pin 27: TxDone / RxDone */
#define GG_LORA_SPI_BAUD_HZ     (4U * 1000U * 1000U)

/* I2C0 — Shared bus for MPU6050 (0x68) and SSD1306 0.96" OLED (0x3C) */
#define GG_I2C_PORT             i2c0
#define GG_I2C_PIN_SDA          4U      /* Physical pin 6:  I2C0 SDA */
#define GG_I2C_PIN_SCL          5U      /* Physical pin 7:  I2C0 SCL */
#define GG_I2C_BAUD_HZ          (400U * 1000U)
#define GG_MPU6050_I2C_ADDR     0x68U   /* AD0 pulled LOW */
#define GG_SSD1306_I2C_ADDR     0x3CU   /* SA0 pulled LOW */

/* UART1 — u-blox NEO-6M GPS Module (3.3 V logic compatible) */
#define GG_GPS_UART_PORT        uart1
#define GG_GPS_PIN_TX           8U      /* Physical pin 11: Pico TX -> NEO-6M RX */
#define GG_GPS_PIN_RX           9U      /* Physical pin 12: Pico RX <- NEO-6M TX */
#define GG_GPS_BAUD_RATE        9600U

/* Warning Indicator LEDs (active HIGH through 330 ohm resistor to GND) */
#define GG_LED_GREEN_PIN        10U     /* Physical pin 14: SAFE */
#define GG_LED_YELLOW_PIN       11U     /* Physical pin 15: CAUTION */
#define GG_LED_RED_PIN          12U     /* Physical pin 16: DANGER */

/* Active Buzzer (via NPN low-side driver e.g. 2N2222 / BC547 + 1k base R) */
#define GG_BUZZER_PIN           13U     /* Physical pin 17 */

/* Push Buttons (active LOW to GND, internal RP2040 pull-up enabled) */
#define GG_BTN_MODE_PIN         14U     /* Physical pin 19: Toggle HW/SIM, long=scenario */
#define GG_BTN_ACTION_PIN       15U     /* Physical pin 20: Mute/ack, long=reset/cal */

/* ============================================================================
 * LoRa Radio Parameters (SX1278 / RA-02, 433 MHz ISM Band)
 * ============================================================================ */
#define GG_LORA_FREQ_HZ         433000000UL
#define GG_LORA_TX_POWER_DBM    17      /* Safe PA_BOOST default (+2..+17 dBm) */
#define GG_LORA_SF              7U      /* SF7: fast ToA for V2V alerts */
#define GG_LORA_BW_HZ           125000UL
#define GG_LORA_CR              5U      /* Coding rate 4/5 */
#define GG_LORA_PREAMBLE_LEN    8U
#define GG_LORA_SYNC_WORD       0x12U   /* Private network sync word */
#define GG_LORA_TX_TIMEOUT_MS   250U

/* Slotted TDMA-like half-duplex TX timing (avoids continuous A/B collisions) */
#define GG_TX_PERIOD_MS         500U
#define GG_TX_SLOT_OFFSET_A_MS  0U
#define GG_TX_SLOT_OFFSET_B_MS  250U
#define GG_PEER_STALE_MS        1500U   /* Packet age above this => stale data */
#define GG_PEER_TIMEOUT_MS      3000U   /* No valid packet => comm lost (CAUTION) */
#define GG_GPS_STALE_MS         2500U   /* Local GPS age above this => invalid */

/* ============================================================================
 * Sensor, Uncertainty & Collision Engine Parameters
 * ============================================================================ */
#define GG_GPS_BASE_UERE_M      2.5f    /* NEO-6M standalone CEP baseline (m) */
#define GG_GPS_HDOP_SCALE_M     2.5f    /* sigma_pos = max(BASE, HDOP * SCALE) */
#define GG_GPS_MAX_USABLE_UNC_M 15.0f   /* Above this => insufficient confidence */
#define GG_GPS_MAX_HDOP         6.0f

#define GG_SPEED_MIN_FLOOR_MPS  0.35f   /* Avoid divide-by-zero in ETA intervals */
#define GG_SPEED_BASE_UNC_MPS   0.25f   /* Min speed uncertainty (m/s) */
#define GG_SPEED_REL_UNC        0.08f   /* Fractional speed uncertainty (8%) */

#define GG_VEHICLE_LENGTH_M     4.2f    /* Nominal compact vehicle length (m) */
#define GG_CONFLICT_WIDTH_M     8.0f    /* Blind-curve conflict arc length (m) */
#define GG_EXIT_CLEARANCE_M     5.0f    /* Past conflict zone clearance (m) */

#define GG_COMM_DELAY_NOM_S     0.085f  /* Nominal LoRa SF7 + processing delay (s) */
#define GG_COMM_DELAY_MARGIN_S  0.040f  /* Extra jitter buffer (s) */
#define GG_WARNING_HORIZON_S    10.0f   /* Lookahead warning horizon (s) */
#define GG_DANGER_MIN_ETA_S     3.5f    /* Immediate critical arrival bound (s) */
#define GG_CAUTION_GAP_S        2.5f    /* Interval gap below this => CAUTION */
#define GG_DRIVER_REACTION_S    1.2f    /* Human perception-reaction time (s) */
#define GG_BRAKE_DECEL_MPS2     4.0f    /* Conservative wet ghat braking (m/s^2) */
#define GG_RISK_HOLD_MS         1200U   /* De-escalation hysteresis hold (ms) */

/* IMU risk event thresholds (raw physical units) */
#define GG_IMU_HARD_BRAKE_G     0.45f   /* Longitudinal decel magnitude (g) */
#define GG_IMU_HIGH_YAW_DPS     35.0f   /* Sharp curve angular rate (deg/s) */

/* Conventional fixed-threshold baseline parameters (for comparison only) */
#define GG_BASELINE_CAUTION_M   60.0f
#define GG_BASELINE_DANGER_M    25.0f

/* ============================================================================
 * Loop & UI Timing
 * ============================================================================ */
#define GG_LOOP_PERIOD_MS       50U     /* 20 Hz main control tick */
#define GG_IMU_PERIOD_MS        50U     /* 20 Hz IMU sampling */
#define GG_OLED_PERIOD_MS       200U    /* 5 Hz OLED refresh */
#define GG_LOG_PERIOD_MS        500U    /* 2 Hz CSV telemetry */
#define GG_BTN_DEBOUNCE_MS      35U
#define GG_BTN_LONG_PRESS_MS    1200U

#endif /* GG_CONFIG_H */
