# GHATGUARD — Bill of Materials (BOM)

Complete component list for **2 identical vehicle nodes** (Vehicle A + Vehicle B), using the fixed hardware specification.

## 1. Active Modules & Core Hardware (Fixed List)

| # | Component | Qty (Total) | Per Node | Key Specification / Role |
|---:|---|---:|---:|---|
| 1 | Raspberry Pi Pico H (RP2040) | 2 | 1 | Dual Cortex-M0+, 133 MHz, 264 KB SRAM, 2 MB Flash, pre-soldered headers |
| 2 | Ai-Thinker RA-02 (SX1278) LoRa module | 2 | 1 | 433 MHz ISM, SPI, +17/+20 dBm PA_BOOST, **3.3 V ONLY** |
| 3 | 433 MHz spring / whip antenna + IPEX-SMA | 2 | 1 | Matched 433 MHz (do NOT transmit without antenna) |
| 4 | u-blox NEO-6M GPS module + ceramic antenna | 2 | 1 | 50-ch GPS, UART 9600 baud, NMEA 0183, 2.5 m CEP |
| 5 | MPU-6050 6-axis IMU breakout | 2 | 1 | 3-axis accel + 3-axis gyro, I2C `0x68` |
| 6 | SSD1306 0.96" I2C OLED display | 2 | 1 | 128×64 monochrome, I2C `0x3C` |
| 7 | Active piezo buzzer (3.3–5 V) | 2 | 1 | Audible CAUTION/DANGER alerts |
| 8 | NPN transistor (`2N2222` or `BC547`) | 2 | 1 | Low-side buzzer driver |
| 9 | 3.7 V protected Li-ion / LiPo battery (≥ 1500 mAh) | 2 | 1 | Built-in PCM protection required |
| 10 | TP4056 protected charging module (DW01A + FS8205A) | 2 | 1 | USB 5 V CC/CV Li-ion charger + discharge cutoff |
| 11 | Ultra-LDO 3.3 V regulator (≥ 500 mA, ≤ 0.3 V dropout) | 2 | 1 | e.g. `AP2112K-3.3` / `MIC5219-3.3` / `HT7833` *(avoid AMS1117-3.3 on 3.7 V Li-ion)* |
| 12 | ON/OFF slide or toggle switch (≥ 1 A) | 2 | 1 | Load isolation during charging |
| 13 | LEDs (5 mm): Red (2), Yellow (2), Green (2) | 6 | 3 | SAFE / CAUTION / DANGER visual warning |
| 14 | Tactile push buttons (momentary) | 4 | 2 | `BTN_MODE` (GP14) and `BTN_ACTION` (GP15) |
| 15 | Tabletop vehicle models | 2 | 1 | Passive rolling chassis for blind-curve tabletop demo (no motors) |

## 2. Supporting Passives & Prototyping Supplies

| Item | Qty | Purpose |
|---|---:|---|
| Resistors `330 Ω` (1/4 W) | 6 | Current limiting for G/Y/R LEDs (~4 mA each) |
| Resistors `1 kΩ` (1/4 W) | 2 | NPN base drive from `GP13` |
| Resistors `10 kΩ` (1/4 W) | 2 | NPN base pull-down (prevents boot chirp) |
| Resistors `4.7 kΩ` (1/4 W) | 4 (optional) | External I2C0 pull-ups if omitted on breakouts |
| Schottky diodes `1N5819` / `SS14` | 2 | `VSYS` backfeed protection alongside USB |
| Electrolytic caps `100 µF` (≥ 10 V) | 2 | Bulk decoupling right at RA-02 VCC/GND |
| Ceramic caps `10 µF` (≥ 10 V) | 2 | Ultra-LDO input decoupling |
| Ceramic caps `100 nF` (0.1 µF) | 8 | High-frequency decoupling (RA-02, regulator, optional button debounce) |
| Diodes `1N4148` | 2 (optional) | Flyback protection if using electromagnetic buzzers |
| Half-size / full breadboards, jumper wires, 2-pin JST connectors | 2 sets | Interconnects and strain relief |
| RA-02 2.0 mm-to-2.54 mm breakout adapter (recommended) | 2 | RA-02 has 2.0 mm pitch castellated pads |

*(Prices vary by Indian vendor; not fabricated here.)*
