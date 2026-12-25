# GHATGUARD — Complete Hardware Wiring & Circuit Documentation

> Identical hardware wiring is used for **both Vehicle A (`ID = 1`) and Vehicle B (`ID = 2`)**. Only the flashed firmware image (`ghatguard_vehicle_a.uf2` vs `ghatguard_vehicle_b.uf2`) differs.
>
> **Reference Board:** Original **Raspberry Pi Pico H (RP2040)** — NOT Pico 2 (RP2350).

Related vector schematics:
- [system_block_diagram.svg](../diagrams/system_block_diagram.svg)
- [vehicle_node_schematic.svg](../diagrams/vehicle_node_schematic.svg)
- [power_charging_schematic.svg](../diagrams/power_charging_schematic.svg)
- [pico_h_pinmap.svg](../diagrams/pico_h_pinmap.svg)

---

## 1. Critical Electrical Safety Checks (Datasheet-Verified)

| Module | Supply Range | Logic Level | Key Warning |
|---|---|---|---|
| **Raspberry Pi Pico H (RP2040)** | `VSYS`: 1.8–5.5 V; `3V3(OUT)`: 3.3 V (max 300 mA) | **3.3 V only** | GPIOs are NOT 5 V tolerant. Do NOT tie external 3.3 V regulator output to Pico `3V3(OUT)` (Pin 36). |
| **Ai-Thinker RA-02 (SX1278)** | **2.5–3.7 V** (nominal **3.3 V**) | **3.3 V only** | **NEVER connect to 5 V (`VBUS`).** **ALWAYS attach a 433 MHz antenna before powering TX.** Peak TX current ~120 mA (+20 dBm). |
| **u-blox NEO-6M GPS** | Chip: 2.7–3.6 V (GY-NEO6MV2 breakout has LDO for 3.3–5 V) | **3.3 V TTL UART** | When powered from 3.3 V rail, TX/RX connect directly to Pico UART1 (no divider needed). Peak acquisition ~67 mA. |
| **MPU-6050 IMU** | Chip VDD: 2.375–3.46 V (breakout typically 3.3–5 V) | **3.3 V I2C** | Tie `AD0` to GND → I2C address **`0x68`**. Typical ~3.9 mA. |
| **SSD1306 0.96" OLED** | Logic 1.65–3.3 V (module typically 3.3–5 V) | **3.3 V I2C** | Default address **`0x3C`** (`SA0` = GND). Typical ~15–20 mA. |
| **Active Buzzer (3.3–5 V)** | Powered from `VBAT_SW` (3.0–4.2 V) | Driven via NPN | Never drive directly from RP2040 GPIO; use low-side NPN transistor switch. |

### Why NOT use AMS1117-3.3 on a Single-Cell 3.7 V Li-ion Battery?
- An `AMS1117-3.3` has a dropout voltage of **~1.1–1.2 V**. At nominal battery voltage `3.7 V`, the output sags to `~2.5–2.6 V` — causing SX1278 brown-outs during TX bursts and GPS acquisition resets!
- **Recommended regulator:** Any **ultra-low-dropout (≤ 0.3 V @ 300–600 mA)** 3.3 V LDO such as **`AP2112K-3.3`**, **`MIC5219-3.3`**, or **`HT7833`**, OR a compact **3.3 V buck-boost converter** (e.g., TPS63001 module) rated `≥ 600 mA`.

---

## 2. Current Budget (Per Vehicle Node)

| Subsystem | Typical Active (mA) | Peak Current (mA) | Supply Rail |
|---|---:|---:|---|
| Raspberry Pi Pico H (RP2040 @ 133 MHz) | 25 | 45 | `VSYS` (via Schottky) |
| RA-02 SX1278 (RX / +17 dBm TX burst) | 12 | 120 | `3V3_EXT` |
| u-blox NEO-6M GPS (tracking / acquisition) | 45 | 67 | `3V3_EXT` |
| MPU-6050 IMU (active 6-axis) | 3.9 | 4.5 | `3V3_EXT` |
| SSD1306 0.96" OLED (typical dashboard text) | 12 | 20 | `3V3_EXT` |
| Status LEDs (1 active @ ~4 mA) | 4 | 10 | RP2040 GPIO (`330 Ω`) |
| Active Buzzer (intermittent DANGER alert) | 0 | 30 | `VBAT_SW` via NPN |
| **Total Node Budget** | **~102 mA** | **~297 mA** | `3V3_EXT` peak **~212 mA** |

With a **1500 mAh** protected 3.7 V Li-ion cell, estimated continuous runtime is roughly **10–13 hours** (simulation/estimate; measure actual current with a multimeter during hardware testing).

---

## 3. Master Pin-to-Pin Wiring Table (Vehicle A & Vehicle B)

### 3.1 LoRa Module — Ai-Thinker RA-02 (SX1278, SPI0)

| Pico H Pin | Pico GPIO | Function | RA-02 Pin | Notes |
|---:|---|---|---|---|
| 21 | **GP16** | `SPI0 RX` (MISO) | **MISO** (Pin 10) | Direct 3.3 V |
| 22 | **GP17** | `SPI0 CSn` (SW CS) | **NSS** (Pin 15) | Active LOW |
| 24 | **GP18** | `SPI0 SCK` | **SCK** (Pin 12) | 4 MHz SPI clock |
| 25 | **GP19** | `SPI0 TX` (MOSI) | **MOSI** (Pin 11) | Direct 3.3 V |
| 26 | **GP20** | GPIO Output | **RST** (Pin 4) | Active-LOW hardware reset |
| 27 | **GP21** | GPIO Input | **DIO0** (Pin 5) | TxDone / RxDone status |
| — | — | Power | **VCC** (Pin 3) | **`3V3_EXT` ONLY!** Add `100 µF` + `100 nF` decoupling right at pins |
| 23/28 | `GND` | Ground | **GND** (Pins 1,2,9,16) | Connect all GND pins to common ground plane |
| — | — | RF Antenna | **ANT** (IPEX / pad) | **433 MHz antenna MUST be attached before TX** |

### 3.2 Shared I2C0 Bus — MPU6050 IMU (`0x68`) + SSD1306 OLED (`0x3C`)

| Pico H Pin | Pico GPIO | Function | MPU6050 Pin | SSD1306 OLED Pin | Notes |
|---:|---|---|---|---|---|
| 6 | **GP4** | `I2C0 SDA` | `SDA` | `SDA` | 400 kHz Fast-Mode I2C |
| 7 | **GP5** | `I2C0 SCL` | `SCL` | `SCL` | Firmware enables internal pull-up; add external `4.7 kΩ` to `3V3_EXT` if breakouts omit them |
| — | — | Power | `VCC` | `VCC` | `3V3_EXT` |
| 8 | `GND` | Ground | `GND` + `AD0` | `GND` | Tying `AD0=GND` locks MPU6050 to `0x68` (no conflict with OLED `0x3C`) |

### 3.3 GPS Module — u-blox NEO-6M (UART1, 9600 baud)

| Pico H Pin | Pico GPIO | Function | NEO-6M Pin | Notes |
|---:|---|---|---|---|
| 11 | **GP8** | `UART1 TX` | **RX** | Crossed TX → RX (3.3 V logic) |
| 12 | **GP9** | `UART1 RX` | **TX** | Crossed RX ← TX (3.3 V logic) |
| — | — | Power | **VCC** | `3V3_EXT` (if GY-NEO6MV2 drops voltage via onboard LDO, verify `≥ 3.0 V` at chip; otherwise feed `VBAT_SW` 3.7–4.2 V *only* on modules with an onboard 3.3 V regulator and check logic pull-up stays ≤ 3.6 V) |
| 13 | `GND` | Ground | **GND** | Common ground; mount ceramic patch antenna facing sky |

### 3.4 Warning LEDs (Active HIGH)

| Pico H Pin | Pico GPIO | Component Path | Meaning |
|---:|---|---|---|
| 14 | **GP10** | `GP10` → **`330 Ω`** → Green LED anode → cathode → `GND` | **SAFE** (~3.9 mA @ Vf=2.0 V) |
| 15 | **GP11** | `GP11` → **`330 Ω`** → Yellow LED anode → cathode → `GND` | **CAUTION** (~3.9 mA @ Vf=2.0 V) |
| 16 | **GP12** | `GP12` → **`330 Ω`** → Red LED anode → cathode → `GND` | **DANGER** (~4.5 mA @ Vf=1.8 V) |

### 3.5 Active Buzzer Driver (NPN Low-Side Switch)

| Connection | Component / Value | Purpose |
|---|---|---|
| `GP13` (Pin 17) → `R_B` → NPN Base | `R_B = 1 kΩ`, NPN = `2N2222` / `BC547` | Limits GPIO base current to ~2.6 mA |
| NPN Base → `R_PD` → `GND` | `R_PD = 10 kΩ` | Prevents unintended buzzer chirps during RP2040 reset/BOOTSEL |
| `VBAT_SW` → Buzzer `(+)` | 3.3–5 V active piezo buzzer | Keeps buzzer load off clean `3V3_EXT` RF rail |
| Buzzer `(−)` → NPN Collector | — | Low-side switched sink |
| NPN Emitter → `GND` | — | Common ground return |

*(Note: For a piezo active buzzer with internal oscillator, inductive kickback is minimal; if using an electromagnetic buzzer, add a `1N4148` flyback diode across the buzzer terminals with cathode to `VBAT_SW`.)*

### 3.6 Push Buttons (Active LOW, Internal RP2040 Pull-Up)

| Pico H Pin | Pico GPIO | Connection | Short Press | Long Press (≥ 1.2 s) |
|---:|---|---|---|---|
| 19 | **GP14** | `GP14` → Tactile Switch `BTN_MODE` → `GND` | Toggle **HW ↔ SIM** mode | Cycle simulation scenario `0..5` |
| 20 | **GP15** | `GP15` → Tactile Switch `BTN_ACTION` → `GND` | Mute / Acknowledge buzzer | Reset stats & re-calibrate IMU |

*(Optional hardware debounce: `100 nF` ceramic capacitor across each button to `GND`.)*

### 3.7 Power, Charging & Grounding

| Stage | From | To | Notes |
|---|---|---|---|
| Battery | 3.7 V Protected Li-ion `(+)` / `(−)` | TP4056 `B+` / `B−` | **Double-check polarity before connecting!** |
| Switch | TP4056 `OUT+` | ON/OFF Switch COM | Switch **OFF** during USB charging |
| Pico Power | Switch NO → `1N5819`/`SS14` Schottky (anode→cathode) | Pico **`VSYS` (Pin 39)** | Prevents backfeeding battery when Pico USB is plugged into laptop |
| Ext 3.3 V Reg | Switch NO | Ultra-LDO `VIN` (+ `10 µF` to GND) | Use `AP2112K-3.3` / `MIC5219-3.3` (≥ 500 mA, ≤ 0.3 V dropout) |
| Clean 3.3 V Rail | Ultra-LDO `VOUT` (+ `100 µF` + `100 nF`) | **`3V3_EXT`** bus | Feeds RA-02, NEO-6M, MPU6050, SSD1306 only |
| Common Ground | TP4056 `OUT−` | Pico `GND` (Pin 38) & all module GNDs | Star-ground near regulator output cap to reduce RF/buzzer noise |

---

## 4. Unused / Spare GPIOs (Available for Future Expansion)

`GP0`, `GP1`, `GP2`, `GP3`, `GP6`, `GP7`, `GP22`, `GP26 (ADC0 — future battery voltage divider!)`, `GP27 (ADC1)`, `GP28 (ADC2)`.
