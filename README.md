# GHATGUARD

**Uncertainty-Aware Adaptive Collision Warning for Blind Ghat Curves Using Low-Cost Embedded Nodes and LoRa Communication**

![Platform](https://img.shields.io/badge/MCU-Raspberry%20Pi%20Pico%20H%20(RP2040)-c51a4a)
![Radio](https://img.shields.io/badge/Radio-SX1278%20LoRa%20433%20MHz-d84315)
![SDK](https://img.shields.io/badge/SDK-Pico%20SDK%202.1.1-1565c0)
![Tests](https://img.shields.io/badge/Host%20Tests-62%2F62%20passed-2e7d32)
![License](https://img.shields.io/badge/License-MIT-blue)

- **Institution:** Ramco Institute of Technology, Rajapalayam — Dept. of Electronics and Communication Engineering
- **Supervisor:** Dr. V. Krishna Meera, Associate Professor
- **Team:** Sam JS (`953623106084`), Murugesh A B (`953623106068`), Karthik M (`953623106301`)
- **Hardware:** 2 × **Raspberry Pi Pico H (RP2040)** *(original RP2040, not Pico 2)*, Ai-Thinker RA-02 SX1278 (433 MHz), u-blox NEO-6M GPS, MPU-6050 IMU, SSD1306 0.96" OLED, G/Y/R LEDs, active buzzer (NPN driver), 3.7 V protected Li-ion + TP4056 + ultra-LDO 3.3 V regulator.

> **Scientific Disclosure:** Firmware compiles cleanly for RP2040 (`80.3 KB` flash, `6.7 KB` RAM) and passes `62/62` native host C unit tests. All performance charts and Monte Carlo metrics in `simulation/` are **synthetic simulation results**, **not** physical outdoor field measurements. Hardware bring-up and field trials are pending on physical boards.

---

## System Overview

![GHATGUARD Two-Vehicle Blind Ghat-Curve System Block Diagram](hardware/diagrams/system_block_diagram.svg)

Two vehicles approaching a blind ghat-road hairpin bend exchange compact **40-byte CRC-16 protected telemetry packets** directly over **433 MHz LoRa** (no cellular network or roadside infrastructure required). Each node computes **arrival-time intervals** $[t_{\text{low}}, t_{\text{high}}]$ that explicitly propagate:

- **GPS position uncertainty** (`HDOP` & NEO-6M CEP baseline)
- **Speed uncertainty** and IMU events (`hard_brake`, `high_yaw_rate`)
- **LoRa airtime delay** (`82.18 ms` at SF7 / 125 kHz / CR 4/5) and **packet age**
- **Fail-safe rule:** Missing, stale (`> 1.5 s`), timed-out (`> 3.0 s`), invalid GPS, or high-uncertainty (`σ_pos > 15 m`) states **never** produce an unjustified `SAFE` indication — they escalate to `CAUTION`.

---

## Hardware Schematics & Pinout

### Complete Vehicle Node Wiring Schematic (Identical for A & B)
![GHATGUARD Vehicle Node Wiring Schematic](hardware/diagrams/vehicle_node_schematic.svg)

### Power, TP4056 Protected Charging & 3.3 V Ultra-LDO Regulation
![GHATGUARD Power and Charging Schematic](hardware/diagrams/power_charging_schematic.svg)

### Raspberry Pi Pico H (RP2040) Verified 40-Pin Map
![Raspberry Pi Pico H Pin Mapping](hardware/diagrams/pico_h_pinmap.svg)

> **Critical Hardware Safety Rules**
> - **NEVER supply 5 V (`VBUS`) to RA-02 SX1278** (max 3.7 V; logic is NOT 5 V tolerant).
> - **ALWAYS attach a 433 MHz antenna to RA-02** before transmitting.
> - Use an **ultra-low-dropout 3.3 V regulator** (`AP2112K-3.3` / `MIC5219-3.3`, ≥ 500 mA, ≤ 0.3 V dropout) — do **not** use `AMS1117-3.3` on a single-cell 3.7 V Li-ion battery.
> - **NEVER tie external `3V3_EXT` to Pico `3V3(OUT)` (Pin 36).**
> - Turn the ON/OFF switch **OFF** while charging via TP4056.

Full pin-to-pin tables and BOM: [pin_mapping_and_wiring.md](hardware/wiring/pin_mapping_and_wiring.md) | [bill_of_materials.md](hardware/bom/bill_of_materials.md).

---

## Uncertainty-Aware Collision Warning Algorithm

![GHATGUARD Collision Warning Flowchart](hardware/diagrams/algorithm_flowchart.svg)

Full mathematical formulation, ENU curve projection, and protocol details: [mathematical_model.md](docs/mathematical_model.md) | [protocol_specification.md](docs/protocol_specification.md).

---

## Simulation Results *(SYNTHETIC — Not Physical Hardware Measurements)*

### 1000-Trial Monte Carlo Benchmark (`seed=42`)
![1000-Trial Monte Carlo Benchmark: GhatGuard vs Baseline](simulation/plots/monte_carlo_comparison.png)

| Algorithm | Conflict Recall | Missed Conflicts | False `DANGER` Rate | Silent `SAFE` on Link Loss |
|---|---:|---:|---:|---:|
| **GHATGUARD (Uncertainty-Aware)** | **100.0%** | **0** | 42.4% (310/731) | **0** |
| Fixed-Threshold Baseline (25 m / 60 m) | 12.3% | 236 | 19.8% (145/731) | 119 |

*(Note: GHATGUARD prioritizes zero missed conflicts and fail-safe `CAUTION` handling; reducing the conservative 42.4% false-`DANGER` rate under high HDOP via Kalman smoothing is documented as future work.)*

### Head-On Blind Curve Arrival-Time Intervals
![Head-On Blind Curve Arrival-Time Intervals](simulation/plots/arrival_intervals_head_on.png)

### GPS Uncertainty Spike & LoRa Dropout Fail-Safe Response
![GPS Uncertainty Spike and LoRa Dropout Fail-Safe Response](simulation/plots/uncertainty_and_loss_response.png)

### Adjacent Non-Conflicting Hairpin Leg (False-Alarm Rejection)
![Adjacent Non-Conflicting Hairpin Leg Comparison](simulation/plots/hairpin_false_alarm_comparison.png)

### SX1278 LoRa Airtime vs Update Rate Trade-off (Analytical Model)
![SX1278 LoRa Airtime vs Update Rate Trade-off](simulation/plots/lora_sf_tradeoff.png)

---

## Repository Structure

```text
GhatGuard/
├── CMakeLists.txt                   # Root RP2040 Pico SDK build (builds Node A & Node B)
├── README.md
├── LICENSE                          # MIT License
├── firmware/
│   ├── CMakeLists.txt               # Reusable targets: ghatguard_vehicle_a & _b
│   ├── config/                      # Verified pin map & blind-curve profile
│   ├── core/
│   │   ├── protocol/                # 40-byte LoRa packet codec, CRC-16, RX tracker
│   │   ├── collision/               # Uncertainty-aware interval engine + baseline
│   │   └── simulation/              # 6 built-in tabletop demo scenarios
│   ├── drivers/                     # SX1278, NEO-6M, MPU-6050, SSD1306, LED/Buzzer/BTN
│   ├── src/main.c                   # Cooperative scheduler, CLI & CSV telemetry
│   └── tests/test_core.c            # Native host C unit tests (62 assertions)
├── hardware/
│   ├── diagrams/                    # 5 vector SVG schematics & flowcharts
│   ├── wiring/                      # Datasheet-verified pin-to-pin wiring tables
│   └── bom/                         # Complete Bill of Materials
├── simulation/
│   ├── src/                         # Python blind-curve simulator & plot generator
│   ├── results/                     # Generated CSV datasets (SYNTHETIC)
│   └── plots/                       # 5 PNG charts embedded above
├── tools/
│   ├── generate_svg_diagrams.py     # Regenerates all 5 SVG schematics
│   ├── serial_logger.py             # USB CDC live CSV logger & command console
│   └── analyze_hardware_log.py      # Post-test analyzer for real hardware logs
├── research/project_report.md       # Full academic report (authentic verified refs)
├── experiments/templates/           # Empty hardware test & field log templates
├── docs/                            # Protocol spec, math model, first review, diary, status
└── scripts/                         # Arch Linux Fish & Bash build/test/flash scripts
```

---

## Quick Start (Arch Linux + Fish Shell)

### 1. Install Prerequisites
```fish
sudo pacman -S --needed arm-none-eabi-gcc arm-none-eabi-newlib cmake ninja python python-pip git
```

### 2. Clone with Pico SDK
```fish
git clone https://github.com/Abishek040/GhatGuard.git
cd GhatGuard
git clone --depth 1 --branch 2.1.1 https://github.com/raspberrypi/pico-sdk.git third_party/pico-sdk
git -C third_party/pico-sdk submodule update --init --depth 1 lib/tinyusb
```

*(If `PICO_SDK_PATH` is already set in your environment, the build reuses it automatically without duplicating the SDK.)*

### 3. Build Both Vehicle A & Vehicle B Firmware (`.uf2`)
```fish
./scripts/build.fish
# Outputs:
#   build/firmware/ghatguard_vehicle_a.uf2
#   build/firmware/ghatguard_vehicle_b.uf2
```
*(Bash alternative: `./scripts/build.sh`)*

### 4. Run Host-Side Unit Tests
```fish
./scripts/test.sh
```

### 5. Run Python Simulation & Regenerate Plots
```fish
python3 -m venv .venv
.venv/bin/pip install matplotlib numpy pyserial
python3 simulation/src/ghatguard_sim.py
.venv/bin/python3 simulation/src/analyze_and_plot.py
```

### 6. Flash Vehicle A and Vehicle B (Raspberry Pi Pico H)
1. Hold **BOOTSEL** on Pico H #1, plug into USB (`RPI-RP2` mounts).
2. Run:
   ```fish
   ./scripts/flash_node.fish a
   ```
3. Repeat for Pico H #2:
   ```fish
   ./scripts/flash_node.fish b
   ```

### 7. Live Serial Monitor & CSV Telemetry Logger
```fish
.venv/bin/python3 tools/serial_logger.py --port /dev/ttyACM0 --label vehicle_a
```
Serial commands: `help` | `status` | `mode hw` | `mode sim` | `scen <0-5>` | `id A` | `id B` | `mute` | `hazard` | `csv on` | `csv off` | `cal` | `reset`

Physical buttons:
- **`BTN_MODE` (GP14):** Short press = toggle `HW ↔ SIM`; Long press (≥ 1.2 s) = cycle simulation scenario `0..5`.
- **`BTN_ACTION` (GP15):** Short press = mute/acknowledge buzzer; Long press = reset stats & recalibrate IMU.

---

## Documentation Index

| Document | Description |
|---|---|
| [research/project_report.md](research/project_report.md) | Complete academic report (authentic verified references, SDG mapping) |
| [docs/mathematical_model.md](docs/mathematical_model.md) | ENU blind-curve model & arrival-time interval equations |
| [docs/protocol_specification.md](docs/protocol_specification.md) | 40-byte LoRa binary frame, CRC-16, TDMA slots |
| [hardware/wiring/pin_mapping_and_wiring.md](hardware/wiring/pin_mapping_and_wiring.md) | Complete pin-to-pin tables & safety checklist |
| [hardware/bom/bill_of_materials.md](hardware/bom/bill_of_materials.md) | Bill of Materials for both nodes |
| [docs/first_review_progress.md](docs/first_review_progress.md) | First-review presentation summary |
| [docs/project_diary_template.md](docs/project_diary_template.md) | Weekly project diary template |
| [experiments/templates/testing_and_experiment_log.md](experiments/templates/testing_and_experiment_log.md) | Blank physical hardware test & field log templates |
| [docs/development_status.md](docs/development_status.md) | Living build, test, and limitations tracker |

---

## License

Released under the [MIT License](LICENSE).
