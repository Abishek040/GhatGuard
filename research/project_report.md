# GHATGUARD: Uncertainty-Aware Adaptive Collision Warning for Blind Ghat Curves Using Low-Cost Embedded Nodes and LoRa Communication

**Institution:** Ramco Institute of Technology, Rajapalayam, Tamil Nadu  
**Department:** Electronics and Communication Engineering  
**Supervisor:** Dr. V. Krishna Meera, Associate Professor  

**Project Team:**
1. Sam JS (`953623106084`)
2. Murugesh A B (`953623106068`)
3. Karthik M (`953623106301`)

---

## Abstract

Blind hairpin bends on Indian ghat roads suffer from severe non-line-of-sight (NLOS) occlusion, absence of cellular coverage, and high crash severity. Conventional vehicle-to-vehicle (V2V) prototypes frequently rely on fixed straight-line GPS distance thresholds that ignore positioning uncertainty, vehicle speed, arrival timing, and wireless packet delay—producing both false alarms on adjacent switchback legs and dangerous silent `SAFE` states during communication dropouts. This project presents **GHATGUARD**, a low-cost cooperative V2V collision warning prototype built on dual **Raspberry Pi Pico H (RP2040)** microcontrollers, **Ai-Thinker RA-02 (SX1278)** 433 MHz LoRa transceivers, **u-blox NEO-6M** GPS receivers, **MPU-6050** 6-axis IMUs, **SSD1306** OLED displays, LEDs, and active buzzers. Both nodes run identical reusable C/C++ firmware implementing a slotted half-duplex 40-byte CRC-16 protected protocol (82.18 ms Time-on-Air at SF7/125 kHz/CR 4/5) and an **uncertainty-aware adaptive arrival-time interval collision algorithm**. Risk is classified into `SAFE`, `CAUTION`, and `DANGER` using a fail-safe rule where invalid, stale, or high-uncertainty data can never yield an unjustified `SAFE` alert. Firmware builds cleanly for RP2040 (`80.3 KB` flash, `6.7 KB` RAM) and passes `62/62` host-side C unit tests. In a **1000-trial synthetic Python Monte Carlo simulation** (explicitly distinct from physical field tests), GHATGUARD achieved **100.0% conflict recall** and **0 silent-SAFE failures under link loss**, compared to **12.3% recall** and **119 silent-SAFE failures** for a fixed-threshold distance baseline (at the trade-off of a higher conservative false-`DANGER` rate of 42.4% under severe HDOP inflation).

---

## 1. Introduction

Road traffic injuries remain a leading global public health burden. The World Health Organization's *Global Status Report on Road Safety 2023* reports approximately **1.19 million annual road traffic deaths** worldwide [1]. In India, the Ministry of Road Transport and Highways (MoRTH) recorded **4,61,312 road accidents and 1,68,491 fatalities in 2022** [2]. Mountainous and ghat-road corridors pose unique risks: steep gradients, narrow single-lane-equivalent hairpin apexes, dense canopy/cliff multipath degrading GNSS accuracy, and intermittent or absent cellular connectivity.

Cooperative Vehicle-to-Vehicle (V2V) communication allows approaching vehicles to warn one another beyond visual line of sight. While DSRC (IEEE 802.11p) and 5G NR-V2X offer very low latency, they require specialized automotive-grade radios and supporting infrastructure that are cost-prohibitive for legacy and rural vehicles in developing regions. Sub-GHz **LoRa** (Long Range chirp spread spectrum) provides multi-kilometer range, low power consumption, strong interference immunity, and zero cellular dependency—making peer-to-peer LoRa well suited for compact safety telemetry packets on blind ghat curves [3], [5].

---

## 2. Problem Statement

On blind ghat-road hairpin curves, drivers lack visual sightlines and cellular network coverage. Low-cost embedded V2V warning systems that compare only **raw straight-line GPS distance** against static thresholds suffer from four critical failure modes:

1. **Uncertainty blindness:** Consumer GPS modules (e.g., NEO-6M) degrade severely near cliffs and canopy (HDOP spikes), shifting apparent positions by 5–20 m.
2. **Speed & kinematics blindness:** A fixed 25 m threshold leaves `< 1.8 s` at 14 m/s (50 km/h) downhill—less than human perception-reaction plus wet-road braking time.
3. **Geometry false alarms:** Two vehicles on parallel, separated hairpin legs may sit `< 20 m` apart in Euclidean distance without sharing a conflicting path.
4. **Unsafe fail-silent behavior:** Lost or stale LoRa packets leave naive systems displaying `SAFE` when danger is actually unknown.

---

## 3. Objectives

1. Design and build two identical, low-cost, battery-powered embedded V2V nodes using the original **Raspberry Pi Pico H (RP2040)**, **RA-02 (SX1278)** LoRa, **NEO-6M** GPS, **MPU-6050** IMU, **SSD1306** OLED, LEDs, and active buzzer.
2. Implement reusable C/C++ Pico SDK firmware supporting configurable Vehicle A (`ID=1`) and Vehicle B (`ID=2`) identities, slotted two-way 433 MHz LoRa communication, CRC-16 validation, duplicate suppression, and stale/timeout tracking.
3. Formulate and implement an **uncertainty-aware adaptive arrival-time interval** collision-warning algorithm that incorporates GPS position uncertainty, speed bounds, IMU dynamics, packet age, and LoRa communication delay.
4. Benchmark the proposed method against a conventional **fixed-threshold straight-line distance baseline** via host unit tests and synthetic Python Monte Carlo simulations.
5. Produce complete datasheet-verified circuit schematics, wiring tables, BOM, serial CSV logging tools, and reproducible build/flash workflows.

---

## 4. Literature Survey

| Ref | Authors & Year | Core Contribution | Limitation Relative to GHATGUARD |
|---|---|---|---|
| [1] | WHO (2023) | Global baseline: ~1.19 million annual road deaths; LMIC vulnerability. | Macro epidemiology; no technical mitigation system. |
| [2] | MoRTH India (2022) | National statistics: 4,61,312 crashes and 1,68,491 deaths in India. | Statistical reporting; motivates low-cost Indian road safety systems. |
| [3] | Augustin et al. (2016) | Foundational analysis of LoRa chirp spread spectrum modulation, airtime, and link budget. | Evaluates generic IoT links, not blind-curve V2V collision risk. |
| [4] | Adelantado et al. (2017) | Identifies LoRaWAN scalability, duty-cycle, and latency limits. | Focuses on gateway-based LoRaWAN rather than direct peer-to-peer V2V. |
| [5] | Haque et al. (2020) | Device-to-device (D2D) LoRa V2X architecture tested with moving vehicles (15–50 km/h), avoiding LoRaWAN server latency. | Uses RSSI/link adaptation; does not formulate uncertainty-aware arrival-time interval collision warning. |
| [6] | Ortiz et al. (2020) | Compares real vehicular LoRa field measurements against NS-3 simulations (PDR, PIR, RSSI). | Infrastructure V2I focus; no cooperative collision algorithm or fail-safe handling. |
| [7] | Baek et al. (2020) | Trajectory prediction and TTC collision warning via V2X and multi-sensor fusion. | Relies on costly radar/LiDAR/camera fusion and virtual driving simulation; unsuitable for low-cost ghat nodes. |

---

## 5. Research Gap

Existing low-cost LoRa V2V prototypes demonstrate wireless feasibility [5], [6], while advanced ADAS collision warning papers rely on high-cost sensor suites and deterministic TTC thresholds [7]. A clear gap exists for a **fully embedded, infrastructure-free, low-cost V2V blind-curve node** that explicitly propagates **GPS uncertainty (HDOP), speed uncertainty, IMU maneuvers, packet age, and LoRa airtime delay** into **arrival-time intervals**, enforces a **fail-safe non-`SAFE` policy under stale/missing packets**, and runs deterministically on an inexpensive dual-core Cortex-M0+ microcontroller (`RP2040`).

---

## 6. Existing Method vs. Proposed Method

| Aspect | Existing / Baseline Method | Proposed GHATGUARD Method |
|---|---|---|
| Radio / Network | Cellular, Wi-Fi, or gateway LoRaWAN | Direct peer-to-peer 433 MHz LoRa (no RSU/cell needed) |
| Risk Metric | Straight-line GPS distance $D_{AB}$ | Route-projected **arrival-time intervals** $[t_{\text{low}}, t_{\text{high}}]$ |
| GPS Uncertainty | Ignored | Propagated via `HDOP`, UERE, and high-uncertainty `CAUTION` gate |
| Speed & Braking | Fixed distance thresholds (25 m / 60 m) | Adaptive stopping horizon $T_{\text{stop}}(v, a_{\text{brake}}, \Delta_{\text{comm}})$ |
| Comm Delay / Age | Ignored | Included directly inside spatial uncertainty margin $r_i$ |
| Missing / Stale Packet | Often stays `SAFE` silently | **Fail-safe `CAUTION`** (`NO PEER` / `LINK LOST` / `STALE DATA`) |
| Adjacent Hairpin Legs | Prone to false `DANGER` alarms | Rejected via ENU leg projection & approaching-heading check |
| MCU Platform | Often ESP32/Arduino with blocking delays | Original **RP2040 Pico H**, Pico SDK C/C++, non-blocking scheduler |

---

## 7. Methodology & System Architecture

See diagrams:
- Overall V2V Architecture: [system_block_diagram.svg](../hardware/diagrams/system_block_diagram.svg)
- Complete Node Schematic: [vehicle_node_schematic.svg](../hardware/diagrams/vehicle_node_schematic.svg)
- Power & Charging Circuit: [power_charging_schematic.svg](../hardware/diagrams/power_charging_schematic.svg)
- RP2040 Pin Map: [pico_h_pinmap.svg](../hardware/diagrams/pico_h_pinmap.svg)
- Algorithm Flowchart: [algorithm_flowchart.svg](../hardware/diagrams/algorithm_flowchart.svg)

Each vehicle carries an identical node running a cooperative non-blocking loop (`main.c`):
1. **Acquire local state:** UART1 NMEA 0183 (`$GPRMC`/`$GNRMC` + `$GPGGA`/`$GNGGA`) from NEO-6M; I2C0 20 Hz 6-axis accel/gyro from MPU-6050 (`hard_brake` ≥ 0.45 g, `high_yaw` ≥ 35 °/s).
2. **Project onto curve conflict region:** Transform WGS-84 coordinates into local ENU tangent plane and compute signed route distance $s_i$ to the blind apex (see [mathematical_model.md](../docs/mathematical_model.md)).
3. **Slotted LoRa V2V exchange:** 40-byte explicitly serialized little-endian binary frame protected by hardware LoRa CRC + application CRC-16/CCITT-FALSE. Vehicle A transmits at `t mod 500 = 0 ms`, Vehicle B at `t mod 500 = 250 ms` (see [protocol_specification.md](../docs/protocol_specification.md)).
4. **Assess risk (both engines simultaneously):** Compute GHATGUARD uncertainty-aware interval overlap AND the fixed-threshold baseline side-by-side for transparent live logging.
5. **Warn driver & log telemetry:** Drive SSD1306 OLED (5 Hz), G/Y/R LEDs, NPN-switched active buzzer (auto-unmutes on escalation to `DANGER`), and emit `DATA,...` CSV rows over USB CDC serial.

---

## 8. Hardware & Software Summary

- **Hardware:** Fixed BOM documented in [bill_of_materials.md](../hardware/bom/bill_of_materials.md) and pin-to-pin tables in [pin_mapping_and_wiring.md](../hardware/wiring/pin_mapping_and_wiring.md). Key engineering safeguards:
  - External ultra-low-dropout 3.3 V regulator (e.g., `AP2112K-3.3` / `MIC5219-3.3`, ≤ 0.3 V dropout, ≥ 500 mA) instead of `AMS1117-3.3` (whose ~1.1 V dropout fails on a 3.7 V Li-ion cell).
  - External `3V3_EXT` kept strictly isolated from Pico `3V3(OUT)`.
  - NPN low-side buzzer driver (`2N2222`/`BC547` + `1 kΩ` base + `10 kΩ` pull-down) powered from `VBAT_SW`.
  - Mandatory 433 MHz antenna attachment and `100 µF + 100 nF` decoupling directly at RA-02.
- **Software:** Arch Linux, Fish shell, C/C++ (C11/C++17), Raspberry Pi Pico SDK `2.1.1`, CMake, Ninja, `arm-none-eabi-gcc 13.2.1`, Python 3 (`matplotlib`, `numpy`, `pyserial`).
- **Build Footprint (Verified):**
  - `ghatguard_vehicle_a.elf`: `text = 80,264 B`, `bss = 6,680 B`, UF2 = `157 KB`
  - `ghatguard_vehicle_b.elf`: `text = 80,264 B`, `bss = 6,680 B`, UF2 = `157 KB`
  - Host C unit tests: **62 passed, 0 failed** (`firmware/tests/test_core.c`)

---

## 9. Simulation Results *(SYNTHETIC — Not Physical Hardware Measurements)*

> **Important Scientific Disclosure:** All numbers and plots below originate from **analytical formulas and synthetic Python simulation** (`simulation/src/ghatguard_sim.py`). Physical outdoor range, PDR, RSSI, GPS drift, and battery runtime have **not yet been measured on hardware**.

### 9.1 SX1278 LoRa Airtime Analysis (40-byte payload, BW = 125 kHz, CR = 4/5)

From `simulation/results/lora_sf_tradeoff.csv` and [lora_sf_tradeoff.png](../simulation/plots/lora_sf_tradeoff.png):
- **SF7:** `82.18 ms` Time-on-Air → supports up to `5.29 Hz` 2-node exchange (2 Hz chosen for generous guard margin).
- **SF8:** `143.87 ms` → `3.02 Hz`
- **SF9:** `267.26 ms` → `1.63 Hz`
- **SF10:** `493.57 ms` → `0.88 Hz`
- **SF12:** `1810.43 ms` → `0.24 Hz` (too slow for real-time blind-curve collision warning).

### 9.2 1000-Trial Monte Carlo Benchmark (`seed=42`)

From `simulation/results/monte_carlo_summary.csv` and [monte_carlo_comparison.png](../simulation/plots/monte_carlo_comparison.png):

| Algorithm | Conflict Recall (higher better) | Missed Conflicts | False `DANGER` Rate (lower better) | Silent `SAFE` on Link Loss (lower better) |
|---|---:|---:|---:|---:|
| **GHATGUARD (Uncertainty-Aware)** | **100.0%** | **0** | 42.4% (310/731) | **0** |
| Fixed-Threshold Baseline (25 m / 60 m) | 12.3% | 236 | 19.8% (145/731) | 119 |

**Interpretation:**
- The fixed-threshold baseline misses 87.7% of true time-horizon conflicts at 4–15 m/s because vehicles are still > 60 m apart when action is needed, AND silently reports `SAFE` on all 119 packet-loss trials.
- GHATGUARD achieves zero missed conflicts and zero silent-`SAFE` failures. However, its conservative interval expansion yields a **42.4% false-`DANGER` rate** under heavy HDOP noise (up to 5.5) because it prioritizes safety recall over alert suppression. Future calibration (Kalman velocity smoothing and tighter conflict probability thresholding) can reduce false `DANGER` alerts while retaining high recall.

### 9.3 Scenario Plots
- Head-on conflict intervals: [arrival_intervals_head_on.png](../simulation/plots/arrival_intervals_head_on.png)
- GPS uncertainty spike & LoRa dropout fail-safe: [uncertainty_and_loss_response.png](../simulation/plots/uncertainty_and_loss_response.png)
- Adjacent hairpin leg false-alarm rejection: [hairpin_false_alarm_comparison.png](../simulation/plots/hairpin_false_alarm_comparison.png)

---

## 10. Testing Methodology (Planned Hardware Phase)

Structured lab and field verification protocols are provided in [testing_and_experiment_log.md](../experiments/templates/testing_and_experiment_log.md):
1. Power rail verification (`3.30 V ±5%`, no shorts, quiescent/TX current).
2. Individual driver smoke tests (SSD1306 address `0x3C`, MPU-6050 `WHO_AM_I=0x68`, NEO-6M NMEA lock, RA-02 version `0x12`).
3. Two-node bench LoRa link test (PDR, RSSI, SNR, CRC error rate, reboot recovery).
4. Tabletop two-vehicle model simulation demo (scenarios `0..5` via `BTN_MODE`).
5. Outdoor blind-corner LOS vs NLOS field walk/bicycle trials capturing CSV logs via `tools/serial_logger.py` and analyzing via `tools/analyze_hardware_log.py`.

---

## 11. Expected Outcomes

- Two working, battery-powered, self-contained RP2040 + SX1278 V2V blind-curve warning nodes running reusable C/C++ firmware.
- Reproducible empirical dataset of 433 MHz LoRa PDR/RSSI/delay under LOS and NLOS occlusion.
- Demonstrable behavioral advantage of uncertainty-aware arrival intervals and fail-safe `CAUTION` logic over static distance thresholds.

---

## 12. Limitations

1. **No physical field measurements yet** in this workspace snapshot; hardware assembly and outdoor testing remain pending.
2. **Conservative false-`DANGER` trade-off** under extreme HDOP (`4.0–5.5`) when both intervals widen simultaneously.
3. **2-node TDMA slot assumption:** Fixed `0 ms / 250 ms` slots work reliably for two test vehicles; real multi-vehicle ghat traffic requires contention-aware MAC (e.g., CSMA/CA or CAD + jittered ALOHA).
4. **Static curve apex profile:** Default coordinates (`10.0° N, 77.5° E`) must be replaced with the exact test-bend coordinates before outdoor GPS tests.
5. **GPS-denied tunnels / dense canopy:** Without wheel encoders or RTK, extended GNSS outages keep the node in fail-safe `CAUTION`.

---

## 13. Future Work

- Multi-node CSMA/CAD medium access protocol supporting ≥ 10 simultaneous vehicles.
- Lightweight 1D/2D Kalman filter fusing NEO-6M speed with MPU-6050 acceleration to tighten arrival intervals and lower false-`DANGER` rate.
- Battery voltage telemetry on spare `GP26 (ADC0)` resistor divider to assert `GG_FLAG_LOW_BATTERY`.
- Custom 2-layer KiCad PCB integrating Pico H socket, AP2112K-3.3, RA-02 footprint, and protected battery header.
- Roadside solar-powered LoRa repeater node (optional V2I extension) for extreme hairpin cliffs blocking even 433 MHz RF.

---

## 14. UN Sustainable Development Goals (SDG) Mapping

| SDG | Target | Alignment with GHATGUARD |
|---|---|---|
| **SDG 3 — Good Health & Well-Being** | Target 3.6: Halve global road traffic deaths & injuries | Directly targets preventable head-on collisions on blind ghat-road curves. |
| **SDG 9 — Industry, Innovation & Infrastructure** | Resilient, affordable technological innovation | Low-cost open embedded RP2040 + sub-GHz LoRa architecture without cellular infrastructure. |
| **SDG 11 — Sustainable Cities & Communities** | Target 11.2: Safe, accessible, sustainable transport systems | Improves rural and hill-corridor transport safety for buses, goods carriers, and commuters. |

---

## 15. References

1. World Health Organization (WHO), *Global Status Report on Road Safety 2023*. Geneva: WHO, 2023. ISBN: `978-92-4-008651-7`.
2. Ministry of Road Transport and Highways (MoRTH), *Road Accidents in India 2022*. Transport Research Wing, Government of India, New Delhi, 2023.
3. A. Augustin, J. Yi, T. Clausen, and W. M. Townsley, "A Study of LoRa: Long Range & Low Power Networks for the Internet of Things," *Sensors*, vol. 16, no. 9, p. 1466, 2016. DOI: `10.3390/s16091466`.
4. F. Adelantado, X. Vilajosana, P. Tuset-Peiro, B. Martinez, J. Melia-Segui, and T. Watteyne, "Understanding the Limits of LoRaWAN," *IEEE Communications Magazine*, vol. 55, no. 9, pp. 34–40, 2017. DOI: `10.1109/MCOM.2017.1600613`.
5. K. F. Haque, A. Abdelgawad, V. P. Yanambaka, and K. Yelamarthi, "LoRa Architecture for V2X Communication: An Experimental Evaluation with Vehicles on the Move," *Sensors*, vol. 20, no. 23, p. 6876, 2020. DOI: `10.3390/s20236876`.
6. F. M. Ortiz, T. D. de Almeida, et al., "Experimental vs. Simulation Analysis of LoRa for Vehicular Communications," *Computer Communications*, vol. 160, 2020. DOI: `10.1016/j.comcom.2020.06.006`.
7. M. Baek, D. Jeong, D. Choi, and S. Lee, "Vehicle Trajectory Prediction and Collision Warning via Fusion of Multisensors and Wireless Vehicular Communications," *Sensors*, vol. 20, no. 1, p. 288, 2020. DOI: `10.3390/s20010288`.
8. Raspberry Pi Ltd., *RP2040 Datasheet* (`RP-008371-DS`) and *Raspberry Pi Pico Datasheet* (`RP-008307-DS`).
9. Semtech Corporation, *SX1276/77/78/79 Datasheet* (Rev. 7) — Low Power Long Range Transceiver.
10. u-blox AG, *NEO-6 u-blox 6 GPS Modules Data Sheet* (`GPS.G6-HW-09005`).
11. InvenSense / TDK, *MPU-6000 and MPU-6050 Product Specification* (`PS-MPU-6000A`, Rev. 3.4) and *Register Map* (`RM-MPU-6000A`).
12. Solomon Systech, *SSD1306 128 × 64 Dot Matrix OLED/PLED Segment/Common Driver Datasheet* (Rev. 1.1).
