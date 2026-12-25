# GHATGUARD — First-Review Progress Documentation

**Institution:** Ramco Institute of Technology, Dept. of ECE  
**Supervisor:** Dr. V. Krishna Meera, Associate Professor  
**Team:** Sam JS (`953623106084`), Murugesh A B (`953623106068`), Karthik M (`953623106301`)

---

## 1. Review Objective Checklist

| Item | Status | Evidence |
|---|---|---|
| Problem identification & literature survey | **Done** | `research/project_report.md` (7 peer-reviewed/gov refs + 5 official datasheets) |
| Hardware architecture & verified pin map | **Done** | `hardware/wiring/pin_mapping_and_wiring.md`, 4 SVG schematics in `hardware/diagrams/` |
| Power safety engineering (3.3 V ultra-LDO note) | **Done** | `hardware/diagrams/power_charging_schematic.svg` |
| RP2040 firmware compiled to `.uf2` | **Done** | `ghatguard_vehicle_a.uf2` & `ghatguard_vehicle_b.uf2` (157 KB each) |
| Host-side C unit tests | **Done** | **62/62 passed** (`firmware/tests/test_core.c`) |
| Python simulation & baseline comparison plots | **Done** | 6 scenario CSVs + 1000-trial MC + 5 PNG plots in `simulation/plots/` |
| Physical breadboard assembly & field testing | **Pending** | Templates ready in `experiments/templates/testing_and_experiment_log.md` |

## 2. Key Technical Highlights to Present

1. **Why GHATGUARD is novel vs. basic V2V demos:** Uses **arrival-time intervals** incorporating GPS HDOP uncertainty, speed bounds, IMU hard-brake/yaw events, packet age, and LoRa airtime (`82.18 ms`)—and **never shows `SAFE` on missing/stale/invalid data**.
2. **Datasheet-verified hardware safety:** Caught the `AMS1117-3.3` dropout trap on single-cell 3.7 V Li-ion batteries and specified an ultra-LDO (`AP2112K-3.3` / `MIC5219-3.3`), isolated external `3V3_EXT` from Pico `3V3(OUT)`, and added a `2N2222` NPN low-side driver + `10 kΩ` pull-down for the active buzzer.
3. **Simulation proof-of-concept (clearly labeled synthetic):**
   - 1000-trial Monte Carlo: **100.0% conflict recall** and **0 silent-`SAFE` on link loss** vs. **12.3% recall** and **119 silent-`SAFE` failures** for fixed-distance baseline.
   - Transparently discusses the **42.4% conservative false-`DANGER` rate** under severe HDOP inflation as the next optimization target (Kalman smoothing).

## 3. Plan for Second Review / Final Viva

1. Assemble Vehicle A and Vehicle B breadboards following `hardware/wiring/pin_mapping_and_wiring.md`.
2. Measure actual `3V3_EXT` voltage ripple & current draw during RA-02 TX bursts.
3. Record live LOS/NLOS LoRa PDR, RSSI, and latency logs via `tools/serial_logger.py`.
4. Compare real hardware CSV metrics against the synthetic simulation predictions.
5. Prepare tabletop blind-curve demonstration with 2 passive model vehicles.
