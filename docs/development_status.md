# GHATGUARD — Development Status Tracker

**Last Updated:** 2026-12-25  
**Target Hardware:** 2 × Raspberry Pi Pico H (**RP2040**, not Pico 2)  
**Toolchain Verified:** `arm-none-eabi-gcc 13.2.1`, `CMake`, `Ninja`, `Raspberry Pi Pico SDK 2.1.1`, `Python 3.12`

---

## 1. Completed Work

- [x] Full `GhatGuard/` directory tree created (`firmware/`, `hardware/`, `simulation/`, `tools/`, `research/`, `experiments/`, `docs/`, `scripts/`, `logs/`, `third_party/`).
- [x] Pico SDK `2.1.1` cloned with `lib/tinyusb` submodule in `third_party/pico-sdk/` (gitignored; reuses `PICO_SDK_PATH` if already present).
- [x] Datasheet-verified RP2040 pin mapping & power architecture (`gg_config.h`, `pin_mapping_and_wiring.md`).
- [x] Complete reusable C11/C++ firmware implementing:
  - Semtech SX1278 / RA-02 SPI0 driver (`sx1278.c`): reset, version check `0x12`, LF 433 MHz synth, PA_BOOST, HW CRC, DIO0/IRQ, RSSI (`-164 + raw`), SNR, Time-on-Air math.
  - u-blox NEO-6M UART1 driver & portable NMEA parser (`neo6m.c`): `$GPRMC`/`$GNRMC`, `$GPGGA`/`$GNGGA`, XOR checksum, staleness checks.
  - MPU-6050 I2C0 driver (`mpu6050.c`): `WHO_AM_I`, calibration bias removal, `hard_brake` & `high_yaw_rate` flags.
  - SSD1306 128×64 I2C0 OLED driver (`ssd1306.c`): 1 KB framebuffer, 5×7 ASCII font, live risk dashboard.
  - Warning IO driver (`io_warning.c`): G/Y/R LEDs, NPN active buzzer pattern engine with auto-unmute on `DANGER`, debounced short/long press buttons.
  - Fixed 40-byte little-endian LoRa packet codec + CRC-16/CCITT-FALSE + RX tracker (`gg_packet.c`).
  - Uncertainty-aware adaptive arrival-time interval engine + fixed-threshold baseline comparator (`gg_collision.c`).
  - Built-in 6-scenario tabletop simulation engine (`gg_sim.c`).
  - Unified `main.c` with slotted TDMA TX (`0 ms / 250 ms`), USB CDC interactive CLI, and CSV telemetry output.
- [x] Compiled BOTH RP2040 UF2 targets cleanly with zero warnings/errors:
  - `build/firmware/ghatguard_vehicle_a.uf2` (`157 KB`, ELF `text=80,264 B`, `bss=6,680 B`)
  - `build/firmware/ghatguard_vehicle_b.uf2` (`157 KB`, ELF `text=80,264 B`, `bss=6,680 B`)
- [x] Host-side C unit tests (`firmware/tests/test_core.c`): **62 passed, 0 failed**.
- [x] Python simulation suite (`simulation/src/ghatguard_sim.py`): 6 scenario CSVs, 1000-trial Monte Carlo benchmark, analytical SX1278 SF7–SF12 trade-off CSV.
- [x] 5 matplotlib PNG plots generated in `simulation/plots/`.
- [x] 5 validated vector SVG diagrams/schematics generated in `hardware/diagrams/`.
- [x] Complete wiring guide, BOM, protocol spec, mathematical model, academic project report (authentic verified references only), First-Review summary, project diary template, hardware test templates, and Fish/Bash helper scripts.

## 2. Build & Test Status Summary

| Check | Status | Result |
|---|---|---|
| RP2040 Firmware Build (`ghatguard_vehicle_a.uf2`) | **PASS** | `text=80,264 B`, `bss=6,680 B`, UF2 `157 KB` |
| RP2040 Firmware Build (`ghatguard_vehicle_b.uf2`) | **PASS** | `text=80,264 B`, `bss=6,680 B`, UF2 `157 KB` |
| Host C Unit Tests (`./build/test_core`) | **PASS** | `62 passed, 0 failed` |
| Python Simulation (`ghatguard_sim.py`) | **PASS** | 9 CSVs + 5 PNG plots (SYNTHETIC) |
| SVG Diagram XML Validation | **PASS** | 5/5 valid vector SVGs |
| Physical Hardware Bench Test | **PENDING** | Not performed (no physical boards in VM) |
| Outdoor Blind-Curve Field Test | **PENDING** | Templates ready in `experiments/templates/` |

## 3. Known Limitations & Next Actions

1. **Physical hardware testing has NOT been performed.** Assemble Nodes A & B following `hardware/wiring/pin_mapping_and_wiring.md` and record real readings in `experiments/templates/testing_and_experiment_log.md`.
2. **Conservative false-`DANGER` rate in Monte Carlo (42.4%):** Under extreme HDOP (`4.0–5.5`), interval widening trades false alarms for **100.0% conflict recall** and **0 silent-`SAFE` failures**. Future work: Kalman speed/position smoothing.
3. **Default curve coordinates (`10.0° N, 77.5° E`)** in `firmware/config/gg_curve_profile.h` are placeholders; update to your actual campus/ghat curve coordinates before outdoor GPS tests.
4. **2-node fixed TDMA slots (`0 ms / 250 ms`):** Extend to CSMA/CAD for multi-vehicle deployments.
