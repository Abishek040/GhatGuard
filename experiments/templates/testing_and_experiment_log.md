# GHATGUARD — Hardware Testing Protocol & Experiment Log Templates

> **IMPORTANT:** All measurement tables below are intentionally **blank templates**. Fill them **only** with physically measured readings recorded from your real Pico H + RA-02 + NEO-6M + MPU-6050 + SSD1306 hardware. Do not copy simulation values into hardware tables.

---

## Test 1 — Pre-Power & Power Rail Safety Check (Per Node)

| Check | Expected Value | Node A Measured | Node B Measured | Pass/Fail |
|---|---|---|---|---|
| Battery polarity at TP4056 `B+/B−` | Matches `+` / `−` | | | |
| Continuity `3V3_EXT` to `GND` | No short (high Ω) | | | |
| `3V3_EXT` unloaded | `3.25–3.35 V` | | | |
| `3V3_EXT` during RA-02 TX burst | `≥ 3.10 V` | | | |
| `Pico 3V3(OUT)` tied to `3V3_EXT`? | **NO (OPEN)** | | | |
| 433 MHz antenna attached before TX? | **YES** | | | |
| Idle current draw | ~100 mA est. | | | |
| Peak TX current draw | ~250–300 mA est. | | | |

---

## Test 2 — Module Bring-Up Checklist

| Module | Verification Step | Node A Result | Node B Result |
|---|---|---|---|
| SSD1306 OLED (`0x3C`) | Displays `GHATGUARD NODE A/B` splash | | |
| MPU-6050 (`0x68`) | `status` shows `IMU: READY (who=0x68)` | | |
| NEO-6M GPS (UART1) | `status` shows `fix=1`, `sats >= 4` outdoors | | |
| RA-02 SX1278 (SPI0) | `status` shows `LoRa: READY (ver=0x12)` | | |
| LEDs (`GP10–GP12`) | Startup sweep G → Y → R passes | | |
| Buzzer (`GP13` NPN) | Brief chirp on startup; mute works | | |
| Buttons (`GP14–GP15`) | Short/long press events register cleanly | | |

---

## Test 3 — LoRa Range, PDR & RSSI Field Log

Use `python3 tools/serial_logger.py --port /dev/ttyACM0 --label range_test` and analyze with `tools/analyze_hardware_log.py`.

| Trial | Date | Condition (LOS / NLOS Bend / Foliage) | Distance (m) | TX Power (dBm) | SF / BW | Mean RSSI (dBm) | Min RSSI (dBm) | PDR (%) | CRC Errors | Log Filename |
|---:|---|---|---:|---:|---|---:|---:|---:|---:|---|
| 1 | | LOS | 25 | +17 | SF7 / 125 kHz | | | | | |
| 2 | | LOS | 50 | +17 | SF7 / 125 kHz | | | | | |
| 3 | | LOS | 100 | +17 | SF7 / 125 kHz | | | | | |
| 4 | | NLOS corner | 50 | +17 | SF7 / 125 kHz | | | | | |
| 5 | | NLOS corner | 100 | +17 | SF7 / 125 kHz | | | | | |
| 6 | | NLOS hill/wall | 150 | +17 | SF7 / 125 kHz | | | | | |

---

## Test 4 — Collision Warning & Fail-Safe Verification

| Test Case | Action | Expected GHATGUARD Risk | Observed Node A | Observed Node B | Notes |
|---|---|---|---|---|---|
| Sim 0: Head-On | `scen 0` | `SAFE → CAUTION → DANGER` | | | |
| Sim 1: Staggered | `scen 1` | Stays `SAFE` | | | |
| Sim 2: High GPS Unc | `scen 2` | Elevates to `CAUTION` | | | |
| Sim 3: LoRa Dropout | `scen 3` or disconnect peer antenna power | **`CAUTION` (`LINK LOST`)** | | | |
| Sim 4: Fast Descent | `scen 4` | Early `DANGER` | | | |
| Sim 5: Hairpin Adj Leg | `scen 5` | `SAFE` (Baseline=`DANGER`) | | | |
| Physical Power-Off Peer | Turn OFF Node B switch | Node A → `CAUTION` in ≤ 3.5 s | | | |
