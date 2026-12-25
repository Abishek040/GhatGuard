# GHATGUARD — Over-the-Air LoRa Packet Protocol Specification (v1)

Implementation: [gg_packet.h](../../firmware/core/protocol/gg_packet.h), [gg_packet.c](../../firmware/core/protocol/gg_packet.c)

## 1. Radio Physical Layer (SX1278 / RA-02)

| Parameter | Value | Justification |
|---|---|---|
| Carrier Frequency | `433.000 MHz` | India sub-GHz ISM / RA-02 LF band |
| Spreading Factor | `SF7` | Fast airtime for real-time V2V updates |
| Bandwidth | `125 kHz` | Balanced sensitivity vs airtime & oscillator tolerance |
| Coding Rate | `4/5` | Moderate FEC overhead |
| Preamble Length | `8 symbols` | Standard SX1278 detection |
| Header / CRC | Explicit / HW CRC ON | Extra physical-layer corruption protection |
| Sync Word | `0x12` | Private peer-to-peer network isolation |
| TX Power | `+17 dBm` (default) | Safe PA_BOOST limit; configurable to `+20 dBm` |
| **Wire Size** | **40 bytes** | Fixed, deterministic airtime |
| **Calculated Time-on-Air** | **82.18 ms** | Semtech AN1200.13 formula (`lora_sf_tradeoff.csv`) |

## 2. Slotted Half-Duplex Exchange Timing

- Period: `T_slot = 500 ms` (**2 Hz** per vehicle)
- **Vehicle A (`ID = 1`)** transmits at `t ≡ 0 ms (mod 500)`
- **Vehicle B (`ID = 2`)** transmits at `t ≡ 250 ms (mod 500)`
- With `ToA = 82.18 ms`, each node gets a `167.8 ms` guard window before the peer transmits, avoiding continuous hidden-terminal collisions without needing a cellular tower or RSU.

## 3. Binary Frame Layout (40 Bytes, Little-Endian)

All multi-byte integers are explicitly encoded little-endian (no unsafe packed struct casting).

| Offset | Size | Field | Type | Scale / Unit / Range |
|---:|---:|---|---|---|
| 0 | 2 | `magic` | `uint8[2]` | Fixed `'G','G'` (`0x47, 0x47`) |
| 2 | 1 | `version` | `uint8` | `0x01` |
| 3 | 1 | `vehicle_id` | `uint8` | `1` = Vehicle A, `2` = Vehicle B |
| 4 | 2 | `seq_num` | `uint16` | Monotonic counter (wraps mod 65536) |
| 6 | 4 | `tx_timestamp_ms` | `uint32` | Sender uptime (`ms`) |
| 10 | 4 | `lat_e7` | `int32` | WGS-84 latitude × 10⁷ (`deg`) |
| 14 | 4 | `lon_e7` | `int32` | WGS-84 longitude × 10⁷ (`deg`) |
| 18 | 2 | `speed_cms` | `uint16` | Ground speed (`cm/s`, `0.01 m/s`) |
| 20 | 2 | `heading_cdeg` | `uint16` | Course over ground (`0.01 deg`, `0..35999`) |
| 22 | 1 | `hdop_d10` | `uint8` | `HDOP × 10` (`0.0..25.5`) |
| 23 | 1 | `pos_unc_dm` | `uint8` | Position uncertainty σ_pos (`0.1 m`, `0..25.5 m`) |
| 24 | 1 | `satellites` | `uint8` | Satellites used in fix |
| 25 | 1 | `reserved` | `uint8` | `0x00` |
| 26 | 2 | `imu_ax_mg` | `int16` | Longitudinal accel (`milli-g`) |
| 28 | 2 | `imu_ay_mg` | `int16` | Lateral accel (`milli-g`) |
| 30 | 2 | `imu_az_mg` | `int16` | Vertical accel (`milli-g`) |
| 32 | 2 | `imu_gz_dps10` | `int16` | Yaw rate Z (`0.1 deg/s`) |
| 34 | 2 | `route_progress_dm` | `int16` | Signed route distance to curve center (`0.1 m`, + = approaching) |
| 36 | 2 | `flags` | `uint16` | Bitfield (see below) |
| 38 | 2 | `crc16` | `uint16` | CRC-16/CCITT-FALSE (`poly=0x1021`, `init=0xFFFF`) over bytes `0..37` |

## 4. `flags` Bitfield

| Bit | Name | Meaning |
|---:|---|---|
| 0 | `GG_FLAG_GPS_VALID` | Local GPS fix is active & fresh |
| 1 | `GG_FLAG_IMU_VALID` | MPU-6050 initialized & healthy |
| 2 | `GG_FLAG_SIM_MODE` | Synthetic simulation data (not live GPS) |
| 3 | `GG_FLAG_APPROACHING` | Heading toward blind-curve conflict zone |
| 4 | `GG_FLAG_ROUTE_VALID` | Position projects within curve corridor |
| 5 | `GG_FLAG_HARD_BRAKE` | Horizontal accel ≥ 0.45 g detected |
| 6 | `GG_FLAG_HIGH_YAW_RATE` | `|gz|` ≥ 35 °/s sharp-turn maneuver |
| 7 | `GG_FLAG_MANUAL_HAZARD` | Driver/operator hazard flag asserted |
| 8 | `GG_FLAG_LOW_BATTERY` | Reserved for ADC battery monitor |
| 9 | `GG_FLAG_PAST_CURVE` | Node has cleared the conflict zone |

## 5. Validation, Duplicate & Stale-Data Handling

1. **Decode Gate:** Reject if length ≠ 40, magic ≠ `GG`, version ≠ `0x01`, CRC-16 mismatch, `vehicle_id ∉ {1,2}`, or `heading_cdeg ≥ 36000`.
2. **Peer Filter:** Node A accepts only `vehicle_id = 2`; Node B accepts only `vehicle_id = 1`.
3. **Duplicate & Out-of-Order:** Signed 16-bit sequence delta `diff = (int16_t)(seq - last_seq)`. Drop if `diff == 0` or (`diff < 0` and remote timestamp did **not** jump backwards > 5 s). Backwards timestamp jump resets tracking to handle peer reboot cleanly.
4. **Packet Loss / PDR:** When `diff > 1`, `rx_missed_est += (diff - 1)` and `PDR = rx_valid / (rx_valid + rx_missed_est)`.
5. **Freshness:** `age_s = (t_now - t_rx_local) / 1000 + ToA`.
   - `age_s > 1.5 s` → **STALE** (prevents `SAFE`, escalates to `CAUTION`).
   - `age_s > 3.0 s` → **TIMED OUT** (fail-safe `CAUTION`, reason `LINK LOST`).
