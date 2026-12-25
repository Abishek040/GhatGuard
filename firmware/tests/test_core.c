/* ============================================================================
 * GHATGUARD Host-Side Unit Test Suite (C11, native GCC)
 * Tests:
 *   1. CRC-16/CCITT-FALSE & binary packet encode/decode round-trip
 *   2. Corruption, magic, version, length, ID, and heading rejection
 *   3. RX tracker: duplicate detection, sequence gap, PDR, stale/timeout, reboot
 *   4. NEO-6M NMEA parser: $GPRMC, $GPGGA, $GNRMC, bad checksum, void fix, S/W
 *   5. SX1278 LoRa Time-on-Air formula
 *   6. Uncertainty-aware collision engine vs fixed-threshold baseline
 * ============================================================================ */

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gg_packet.h"
#include "gg_collision.h"
#include "gg_sim.h"
#include "neo6m.h"
#include "sx1278.h"

static int g_passed = 0;
static int g_failed = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
        g_failed++; \
    } else { \
        g_passed++; \
    } \
} while (0)

static bool nearf(float a, float b, float tol) {
    return fabsf(a - b) <= tol;
}

static void append_nmea_cs(const char *body, char *out, size_t out_len) {
    uint8_t cs = 0;
    for (const char *p = body + 1; *p; ++p) cs ^= (uint8_t)(*p);
    snprintf(out, out_len, "%s*%02X", body, cs);
}

static void test_packet_codec(void) {
    printf("--- Testing packet codec & CRC-16 ---\n");
    gg_packet_t tx, rx;
    memset(&tx, 0, sizeof(tx));
    tx.version           = GG_PKT_VERSION;
    tx.vehicle_id        = 1U;
    tx.seq_num           = 42U;
    tx.tx_timestamp_ms   = 123456U;
    tx.lat_e7            = 100012345;
    tx.lon_e7            = 775054321;
    tx.speed_cms         = 875U;
    tx.heading_cdeg      = 21045U;
    tx.hdop_d10          = 14U;
    tx.pos_unc_dm        = 35U;
    tx.satellites        = 9U;
    tx.imu_ax_mg         = -420;
    tx.imu_ay_mg         = 115;
    tx.imu_az_mg         = 980;
    tx.imu_gz_dps10      = -310;
    tx.route_progress_dm = 540;
    tx.flags             = GG_FLAG_GPS_VALID | GG_FLAG_IMU_VALID | GG_FLAG_APPROACHING | GG_FLAG_ROUTE_VALID;

    uint8_t wire[GG_PKT_WIRE_SIZE];
    CHECK(gg_packet_encode(&tx, wire) == GG_PKT_OK, "encode valid packet");
    CHECK(gg_packet_decode(wire, GG_PKT_WIRE_SIZE, &rx) == GG_PKT_OK, "decode valid packet");
    CHECK(rx.vehicle_id == 1U, "vehicle_id round-trip");
    CHECK(rx.seq_num == 42U, "seq_num round-trip");
    CHECK(rx.tx_timestamp_ms == 123456U, "timestamp round-trip");
    CHECK(rx.lat_e7 == 100012345 && rx.lon_e7 == 775054321, "lat/lon round-trip");
    CHECK(rx.speed_cms == 875U && rx.heading_cdeg == 21045U, "speed/heading round-trip");
    CHECK(rx.imu_ax_mg == -420 && rx.imu_gz_dps10 == -310, "signed IMU round-trip");
    CHECK(rx.route_progress_dm == 540 && rx.flags == tx.flags, "route/flags round-trip");

    /* Wrong length */
    CHECK(gg_packet_decode(wire, GG_PKT_WIRE_SIZE - 1, &rx) == GG_PKT_ERR_LENGTH, "reject short len");

    /* Corrupt payload bit -> CRC failure */
    uint8_t bad[GG_PKT_WIRE_SIZE];
    memcpy(bad, wire, GG_PKT_WIRE_SIZE);
    bad[12] ^= 0x04U;
    CHECK(gg_packet_decode(bad, GG_PKT_WIRE_SIZE, &rx) == GG_PKT_ERR_CRC, "reject flipped bit");

    /* Bad magic */
    memcpy(bad, wire, GG_PKT_WIRE_SIZE);
    bad[0] = 0x58U;
    CHECK(gg_packet_decode(bad, GG_PKT_WIRE_SIZE, &rx) == GG_PKT_ERR_MAGIC, "reject bad magic");

    /* Bad version */
    memcpy(bad, wire, GG_PKT_WIRE_SIZE);
    bad[2] = 0x09U;
    CHECK(gg_packet_decode(bad, GG_PKT_WIRE_SIZE, &rx) == GG_PKT_ERR_VERSION, "reject bad version");

    /* Bad heading out of range */
    tx.heading_cdeg = 36000U;
    CHECK(gg_packet_encode(&tx, wire) == GG_PKT_ERR_HEADING_RANGE, "reject heading >= 36000");

    /* Bad vehicle ID */
    tx.heading_cdeg = 1000U;
    tx.vehicle_id = 3U;
    CHECK(gg_packet_encode(&tx, wire) == GG_PKT_ERR_VEHICLE_ID, "reject vehicle_id != 1,2");
}

static void test_rx_tracker(void) {
    printf("--- Testing RX tracker (dup, gap, stale, timeout, reboot) ---\n");
    gg_rx_tracker_t tr;
    gg_rx_tracker_init(&tr, 2U); /* Expect peer B */
    CHECK(!tr.has_peer && tr.is_timed_out, "initial state timed out");

    gg_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.version = GG_PKT_VERSION;
    pkt.vehicle_id = 2U;
    pkt.seq_num = 10U;
    pkt.tx_timestamp_ms = 10000U;
    pkt.flags = GG_FLAG_GPS_VALID | GG_FLAG_ROUTE_VALID;

    uint8_t wire[GG_PKT_WIRE_SIZE];
    gg_pkt_status_t st = GG_PKT_OK;
    gg_packet_encode(&pkt, wire);
    CHECK(gg_rx_tracker_ingest(&tr, wire, GG_PKT_WIRE_SIZE, 1000U, -75, 8.5f, 0.085f, &st), "ingest first");
    CHECK(tr.rx_valid_count == 1U && !tr.is_stale, "first packet fresh");

    /* Duplicate sequence */
    CHECK(!gg_rx_tracker_ingest(&tr, wire, GG_PKT_WIRE_SIZE, 1050U, -76, 8.0f, 0.085f, &st), "reject dup");
    CHECK(tr.rx_dup_count == 1U, "dup counter incremented");

    /* Wrong peer ID */
    pkt.vehicle_id = 1U; pkt.seq_num = 11U;
    gg_packet_encode(&pkt, wire);
    CHECK(!gg_rx_tracker_ingest(&tr, wire, GG_PKT_WIRE_SIZE, 1100U, -75, 8.0f, 0.085f, &st), "reject self ID");
    CHECK(st == GG_PKT_ERR_VEHICLE_ID, "status BAD_ID");

    /* Gap of 2 missed packets (seq 10 -> 13) */
    pkt.vehicle_id = 2U; pkt.seq_num = 13U; pkt.tx_timestamp_ms = 11500U;
    gg_packet_encode(&pkt, wire);
    CHECK(gg_rx_tracker_ingest(&tr, wire, GG_PKT_WIRE_SIZE, 2500U, -80, 7.0f, 0.085f, &st), "accept seq 13");
    CHECK(tr.rx_missed_est == 2U, "missed 2 packets");
    CHECK(nearf(gg_rx_tracker_pdr(&tr), 2.0f / 4.0f, 0.01f), "PDR == 0.50");

    /* Stale and timeout checks */
    gg_rx_tracker_update_age(&tr, 4500U, 1500U, 3000U);
    CHECK(tr.is_stale && !tr.is_timed_out, "stale at 2.0s");
    gg_rx_tracker_update_age(&tr, 6000U, 1500U, 3000U);
    CHECK(tr.is_stale && tr.is_timed_out, "timed out at 3.5s");

    /* Peer reboot (timestamp jumps back to 1000 ms, seq resets to 0) */
    pkt.seq_num = 0U; pkt.tx_timestamp_ms = 1000U;
    gg_packet_encode(&pkt, wire);
    CHECK(gg_rx_tracker_ingest(&tr, wire, GG_PKT_WIRE_SIZE, 6200U, -72, 9.0f, 0.085f, &st), "accept peer reboot");
}

static void test_nmea_parser(void) {
    printf("--- Testing NEO-6M NMEA parser ---\n");
    neo6m_data_t gps;
    neo6m_data_init(&gps);
    char line[128];

    append_nmea_cs("$GPRMC,123519,A,1000.0000,N,07730.0000,E,15.55,180.25,251226,,,A", line, sizeof(line));
    CHECK(neo6m_parse_line(&gps, line, 5000U), "parse valid GPRMC");
    CHECK(gps.fix_valid, "fix valid");
    CHECK(nearf((float)gps.lat_deg, 10.0f, 0.0005f), "latitude 10.0 N");
    CHECK(nearf((float)gps.lon_deg, 77.5f, 0.0005f), "longitude 77.5 E");
    CHECK(nearf(gps.speed_mps, 15.55f * 0.514444f, 0.05f), "speed knots->m/s");
    CHECK(nearf(gps.heading_deg, 180.25f, 0.05f), "heading parsed");

    append_nmea_cs("$GPGGA,123519,1000.0000,N,07730.0000,E,1,08,1.2,920.5,M,0.0,M,,", line, sizeof(line));
    CHECK(neo6m_parse_line(&gps, line, 5100U), "parse valid GPGGA");
    CHECK(gps.satellites == 8U, "8 satellites");
    CHECK(nearf(gps.hdop, 1.2f, 0.01f), "HDOP 1.2");
    CHECK(nearf(gps.altitude_m, 920.5f, 0.1f), "altitude parsed");

    /* South/West hemisphere test */
    append_nmea_cs("$GNRMC,123520,A,1230.0000,S,04515.0000,W,0.0,90.0,251226,,,A", line, sizeof(line));
    CHECK(neo6m_parse_line(&gps, line, 5200U), "parse GNRMC S/W");
    CHECK(gps.lat_deg < -12.49 && gps.lat_deg > -12.51, "southern lat negative");
    CHECK(gps.lon_deg < -45.24 && gps.lon_deg > -45.26, "western lon negative");

    /* Bad checksum rejected */
    CHECK(!neo6m_parse_line(&gps, "$GPRMC,123519,A,1000.0000,N,07730.0000,E,10.0,0.0,251226,,,A*00", 5300U),
          "reject bad checksum");
    CHECK(gps.sentences_bad_cs == 1U, "bad_cs incremented");

    /* Void fix clears valid flag */
    append_nmea_cs("$GPRMC,123521,V,,,,,,,251226,,,N", line, sizeof(line));
    CHECK(neo6m_parse_line(&gps, line, 5400U), "parse void RMC");
    CHECK(!gps.fix_valid, "void RMC clears fix_valid");
}

static void test_lora_toa(void) {
    printf("--- Testing SX1278 Time-on-Air ---\n");
    /* SF7, 125 kHz, CR 4/5, preamble 8, CRC on, explicit header, 40 bytes -> ~87.3 ms */
    float toa40 = sx1278_time_on_air_s(40, 7, 125000UL, 5, 8, true, false);
    CHECK(toa40 > 0.080f && toa40 < 0.095f, "SF7 40B ToA ~87.3 ms");
    /* SF12, 125 kHz, CR 4/5, 12 bytes -> > 900 ms (LDRO enabled) */
    float toa12 = sx1278_time_on_air_s(12, 12, 125000UL, 5, 8, true, false);
    CHECK(toa12 > 0.90f && toa12 < 1.8f, "SF12 12B ToA with LDRO");
}

static void test_collision_engine(void) {
    printf("--- Testing uncertainty-aware collision engine vs baseline ---\n");
    gg_collision_params_t p = gg_default_collision_params();
    gg_collision_result_t res;
    gg_vehicle_state_t a, b;

    memset(&a, 0, sizeof(a));
    memset(&b, 0, sizeof(b));
    a.valid_gps = true; a.valid_route = true; a.approaching = true;
    a.lat_deg = 9.9995; a.lon_deg = 77.5000; a.hdop = 1.2f; a.pos_unc_m = 3.0f;
    b.valid_gps = true; b.valid_route = true; b.approaching = true;
    b.lat_deg = 10.0005; b.lon_deg = 77.5003; b.hdop = 1.2f; b.pos_unc_m = 3.0f;

    /* 1. Missing peer MUST return CAUTION, never SAFE */
    gg_collision_evaluate(NULL, &p, &a, NULL, false, 0.085f, 1000U, &res);
    CHECK(res.risk == GG_RISK_CAUTION, "missing peer -> CAUTION");
    CHECK((res.reason_mask & GG_REASON_NO_PEER) != 0U, "NO_PEER reason set");

    /* 2. Stale/timed-out peer MUST return CAUTION, never SAFE */
    a.route_dist_m = 40.0f; a.speed_mps = 8.0f;
    b.route_dist_m = 40.0f; b.speed_mps = 8.0f; b.data_age_s = 4.2f;
    gg_collision_evaluate(NULL, &p, &a, &b, true, 0.085f, 2000U, &res);
    CHECK(res.risk == GG_RISK_CAUTION, "timed-out peer -> CAUTION");

    /* 3. Overlapping arrival intervals -> DANGER */
    b.data_age_s = 0.1f;
    a.route_dist_m = 40.0f; a.speed_mps = 8.0f; /* ETA ~5.0 s */
    b.route_dist_m = 42.0f; b.speed_mps = 8.4f; /* ETA ~5.0 s */
    gg_collision_evaluate(NULL, &p, &a, &b, true, 0.085f, 3000U, &res);
    CHECK(res.risk == GG_RISK_DANGER, "overlapping ETA intervals -> DANGER");
    CHECK(res.overlap_duration_s > 0.5f, "positive overlap duration");

    /* 4. Well-staggered arrival -> SAFE */
    a.route_dist_m = 18.0f; a.speed_mps = 10.0f; /* ETA ~1.8 s */
    b.route_dist_m = 85.0f; b.speed_mps = 7.0f;  /* ETA ~12.1 s */
    a.lat_deg = 9.9998; b.lat_deg = 10.0008;
    gg_collision_evaluate(NULL, &p, &a, &b, true, 0.085f, 4000U, &res);
    CHECK(res.risk == GG_RISK_SAFE, "staggered ETA intervals -> SAFE");
    CHECK(res.interval_gap_s > 2.5f, "sufficient arrival gap");

    /* 5. High GPS uncertainty (HDOP spike) -> CAUTION (even if nominal ETA differs) */
    a.route_dist_m = 25.0f; a.speed_mps = 8.0f; a.hdop = 7.5f; a.pos_unc_m = 18.0f;
    b.route_dist_m = 65.0f; b.speed_mps = 8.0f; b.hdop = 7.2f; b.pos_unc_m = 18.0f;
    gg_collision_evaluate(NULL, &p, &a, &b, true, 0.085f, 5000U, &res);
    CHECK(res.risk != GG_RISK_SAFE, "high GPS uncertainty never SAFE");

    /* 6. Invalid ego GPS -> CAUTION */
    a.valid_gps = false; a.hdop = 1.2f; a.pos_unc_m = 3.0f;
    b.hdop = 1.2f; b.pos_unc_m = 3.0f;
    gg_collision_evaluate(NULL, &p, &a, &b, true, 0.085f, 6000U, &res);
    CHECK(res.risk == GG_RISK_CAUTION, "invalid ego GPS -> CAUTION");

    /* 7. Adjacent hairpin leg (close straight-line distance, NOT conflicting)
     *    -> Proposed = SAFE, Baseline = DANGER/CAUTION false alarm! */
    a.valid_gps = true; a.approaching = false; a.past_curve = false; a.route_dist_m = -12.0f;
    b.valid_gps = true; b.approaching = false; b.past_curve = false; b.route_dist_m = 18.0f;
    a.lat_deg = 10.00000; a.lon_deg = 77.50000;
    b.lat_deg = 10.00000; b.lon_deg = 77.50016; /* ~17.5 m straight line! */
    gg_collision_ctx_t ctx;
    gg_collision_ctx_init(&ctx);
    gg_collision_evaluate(&ctx, &p, &a, &b, true, 0.085f, 7000U, &res);
    CHECK(res.raw_risk == GG_RISK_SAFE, "non-conflicting hairpin leg -> SAFE");
    CHECK(res.baseline_risk == GG_RISK_DANGER, "fixed baseline falsely alarms DANGER");

    /* 8. Curve projection sanity */
    float rd = 0.0f; bool appr = false, past = false;
    bool in_corr = gg_project_onto_curve(9.99955, 77.50000, 0.0f,
                                         10.00000, 77.50000, 0.0f, 210.0f, 25.0f,
                                         &rd, &appr, &past);
    CHECK(in_corr && appr && !past && rd > 40.0f && rd < 60.0f, "curve projection leg A ~50m approaching");

    /* 9. Hysteresis holds DANGER before de-escalating */
    gg_collision_ctx_init(&ctx);
    a.approaching = true; b.approaching = true;
    a.route_dist_m = 35.0f; a.speed_mps = 8.0f;
    b.route_dist_m = 35.0f; b.speed_mps = 8.0f;
    gg_collision_evaluate(&ctx, &p, &a, &b, true, 0.085f, 10000U, &res);
    CHECK(res.risk == GG_RISK_DANGER, "escalate immediately to DANGER");
    a.route_dist_m = -20.0f; a.past_curve = true;
    gg_collision_evaluate(&ctx, &p, &a, &b, true, 0.085f, 10500U, &res);
    CHECK(res.risk != GG_RISK_SAFE, "hysteresis holds above SAFE during hold window");
    gg_collision_evaluate(&ctx, &p, &a, &b, true, 0.085f, 12000U, &res);
    CHECK(res.risk == GG_RISK_SAFE, "releases to SAFE after hold window");
}

int main(void) {
    printf("========================================\n");
    printf("  GHATGUARD Core Host Unit Tests\n");
    printf("========================================\n");
    test_packet_codec();
    test_rx_tracker();
    test_nmea_parser();
    test_lora_toa();
    test_collision_engine();
    printf("----------------------------------------\n");
    printf("RESULT: %d passed, %d failed\n", g_passed, g_failed);
    printf("========================================\n");
    return (g_failed == 0) ? 0 : 1;
}
