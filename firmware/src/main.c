/* ============================================================================
 * GHATGUARD — Uncertainty-Aware Adaptive Collision Warning Firmware
 * Target:  Raspberry Pi Pico H (RP2040)
 * Authors: Sam JS (953623106084), Murugesh A B (953623106068),
 *          Karthik M (953623106301)
 * Inst.:   Ramco Institute of Technology, Dept. of ECE
 * Guide:   Dr. V. Krishna Meera, Associate Professor
 * ============================================================================ */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"

#include "gg_config.h"
#include "gg_curve_profile.h"
#include "gg_packet.h"
#include "gg_collision.h"
#include "gg_sim.h"
#include "sx1278.h"
#include "neo6m.h"
#include "mpu6050.h"
#include "ssd1306.h"
#include "io_warning.h"

typedef enum {
    GG_MODE_HARDWARE   = 0,
    GG_MODE_SIMULATION = 1
} gg_mode_t;

typedef struct {
    uint8_t               vehicle_id;
    uint8_t               peer_id;
    gg_mode_t             mode;
    bool                  csv_enabled;
    bool                  manual_hazard;
    uint16_t              tx_seq;
    uint32_t              next_tx_ms;
    uint32_t              next_imu_ms;
    uint32_t              next_oled_ms;
    uint32_t              next_log_ms;
    float                 lora_toa_s;
    gg_risk_level_t       prev_risk;
    gg_curve_profile_t    curve;
    gg_collision_params_t params;
    gg_collision_ctx_t    coll_ctx;
    gg_collision_result_t last_res;
    gg_rx_tracker_t       rx_tracker;
    gg_sim_ctx_t          sim;
    sx1278_t              lora;
    neo6m_data_t          gps;
    mpu6050_t             imu;
    ssd1306_t             oled;
    gg_io_t               io;
    gg_vehicle_state_t    ego_state;
    gg_vehicle_state_t    peer_state;
    bool                  peer_available;
    char                  cli_buf[64];
    uint8_t               cli_len;
} gg_app_t;

static gg_app_t g_app;

static uint32_t now_ms(void) {
    return to_ms_since_boot(get_absolute_time());
}

static void init_i2c_bus(void) {
    i2c_init(GG_I2C_PORT, GG_I2C_BAUD_HZ);
    gpio_set_function(GG_I2C_PIN_SDA, GPIO_FUNC_I2C);
    gpio_set_function(GG_I2C_PIN_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(GG_I2C_PIN_SDA);
    gpio_pull_up(GG_I2C_PIN_SCL);
}

static void build_local_state(gg_app_t *app, uint32_t t_ms) {
    gg_vehicle_state_t *s = &app->ego_state;
    memset(s, 0, sizeof(*s));

    bool gps_ok = neo6m_is_valid(&app->gps, t_ms, GG_GPS_STALE_MS);
    s->valid_gps     = gps_ok;
    s->lat_deg       = app->gps.lat_deg;
    s->lon_deg       = app->gps.lon_deg;
    s->speed_mps     = app->gps.speed_mps;
    s->heading_deg   = app->gps.heading_deg;
    s->hdop          = app->gps.hdop;
    s->pos_unc_m     = app->gps.pos_unc_m;
    s->data_age_s    = gps_ok ? (float)(t_ms - app->gps.last_fix_ms) * 0.001f : 99.9f;
    s->hard_brake    = app->imu.initialized && app->imu.hard_brake;
    s->high_yaw      = app->imu.initialized && app->imu.high_yaw_rate;
    s->manual_hazard = app->manual_hazard;

    if (gps_ok) {
        float route_d = 0.0f;
        bool approaching = false, past = false;
        bool in_corridor = gg_project_onto_curve(
            app->gps.lat_deg, app->gps.lon_deg, app->gps.heading_deg,
            app->curve.center_lat_deg, app->curve.center_lon_deg,
            app->curve.leg_a_in_bearing_deg, app->curve.leg_b_in_bearing_deg,
            app->curve.max_corridor_offset_m,
            &route_d, &approaching, &past);
        s->valid_route  = in_corridor;
        s->route_dist_m = route_d;
        s->approaching  = approaching;
        s->past_curve   = past;
    } else {
        s->valid_route = false;
    }
}

static void packet_from_state(const gg_app_t *app,
                              const gg_vehicle_state_t *s,
                              uint32_t t_ms,
                              gg_packet_t *pkt) {
    memset(pkt, 0, sizeof(*pkt));
    pkt->version         = GG_PKT_VERSION;
    pkt->vehicle_id      = app->vehicle_id;
    pkt->seq_num         = app->tx_seq;
    pkt->tx_timestamp_ms = t_ms;
    pkt->lat_e7          = (int32_t)(s->lat_deg * 1e7);
    pkt->lon_e7          = (int32_t)(s->lon_deg * 1e7);

    float spd = s->speed_mps * 100.0f;
    if (spd < 0.0f) spd = 0.0f;
    if (spd > 65535.0f) spd = 65535.0f;
    pkt->speed_cms = (uint16_t)spd;

    float hdg = fmodf(s->heading_deg, 360.0f);
    if (hdg < 0.0f) hdg += 360.0f;
    uint32_t cdeg = (uint32_t)(hdg * 100.0f);
    if (cdeg >= 36000U) cdeg = 35999U;
    pkt->heading_cdeg = (uint16_t)cdeg;

    float hd = s->hdop * 10.0f;
    if (hd < 0.0f) hd = 0.0f;
    if (hd > 255.0f) hd = 255.0f;
    pkt->hdop_d10 = (uint8_t)hd;

    float pu = s->pos_unc_m * 10.0f;
    if (pu < 0.0f) pu = 0.0f;
    if (pu > 255.0f) pu = 255.0f;
    pkt->pos_unc_dm = (uint8_t)pu;
    pkt->satellites = app->gps.satellites;

    if (app->imu.initialized) {
        pkt->imu_ax_mg    = (int16_t)(app->imu.ax_g * 1000.0f);
        pkt->imu_ay_mg    = (int16_t)(app->imu.ay_g * 1000.0f);
        pkt->imu_az_mg    = (int16_t)(app->imu.az_g * 1000.0f);
        pkt->imu_gz_dps10 = (int16_t)(app->imu.gz_dps * 10.0f);
    }

    float rdm = s->route_dist_m * 10.0f;
    if (rdm < -32767.0f) rdm = -32767.0f;
    if (rdm >  32767.0f) rdm =  32767.0f;
    pkt->route_progress_dm = (int16_t)rdm;

    uint16_t fl = 0;
    if (s->valid_gps)                 fl |= GG_FLAG_GPS_VALID;
    if (app->imu.initialized)         fl |= GG_FLAG_IMU_VALID;
    if (app->mode == GG_MODE_SIMULATION) fl |= GG_FLAG_SIM_MODE;
    if (s->approaching)               fl |= GG_FLAG_APPROACHING;
    if (s->valid_route)               fl |= GG_FLAG_ROUTE_VALID;
    if (s->hard_brake)                fl |= GG_FLAG_HARD_BRAKE;
    if (s->high_yaw)                  fl |= GG_FLAG_HIGH_YAW_RATE;
    if (s->manual_hazard)             fl |= GG_FLAG_MANUAL_HAZARD;
    if (s->past_curve)                fl |= GG_FLAG_PAST_CURVE;
    pkt->flags = fl;
}

static void state_from_packet(const gg_packet_t *pkt, float age_s, gg_vehicle_state_t *s) {
    memset(s, 0, sizeof(*s));
    s->valid_gps     = (pkt->flags & GG_FLAG_GPS_VALID) != 0U;
    s->valid_route   = (pkt->flags & GG_FLAG_ROUTE_VALID) != 0U;
    s->approaching   = (pkt->flags & GG_FLAG_APPROACHING) != 0U;
    s->past_curve    = (pkt->flags & GG_FLAG_PAST_CURVE) != 0U;
    s->hard_brake    = (pkt->flags & GG_FLAG_HARD_BRAKE) != 0U;
    s->high_yaw      = (pkt->flags & GG_FLAG_HIGH_YAW_RATE) != 0U;
    s->manual_hazard = (pkt->flags & GG_FLAG_MANUAL_HAZARD) != 0U;
    s->lat_deg       = (double)pkt->lat_e7 * 1e-7;
    s->lon_deg       = (double)pkt->lon_e7 * 1e-7;
    s->speed_mps     = (float)pkt->speed_cms * 0.01f;
    s->heading_deg   = (float)pkt->heading_cdeg * 0.01f;
    s->hdop          = (float)pkt->hdop_d10 * 0.1f;
    s->pos_unc_m     = (float)pkt->pos_unc_dm * 0.1f;
    s->route_dist_m  = (float)pkt->route_progress_dm * 0.1f;
    s->data_age_s    = age_s;
}

static void oled_draw_dashboard(gg_app_t *app, uint32_t t_ms) {
    if (!app->oled.initialized) return;
    ssd1306_t *o = &app->oled;
    char line[32];
    char reason[20];
    ssd1306_clear(o);

    /* Top header bar: Vehicle ID + Mode + RSSI */
    const char *id_ch = (app->vehicle_id == GG_VEHICLE_ID_A) ? "A" : "B";
    const char *mode_s = (app->mode == GG_MODE_SIMULATION) ? "SIM" : "HW";
    if (app->lora.initialized && app->rx_tracker.has_peer) {
        snprintf(line, sizeof(line), "GG-%s %s %ddBm", id_ch, mode_s, app->rx_tracker.last_rssi_dbm);
    } else if (app->mode == GG_MODE_SIMULATION) {
        snprintf(line, sizeof(line), "GG-%s %s:%s", id_ch, mode_s, gg_sim_scenario_name(app->sim.scenario));
    } else {
        snprintf(line, sizeof(line), "GG-%s %s NO-RF", id_ch, mode_s);
    }
    ssd1306_draw_text(o, 0, 0, line, true, 1);
    ssd1306_draw_hline(o, 0, 9, 128, true);

    /* Large Risk banner */
    const char *risk_s = gg_risk_level_str(app->last_res.risk);
    if (app->last_res.risk == GG_RISK_DANGER) {
        ssd1306_fill_rect(o, 0, 12, 128, 18, true);
        ssd1306_draw_text(o, 28, 14, risk_s, false, 2);
    } else {
        ssd1306_draw_rect(o, 0, 12, 128, 18, true);
        int x = (app->last_res.risk == GG_RISK_CAUTION) ? 22 : 40;
        ssd1306_draw_text(o, x, 14, risk_s, true, 2);
    }

    /* Reason + Baseline comparison */
    gg_reason_primary_str(app->last_res.reason_mask, reason, sizeof(reason));
    snprintf(line, sizeof(line), "%-12s BL:%s", reason,
             gg_risk_level_str(app->last_res.baseline_risk)[0] == 'D' ? "DNG" :
             gg_risk_level_str(app->last_res.baseline_risk)[0] == 'C' ? "CAU" : "SAF");
    ssd1306_draw_text(o, 0, 33, line, true, 1);

    /* Ego & Peer speeds + route distance */
    snprintf(line, sizeof(line), "E:%4.1fm/s D:%4.0fm", app->ego_state.speed_mps, app->ego_state.route_dist_m);
    ssd1306_draw_text(o, 0, 44, line, true, 1);

    /* Arrival interval or status */
    if (app->peer_available && app->last_res.ego_t_high_s > 0.0f) {
        snprintf(line, sizeof(line), "A:%.1f-%.1f B:%.1f-%.1f",
                 app->last_res.ego_t_low_s, app->last_res.ego_t_high_s,
                 app->last_res.peer_t_low_s, app->last_res.peer_t_high_s);
    } else {
        float age = gg_rx_tracker_age_s(&app->rx_tracker, t_ms);
        if (age >= 0.0f) {
            snprintf(line, sizeof(line), "RX AGE: %.1fs PDR:%d%%",
                     age, (int)(gg_rx_tracker_pdr(&app->rx_tracker) * 100.0f));
        } else {
            snprintf(line, sizeof(line), "WAITING PEER %s...",
                     (app->peer_id == GG_VEHICLE_ID_A) ? "A" : "B");
        }
    }
    ssd1306_draw_text(o, 0, 55, line, true, 1);
    ssd1306_flush(o);
}

static void print_csv_header(void) {
    printf("DATA,t_ms,id,mode,scenario,risk,baseline,reason_hex,ego_d_m,ego_v_mps,peer_d_m,peer_v_mps,"
           "hdop,peer_age_s,ego_tl,ego_th,peer_tl,peer_th,overlap_s,gap_s,rssi_dbm,pdr\n");
}

static void log_csv_row(const gg_app_t *app, uint32_t t_ms) {
    if (!app->csv_enabled) return;
    const gg_collision_result_t *r = &app->last_res;
    printf("DATA,%lu,%c,%s,%d,%s,%s,0x%04X,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.2f\n",
           (unsigned long)t_ms,
           (app->vehicle_id == GG_VEHICLE_ID_A) ? 'A' : 'B',
           (app->mode == GG_MODE_SIMULATION) ? "SIM" : "HW",
           (int)app->sim.scenario,
           gg_risk_level_str(r->risk),
           gg_risk_level_str(r->baseline_risk),
           (unsigned)r->reason_mask,
           app->ego_state.route_dist_m,
           app->ego_state.speed_mps,
           app->peer_available ? app->peer_state.route_dist_m : -999.0f,
           app->peer_available ? app->peer_state.speed_mps : 0.0f,
           app->ego_state.hdop,
           app->peer_available ? app->peer_state.data_age_s : -1.0f,
           r->ego_t_low_s, r->ego_t_high_s,
           r->peer_t_low_s, r->peer_t_high_s,
           r->overlap_duration_s, r->interval_gap_s,
           app->rx_tracker.last_rssi_dbm,
           gg_rx_tracker_pdr(&app->rx_tracker));
}

static void print_status(const gg_app_t *app, uint32_t t_ms) {
    printf("\n=== GHATGUARD STATUS (t=%lu ms) ===\n", (unsigned long)t_ms);
    printf("Version  : %s  | Vehicle ID: %c (peer %c)\n",
           GG_FIRMWARE_VERSION,
           (app->vehicle_id == GG_VEHICLE_ID_A) ? 'A' : 'B',
           (app->peer_id == GG_VEHICLE_ID_A) ? 'A' : 'B');
    printf("Mode     : %s (sim scenario %d: %s)\n",
           (app->mode == GG_MODE_SIMULATION) ? "SIMULATION" : "HARDWARE",
           (int)app->sim.scenario, gg_sim_scenario_name(app->sim.scenario));
    printf("LoRa     : %s (ver=0x%02X, ToA=%.1f ms, tx_ok=%lu, rx_ok=%lu, crc_err=%lu, dup=%lu)\n",
           app->lora.initialized ? "READY" : "ABSENT/FAULT",
           app->lora.chip_version, app->lora_toa_s * 1000.0f,
           (unsigned long)app->lora.tx_ok,
           (unsigned long)app->rx_tracker.rx_valid_count,
           (unsigned long)app->rx_tracker.rx_crc_err_count,
           (unsigned long)app->rx_tracker.rx_dup_count);
    printf("GPS      : fix=%d sats=%u hdop=%.2f ok=%lu bad_cs=%lu\n",
           app->gps.fix_valid ? 1 : 0, app->gps.satellites, app->gps.hdop,
           (unsigned long)app->gps.sentences_ok,
           (unsigned long)app->gps.sentences_bad_cs);
    printf("IMU      : %s (who=0x%02X, ok=%lu, err=%lu)\n",
           app->imu.initialized ? "READY" : "ABSENT/FAULT",
           app->imu.who_am_i,
           (unsigned long)app->imu.read_ok,
           (unsigned long)app->imu.read_err);
    printf("OLED     : %s\n", app->oled.initialized ? "READY" : "ABSENT/FAULT");
    printf("Risk     : %s (baseline: %s) reason=0x%04X muted=%d\n",
           gg_risk_level_str(app->last_res.risk),
           gg_risk_level_str(app->last_res.baseline_risk),
           (unsigned)app->last_res.reason_mask,
           app->io.muted ? 1 : 0);
    printf("===================================\n");
}

static void handle_cli_cmd(gg_app_t *app, const char *cmd, uint32_t t_ms) {
    if (strcmp(cmd, "help") == 0) {
        printf("Commands: help | status | mode hw | mode sim | scen <0-5> | "
               "id A | id B | mute | hazard | csv on | csv off | cal | reset\n");
    } else if (strcmp(cmd, "status") == 0) {
        print_status(app, t_ms);
    } else if (strcmp(cmd, "mode hw") == 0) {
        app->mode = GG_MODE_HARDWARE;
        gg_collision_ctx_init(&app->coll_ctx);
        printf("# Mode -> HARDWARE\n");
    } else if (strcmp(cmd, "mode sim") == 0) {
        app->mode = GG_MODE_SIMULATION;
        gg_sim_set_scenario(&app->sim, app->sim.scenario, t_ms);
        gg_collision_ctx_init(&app->coll_ctx);
        printf("# Mode -> SIMULATION (%s)\n", gg_sim_scenario_name(app->sim.scenario));
    } else if (strncmp(cmd, "scen ", 5) == 0) {
        int sc = atoi(cmd + 5);
        if (sc >= 0 && sc < (int)GG_SIM_SCENARIO_COUNT) {
            app->mode = GG_MODE_SIMULATION;
            gg_sim_set_scenario(&app->sim, (gg_sim_scenario_t)sc, t_ms);
            gg_collision_ctx_init(&app->coll_ctx);
            printf("# Scenario -> %d (%s)\n", sc, gg_sim_scenario_name((gg_sim_scenario_t)sc));
        } else {
            printf("# Invalid scenario (0..%d)\n", (int)GG_SIM_SCENARIO_COUNT - 1);
        }
    } else if (strcmp(cmd, "id A") == 0) {
        app->vehicle_id = GG_VEHICLE_ID_A;
        app->peer_id    = GG_VEHICLE_ID_B;
        gg_rx_tracker_init(&app->rx_tracker, app->peer_id);
        printf("# Vehicle ID -> A (peer B)\n");
    } else if (strcmp(cmd, "id B") == 0) {
        app->vehicle_id = GG_VEHICLE_ID_B;
        app->peer_id    = GG_VEHICLE_ID_A;
        gg_rx_tracker_init(&app->rx_tracker, app->peer_id);
        printf("# Vehicle ID -> B (peer A)\n");
    } else if (strcmp(cmd, "mute") == 0) {
        gg_io_set_muted(&app->io, !app->io.muted);
        printf("# Muted -> %d\n", app->io.muted ? 1 : 0);
    } else if (strcmp(cmd, "hazard") == 0) {
        app->manual_hazard = !app->manual_hazard;
        printf("# Manual hazard -> %d\n", app->manual_hazard ? 1 : 0);
    } else if (strcmp(cmd, "csv on") == 0) {
        app->csv_enabled = true;
        print_csv_header();
    } else if (strcmp(cmd, "csv off") == 0) {
        app->csv_enabled = false;
        printf("# CSV off\n");
    } else if (strcmp(cmd, "cal") == 0) {
        bool ok = mpu6050_calibrate(&app->imu, 40);
        printf("# IMU calibration: %s\n", ok ? "OK" : "FAILED");
    } else if (strcmp(cmd, "reset") == 0) {
        gg_rx_tracker_init(&app->rx_tracker, app->peer_id);
        gg_collision_ctx_init(&app->coll_ctx);
        app->tx_seq = 0U;
        printf("# Stats reset\n");
    } else if (cmd[0] != '\0') {
        printf("# Unknown cmd '%s' (type 'help')\n", cmd);
    }
}

static void poll_usb_cli(gg_app_t *app, uint32_t t_ms) {
    int ch;
    while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        char c = (char)ch;
        if (c == '\r' || c == '\n') {
            if (app->cli_len > 0U) {
                app->cli_buf[app->cli_len] = '\0';
                handle_cli_cmd(app, app->cli_buf, t_ms);
                app->cli_len = 0U;
            }
        } else if (c == 0x08 || c == 0x7F) {
            if (app->cli_len > 0U) app->cli_len--;
        } else if (app->cli_len < (sizeof(app->cli_buf) - 1U)) {
            app->cli_buf[app->cli_len++] = c;
        }
    }
}

static void app_init(gg_app_t *app) {
    memset(app, 0, sizeof(*app));
    app->vehicle_id  = (uint8_t)GG_VEHICLE_ID;
    app->peer_id     = (app->vehicle_id == GG_VEHICLE_ID_A) ? GG_VEHICLE_ID_B : GG_VEHICLE_ID_A;
    app->mode        = GG_MODE_HARDWARE;
    app->csv_enabled = true;
    app->curve       = gg_default_curve_profile();
    app->params      = gg_default_collision_params();

    gg_collision_ctx_init(&app->coll_ctx);
    gg_rx_tracker_init(&app->rx_tracker, app->peer_id);

    uint32_t t_ms = now_ms();
    gg_sim_init(&app->sim, GG_SIM_HEAD_ON_CONFLICT, t_ms);

    gg_io_init(&app->io);
    gg_io_self_test();

    init_i2c_bus();
    if (ssd1306_init(&app->oled)) {
        ssd1306_clear(&app->oled);
        ssd1306_draw_text(&app->oled, 10, 12, "GHATGUARD", true, 2);
        char b[24];
        snprintf(b, sizeof(b), "NODE %c  v%s",
                 (app->vehicle_id == GG_VEHICLE_ID_A) ? 'A' : 'B',
                 GG_FIRMWARE_VERSION);
        ssd1306_draw_text(&app->oled, 18, 36, b, true, 1);
        ssd1306_draw_text(&app->oled, 12, 50, "RIT ECE  INIT...", true, 1);
        ssd1306_flush(&app->oled);
    }

    neo6m_hw_init(&app->gps);
    mpu6050_init(&app->imu);
    if (app->imu.initialized) {
        mpu6050_calibrate(&app->imu, 30);
    }

    sx1278_cfg_t rcfg;
    rcfg.freq_hz      = GG_LORA_FREQ_HZ;
    rcfg.tx_power_dbm = GG_LORA_TX_POWER_DBM;
    rcfg.sf           = GG_LORA_SF;
    rcfg.bw_hz        = GG_LORA_BW_HZ;
    rcfg.cr           = GG_LORA_CR;
    rcfg.preamble_len = GG_LORA_PREAMBLE_LEN;
    rcfg.sync_word    = GG_LORA_SYNC_WORD;
    rcfg.crc_enable   = true;

    app->lora_toa_s = sx1278_time_on_air_s(GG_PKT_WIRE_SIZE, rcfg.sf, rcfg.bw_hz,
                                           rcfg.cr, rcfg.preamble_len, true, false);
    sx1278_init(&app->lora, &rcfg);

    /* If neither LoRa nor GPS responds, default gently stays in HW mode with CAUTION
     * fail-safe; user can press MODE button or type 'mode sim' for tabletop demos. */
    uint32_t slot = (app->vehicle_id == GG_VEHICLE_ID_A) ? GG_TX_SLOT_OFFSET_A_MS : GG_TX_SLOT_OFFSET_B_MS;
    app->next_tx_ms   = t_ms + 300U + slot;
    app->next_imu_ms  = t_ms + GG_IMU_PERIOD_MS;
    app->next_oled_ms = t_ms + 600U;
    app->next_log_ms  = t_ms + GG_LOG_PERIOD_MS;
    app->prev_risk    = GG_RISK_CAUTION;
}

int main(void) {
    stdio_init_all();
    sleep_ms(350); /* Brief settle for USB CDC enumeration */

    app_init(&g_app);
    print_status(&g_app, now_ms());
    print_csv_header();

    while (true) {
        uint32_t t_ms = now_ms();

        /* 1. Poll USB serial commands */
        poll_usb_cli(&g_app, t_ms);

        /* 2. Poll debounced push buttons */
        btn_event_t ev_mode = BTN_EV_NONE, ev_act = BTN_EV_NONE;
        gg_io_poll_buttons(&g_app.io, t_ms, &ev_mode, &ev_act);
        if (ev_mode == BTN_EV_SHORT) {
            if (g_app.mode == GG_MODE_HARDWARE) {
                handle_cli_cmd(&g_app, "mode sim", t_ms);
            } else {
                handle_cli_cmd(&g_app, "mode hw", t_ms);
            }
        } else if (ev_mode == BTN_EV_LONG) {
            uint8_t next_sc = (uint8_t)((g_app.sim.scenario + 1U) % GG_SIM_SCENARIO_COUNT);
            char c[16];
            snprintf(c, sizeof(c), "scen %u", (unsigned)next_sc);
            handle_cli_cmd(&g_app, c, t_ms);
        }
        if (ev_act == BTN_EV_SHORT) {
            gg_io_set_muted(&g_app.io, !g_app.io.muted);
        } else if (ev_act == BTN_EV_LONG) {
            handle_cli_cmd(&g_app, "reset", t_ms);
            if (g_app.imu.initialized) mpu6050_calibrate(&g_app.imu, 30);
        }

        /* 3. Poll GPS UART stream continuously */
        neo6m_poll(&g_app.gps, t_ms);

        /* 4. Poll IMU @ 20 Hz */
        if ((int32_t)(t_ms - g_app.next_imu_ms) >= 0) {
            g_app.next_imu_ms = t_ms + GG_IMU_PERIOD_MS;
            if (g_app.imu.initialized) {
                mpu6050_read(&g_app.imu, GG_IMU_HARD_BRAKE_G, GG_IMU_HIGH_YAW_DPS);
            }
        }

        /* 5. Poll incoming LoRa packets */
        if (g_app.lora.initialized) {
            uint8_t rx_buf[64];
            int16_t rssi = -140;
            float snr = 0.0f;
            bool hw_crc_err = false;
            uint8_t rx_len = sx1278_poll_rx(&g_app.lora, rx_buf, sizeof(rx_buf),
                                            &rssi, &snr, &hw_crc_err);
            if (hw_crc_err) {
                g_app.rx_tracker.rx_crc_err_count++;
            } else if (rx_len > 0U) {
                gg_pkt_status_t pst = GG_PKT_OK;
                gg_rx_tracker_ingest(&g_app.rx_tracker, rx_buf, rx_len,
                                     t_ms, rssi, snr, g_app.lora_toa_s, &pst);
            }
        }
        gg_rx_tracker_update_age(&g_app.rx_tracker, t_ms,
                                 GG_PEER_STALE_MS, GG_PEER_TIMEOUT_MS);

        /* 6. Update Ego & Peer states (HW mode vs SIM mode) */
        if (g_app.mode == GG_MODE_SIMULATION) {
            bool sim_peer_ok = gg_sim_sample(&g_app.sim, t_ms, g_app.vehicle_id,
                                             &g_app.ego_state, &g_app.peer_state);
            g_app.peer_available = sim_peer_ok;
        } else {
            build_local_state(&g_app, t_ms);
            if (g_app.rx_tracker.has_peer) {
                float age_s = gg_rx_tracker_age_s(&g_app.rx_tracker, t_ms);
                state_from_packet(&g_app.rx_tracker.last_pkt, age_s, &g_app.peer_state);
                g_app.peer_available = true;
            } else {
                g_app.peer_available = false;
            }
        }

        /* 7. Slotted LoRa TX (transmits real OR sim state over the air when RF present!) */
        if (g_app.lora.initialized && (int32_t)(t_ms - g_app.next_tx_ms) >= 0) {
            gg_packet_t tx_pkt;
            uint8_t wire[GG_PKT_WIRE_SIZE];
            packet_from_state(&g_app, &g_app.ego_state, t_ms, &tx_pkt);
            if (gg_packet_encode(&tx_pkt, wire) == GG_PKT_OK) {
                sx1278_transmit(&g_app.lora, wire, GG_PKT_WIRE_SIZE, GG_LORA_TX_TIMEOUT_MS);
                g_app.tx_seq++;
            }
            g_app.next_tx_ms = t_ms + GG_TX_PERIOD_MS;
        }

        /* 8. Run collision assessment (both uncertainty-aware & fixed baseline) */
        float comm_delay = g_app.lora.initialized ? g_app.lora_toa_s : GG_COMM_DELAY_NOM_S;
        gg_collision_evaluate(&g_app.coll_ctx, &g_app.params,
                              &g_app.ego_state,
                              g_app.peer_available ? &g_app.peer_state : NULL,
                              g_app.peer_available,
                              comm_delay, t_ms, &g_app.last_res);

        /* 9. Update LEDs & active buzzer */
        gg_io_update_warning(&g_app.io, g_app.last_res.risk, t_ms);

        /* 10. Refresh OLED dashboard @ 5 Hz */
        if ((int32_t)(t_ms - g_app.next_oled_ms) >= 0) {
            g_app.next_oled_ms = t_ms + GG_OLED_PERIOD_MS;
            oled_draw_dashboard(&g_app, t_ms);
        }

        /* 11. Log CSV telemetry @ 2 Hz or immediately on risk transition */
        if (g_app.last_res.risk != g_app.prev_risk ||
            (int32_t)(t_ms - g_app.next_log_ms) >= 0) {
            g_app.prev_risk = g_app.last_res.risk;
            g_app.next_log_ms = t_ms + GG_LOG_PERIOD_MS;
            log_csv_row(&g_app, t_ms);
        }

        sleep_ms(10);
    }
    return 0;
}
