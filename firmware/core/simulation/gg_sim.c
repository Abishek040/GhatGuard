#include "gg_sim.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static void offset_latlon(double base_lat, double base_lon,
                          float east_m, float north_m,
                          double *out_lat, double *out_lon) {
    const double R = 6371000.0;
    double lat0 = base_lat * (M_PI / 180.0);
    *out_lat = base_lat + (north_m / R) * (180.0 / M_PI);
    *out_lon = base_lon + (east_m / (R * cos(lat0))) * (180.0 / M_PI);
}

void gg_sim_init(gg_sim_ctx_t *sim, gg_sim_scenario_t sc, uint32_t now_ms) {
    if (!sim) return;
    sim->scenario   = (sc < GG_SIM_SCENARIO_COUNT) ? sc : GG_SIM_HEAD_ON_CONFLICT;
    sim->start_ms   = now_ms;
    sim->duration_s = 20.0f;
}

void gg_sim_set_scenario(gg_sim_ctx_t *sim, gg_sim_scenario_t sc, uint32_t now_ms) {
    gg_sim_init(sim, sc, now_ms);
}

const char *gg_sim_scenario_name(gg_sim_scenario_t sc) {
    switch (sc) {
        case GG_SIM_HEAD_ON_CONFLICT:     return "HEAD-ON";
        case GG_SIM_SAFE_STAGGERED:       return "STAGGERED";
        case GG_SIM_HIGH_GPS_UNCERTAINTY: return "HIGH UNC";
        case GG_SIM_LORA_PACKET_LOSS:     return "PKT LOSS";
        case GG_SIM_HIGH_SPEED_DESCENT:   return "FAST B";
        case GG_SIM_HAIRPIN_FALSE_ALARM:  return "ADJ LEG";
        default:                          return "UNKNOWN";
    }
}

bool gg_sim_sample(gg_sim_ctx_t *sim,
                   uint32_t now_ms,
                   uint8_t vehicle_id,
                   gg_vehicle_state_t *ego_out,
                   gg_vehicle_state_t *peer_out) {
    if (!sim || !ego_out || !peer_out) return false;

    const double c_lat = 10.000000;
    const double c_lon = 77.500000;

    float t = fmodf((float)(now_ms - sim->start_ms) * 0.001f, sim->duration_s);

    gg_vehicle_state_t a, b;
    memset(&a, 0, sizeof(a));
    memset(&b, 0, sizeof(b));

    a.valid_gps   = true; a.valid_route = true;
    a.approaching = true; a.hdop = 1.2f; a.pos_unc_m = 2.8f; a.data_age_s = 0.0f;
    b.valid_gps   = true; b.valid_route = true;
    b.approaching = true; b.hdop = 1.2f; b.pos_unc_m = 2.8f; b.data_age_s = 0.12f;

    bool peer_rx_ok = true;

    switch (sim->scenario) {
        case GG_SIM_HEAD_ON_CONFLICT:
            a.speed_mps = 8.0f; a.route_dist_m = 100.0f - a.speed_mps * t; a.heading_deg = 0.0f;
            b.speed_mps = 8.0f; b.route_dist_m = 100.0f - b.speed_mps * t; b.heading_deg = 210.0f;
            break;

        case GG_SIM_SAFE_STAGGERED:
            a.speed_mps = 10.0f; a.route_dist_m = 60.0f  - a.speed_mps * t; a.heading_deg = 0.0f;
            b.speed_mps = 7.0f;  b.route_dist_m = 115.0f - b.speed_mps * t; b.heading_deg = 210.0f;
            break;

        case GG_SIM_HIGH_GPS_UNCERTAINTY:
            a.speed_mps = 7.5f; a.route_dist_m = 95.0f - a.speed_mps * t; a.heading_deg = 0.0f;
            b.speed_mps = 7.5f; b.route_dist_m = 120.0f - b.speed_mps * t; b.heading_deg = 210.0f;
            /* Simulated canyon multipath spike between t = 4s and 14s */
            if (t >= 4.0f && t <= 14.0f) {
                a.hdop = 6.8f; a.pos_unc_m = 17.5f;
                b.hdop = 7.2f; b.pos_unc_m = 18.5f;
            }
            break;

        case GG_SIM_LORA_PACKET_LOSS:
            a.speed_mps = 8.0f; a.route_dist_m = 90.0f - a.speed_mps * t; a.heading_deg = 0.0f;
            b.speed_mps = 8.0f; b.route_dist_m = 95.0f - b.speed_mps * t; b.heading_deg = 210.0f;
            /* Complete occlusion dropout from t = 5s to 12s */
            if (t >= 5.0f && t <= 12.0f) {
                b.data_age_s = t - 4.8f;
                if (b.data_age_s > 3.0f) {
                    peer_rx_ok = false;
                }
            }
            break;

        case GG_SIM_HIGH_SPEED_DESCENT:
            a.speed_mps = 6.0f;  a.route_dist_m = 72.0f  - a.speed_mps * t; a.heading_deg = 0.0f;
            b.speed_mps = 14.0f; b.route_dist_m = 165.0f - b.speed_mps * t; b.heading_deg = 210.0f;
            if (t >= 6.0f && t <= 9.0f) b.hard_brake = true;
            break;

        case GG_SIM_HAIRPIN_FALSE_ALARM:
            /* Two vehicles close in straight-line distance (~18 m) but driving
             * AWAY / parallel on separated switchback legs -> NOT conflicting */
            a.speed_mps = 6.0f; a.route_dist_m = -15.0f - 2.0f * sinf(t * 0.4f);
            a.approaching = false; a.past_curve = false; a.heading_deg = 180.0f;
            b.speed_mps = 6.0f; b.route_dist_m = 18.0f;
            b.approaching = false; b.past_curve = false; b.heading_deg = 180.0f;
            offset_latlon(c_lat, c_lon, -9.0f, 0.0f, &a.lat_deg, &a.lon_deg);
            offset_latlon(c_lat, c_lon,  9.0f, 0.0f, &b.lat_deg, &b.lon_deg);
            goto done;

        default:
            break;
    }

    a.past_curve = (a.route_dist_m < -5.0f);
    b.past_curve = (b.route_dist_m < -5.0f);

    /* Compute synthetic WGS-84 coordinates along legs A (North) and B (210 deg) */
    offset_latlon(c_lat, c_lon, 0.0f, -a.route_dist_m, &a.lat_deg, &a.lon_deg);
    float b_rad = 210.0f * (float)(M_PI / 180.0);
    offset_latlon(c_lat, c_lon,
                  -b.route_dist_m * sinf(b_rad),
                  -b.route_dist_m * cosf(b_rad),
                  &b.lat_deg, &b.lon_deg);

done:
    if (vehicle_id == 2U) {
        *ego_out  = b;
        *peer_out = a;
        ego_out->data_age_s = 0.0f;
        peer_out->data_age_s = (sim->scenario == GG_SIM_LORA_PACKET_LOSS && t >= 5.0f && t <= 12.0f)
                               ? (t - 4.8f) : 0.12f;
    } else {
        *ego_out  = a;
        *peer_out = b;
    }
    return peer_rx_ok;
}
