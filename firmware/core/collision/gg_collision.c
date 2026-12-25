#include "gg_collision.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float maxf(float a, float b) { return (a > b) ? a : b; }
static float minf(float a, float b) { return (a < b) ? a : b; }

static float angle_diff_deg(float a, float b) {
    float d = fmodf(a - b + 540.0f, 360.0f) - 180.0f;
    return fabsf(d);
}

gg_collision_params_t gg_default_collision_params(void) {
    gg_collision_params_t p;
    p.gps_base_uere_m     = 2.5f;
    p.gps_hdop_scale_m    = 2.5f;
    p.max_usable_unc_m    = 15.0f;
    p.speed_min_floor_mps = 0.35f;
    p.speed_base_unc_mps  = 0.25f;
    p.speed_rel_unc       = 0.08f;
    p.vehicle_length_m    = 4.2f;
    p.conflict_width_m    = 8.0f;
    p.exit_clearance_m    = 5.0f;
    p.comm_delay_margin_s = 0.040f;
    p.max_peer_stale_s    = 1.5f;
    p.max_peer_timeout_s  = 3.0f;
    p.warning_horizon_s   = 10.0f;
    p.danger_min_eta_s    = 3.5f;
    p.caution_gap_s       = 2.5f;
    p.driver_reaction_s   = 1.2f;
    p.brake_decel_mps2    = 4.0f;
    p.risk_hold_ms        = 1200U;
    p.baseline_caution_m  = 60.0f;
    p.baseline_danger_m   = 25.0f;
    return p;
}

void gg_collision_ctx_init(gg_collision_ctx_t *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->held_risk = GG_RISK_CAUTION; /* Fail-safe startup until verified */
}

float gg_haversine_m(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) {
    const double R = 6371000.0;
    double dlat = (lat2_deg - lat1_deg) * (M_PI / 180.0);
    double dlon = (lon2_deg - lon1_deg) * (M_PI / 180.0);
    double phi1 = lat1_deg * (M_PI / 180.0);
    double phi2 = lat2_deg * (M_PI / 180.0);
    double s1 = sin(dlat * 0.5);
    double s2 = sin(dlon * 0.5);
    double a  = s1 * s1 + cos(phi1) * cos(phi2) * s2 * s2;
    double c  = 2.0 * atan2(sqrt(a), sqrt(maxf(0.0f, (float)(1.0 - a))));
    return (float)(R * c);
}

bool gg_project_onto_curve(double lat_deg,
                           double lon_deg,
                           float  heading_deg,
                           double center_lat_deg,
                           double center_lon_deg,
                           float  leg_a_in_bearing_deg,
                           float  leg_b_in_bearing_deg,
                           float  corridor_max_m,
                           float *out_route_dist_m,
                           bool  *out_approaching,
                           bool  *out_past_curve) {
    /* Local ENU tangent-plane approximation (accurate < 1 cm over 1 km) */
    const double R = 6371000.0;
    double lat0_rad = center_lat_deg * (M_PI / 180.0);
    float east_m  = (float)((lon_deg - center_lon_deg) * (M_PI / 180.0) * R * cos(lat0_rad));
    float north_m = (float)((lat_deg - center_lat_deg) * (M_PI / 180.0) * R);

    /* Incoming unit vectors pointing INTO the conflict zone */
    float a_rad = leg_a_in_bearing_deg * (float)(M_PI / 180.0);
    float b_rad = leg_b_in_bearing_deg * (float)(M_PI / 180.0);
    float ax = sinf(a_rad), ay = cosf(a_rad);
    float bx = sinf(b_rad), by = cosf(b_rad);

    /* Signed distance along each leg BEFORE the apex (+ approaching, - past) */
    float s_a = -(east_m * ax + north_m * ay);
    float p_a = fabsf(east_m * ay - north_m * ax);

    float s_b = -(east_m * bx + north_m * by);
    float p_b = fabsf(east_m * by - north_m * bx);

    /* Select leg matching lowest perpendicular distance (tie-break by heading) */
    bool pick_a = (p_a <= p_b);
    if (fabsf(p_a - p_b) < 2.0f) {
        pick_a = (angle_diff_deg(heading_deg, leg_a_in_bearing_deg) <=
                  angle_diff_deg(heading_deg, leg_b_in_bearing_deg));
    }

    float perp = pick_a ? p_a : p_b;
    float s    = pick_a ? s_a : s_b;
    float leg_in_hdg = pick_a ? leg_a_in_bearing_deg : leg_b_in_bearing_deg;

    bool heading_toward = (angle_diff_deg(heading_deg, leg_in_hdg) < 75.0f);
    bool past = (s < -5.0f);

    if (out_route_dist_m) *out_route_dist_m = s;
    if (out_approaching)  *out_approaching  = (s >= -5.0f && heading_toward);
    if (out_past_curve)   *out_past_curve   = past;

    return (perp <= corridor_max_m);
}

static void compute_arrival_interval(const gg_vehicle_state_t *st,
                                     const gg_collision_params_t *p,
                                     float comm_delay_s,
                                     float *t_low,
                                     float *t_high,
                                     float *eff_margin_m,
                                     float *sigma_pos_m) {
    float base_pos = maxf(st->pos_unc_m, maxf(p->gps_base_uere_m, st->hdop * p->gps_hdop_scale_m));
    if (st->hard_brake || st->high_yaw) {
        base_pos += 1.5f;
    }
    *sigma_pos_m = base_pos;

    float v = maxf(0.0f, st->speed_mps);
    float age_total = maxf(0.0f, st->data_age_s) + maxf(0.0f, comm_delay_s);
    float spatial_unc = base_pos
                      + 0.5f * p->vehicle_length_m
                      + 0.5f * p->conflict_width_m
                      + age_total * v;
    *eff_margin_m = spatial_unc;

    float sigma_v = maxf(p->speed_base_unc_mps, p->speed_rel_unc * v);
    if (st->hard_brake) {
        /* Vehicle may slow abruptly; widen lower speed bound */
        sigma_v += 0.35f * v;
    }
    float v_min = maxf(p->speed_min_floor_mps, v - sigma_v);
    float v_max = maxf(p->speed_min_floor_mps, v + sigma_v);

    float d_nom  = maxf(0.0f, st->route_dist_m);
    float d_near = maxf(0.0f, d_nom - spatial_unc);
    float d_far  = maxf(0.0f, d_nom + spatial_unc);

    *t_low  = d_near / v_max;
    *t_high = minf(60.0f, d_far / v_min);
}

void gg_collision_evaluate(gg_collision_ctx_t *ctx,
                           const gg_collision_params_t *p,
                           const gg_vehicle_state_t *ego,
                           const gg_vehicle_state_t *peer,
                           bool has_peer,
                           float comm_delay_s,
                           uint32_t now_ms,
                           gg_collision_result_t *out) {
    if (!p || !ego || !out) return;
    memset(out, 0, sizeof(*out));
    out->interval_gap_s = 99.9f;

    /* Default fail-safe: never return SAFE without verified fresh data */
    gg_risk_level_t risk = GG_RISK_SAFE;
    uint16_t reasons = GG_REASON_NONE;

    /* Compute straight-line distance and baseline risk whenever coordinates exist */
    if (has_peer && ego->valid_gps && peer && peer->valid_gps) {
        out->straight_dist_m = gg_haversine_m(ego->lat_deg, ego->lon_deg,
                                              peer->lat_deg, peer->lon_deg);
    } else if (has_peer && peer && ego->valid_route && peer->valid_route) {
        /* Fallback distance in simulation mode if lat/lon are identical or synthetic */
        out->straight_dist_m = fabsf(ego->route_dist_m) + fabsf(peer->route_dist_m);
    } else {
        out->straight_dist_m = -1.0f;
    }

    float closing_mps = 0.0f;
    if (ctx && ctx->has_prev_dist && out->straight_dist_m >= 0.0f) {
        uint32_t dt_ms = now_ms - ctx->prev_eval_ms;
        if (dt_ms > 10U && dt_ms < 5000U) {
            closing_mps = (ctx->prev_straight_dist_m - out->straight_dist_m) / (dt_ms * 0.001f);
        }
    }
    if (ctx && out->straight_dist_m >= 0.0f) {
        ctx->prev_straight_dist_m = out->straight_dist_m;
        ctx->prev_eval_ms = now_ms;
        ctx->has_prev_dist = true;
    }
    out->baseline_closing_mps = closing_mps;

    /* Conventional fixed-threshold baseline (ignores uncertainty, curve legs, staleness) */
    if (!has_peer || out->straight_dist_m < 0.0f) {
        out->baseline_risk = GG_RISK_SAFE; /* Classic flaw: silent failure when data missing! */
    } else if (out->straight_dist_m <= p->baseline_danger_m && closing_mps >= -0.2f) {
        out->baseline_risk = GG_RISK_DANGER;
    } else if (out->straight_dist_m <= p->baseline_caution_m) {
        out->baseline_risk = GG_RISK_CAUTION;
    } else {
        out->baseline_risk = GG_RISK_SAFE;
    }

    /* Adaptive stopping time for ego vehicle */
    float v_ego = maxf(0.0f, ego->speed_mps);
    out->adaptive_stop_s = p->driver_reaction_s
                         + (v_ego / (2.0f * maxf(1.0f, p->brake_decel_mps2)))
                         + maxf(0.0f, comm_delay_s) + p->comm_delay_margin_s;

    /* ---- Gate 1: Presence, Freshness & Validity Checks (fail-safe CAUTION) ---- */
    if (!has_peer || !peer) {
        reasons |= GG_REASON_NO_PEER;
        risk = GG_RISK_CAUTION;
    } else {
        if (peer->data_age_s < 0.0f || peer->data_age_s > p->max_peer_timeout_s) {
            reasons |= GG_REASON_PEER_TIMEOUT;
            risk = GG_RISK_CAUTION;
        } else if (peer->data_age_s > p->max_peer_stale_s) {
            reasons |= GG_REASON_PEER_STALE;
            risk = GG_RISK_CAUTION;
        }
        if (!peer->valid_gps) {
            reasons |= GG_REASON_PEER_GPS_INVALID;
            risk = GG_RISK_CAUTION;
        }
        if (!peer->valid_route) {
            reasons |= GG_REASON_ROUTE_INVALID;
            risk = GG_RISK_CAUTION;
        }
    }

    if (!ego->valid_gps) {
        reasons |= GG_REASON_EGO_GPS_INVALID;
        risk = GG_RISK_CAUTION;
    }
    if (!ego->valid_route) {
        reasons |= GG_REASON_ROUTE_INVALID;
        risk = GG_RISK_CAUTION;
    }

    if (ego->hard_brake) reasons |= GG_REASON_HARD_BRAKE;
    if (ego->high_yaw)   reasons |= GG_REASON_HIGH_YAW;
    if (has_peer && peer && (peer->manual_hazard || peer->hard_brake)) {
        reasons |= GG_REASON_HAZARD_FLAG;
    }

    /* If we lack valid peer or route info, return fail-safe CAUTION immediately */
    if (reasons & (GG_REASON_NO_PEER | GG_REASON_PEER_TIMEOUT |
                   GG_REASON_EGO_GPS_INVALID | GG_REASON_PEER_GPS_INVALID |
                   GG_REASON_ROUTE_INVALID)) {
        out->raw_risk = GG_RISK_CAUTION;
        out->risk = GG_RISK_CAUTION;
        out->reason_mask = reasons;
        if (ctx) {
            ctx->held_risk = GG_RISK_CAUTION;
            ctx->hold_since_ms = now_ms;
        }
        return;
    }

    /* ---- Gate 2: Compute Arrival-Time Intervals ---- */
    float ego_sigma = 0.0f, peer_sigma = 0.0f;
    compute_arrival_interval(ego, p, 0.0f,
                             &out->ego_t_low_s, &out->ego_t_high_s,
                             &out->ego_eff_margin_m, &ego_sigma);
    compute_arrival_interval(peer, p, comm_delay_s + p->comm_delay_margin_s,
                             &out->peer_t_low_s, &out->peer_t_high_s,
                             &out->peer_eff_margin_m, &peer_sigma);

    bool high_unc = (ego_sigma > p->max_usable_unc_m || peer_sigma > p->max_usable_unc_m);
    if (high_unc) {
        reasons |= GG_REASON_HIGH_UNCERTAINTY;
    }

    /* ---- Gate 3: Departed / Past-Curve Clearance ---- */
    bool ego_past  = ego->past_curve  || (ego->route_dist_m  < -p->exit_clearance_m);
    bool peer_past = peer->past_curve || (peer->route_dist_m < -p->exit_clearance_m);
    if ((ego_past || peer_past) && !high_unc && !(reasons & GG_REASON_PEER_STALE)) {
        out->reason_mask = reasons | GG_REASON_DEPARTED;
        out->raw_risk = GG_RISK_SAFE;
        out->risk = GG_RISK_SAFE;
        if (ctx) {
            /* Allow quicker release once vehicles clearly departed */
            if (ctx->held_risk != GG_RISK_SAFE && (now_ms - ctx->hold_since_ms) < p->risk_hold_ms) {
                out->risk = (ctx->held_risk == GG_RISK_DANGER) ? GG_RISK_CAUTION : ctx->held_risk;
            } else {
                ctx->held_risk = GG_RISK_SAFE;
                ctx->hold_since_ms = now_ms;
            }
        }
        return;
    }

    /* ---- Gate 4: Non-Conflicting Approach Check ---- */
    bool both_approaching = (ego->approaching && peer->approaching);
    if (!both_approaching) {
        if (high_unc || (reasons & GG_REASON_PEER_STALE) || (reasons & GG_REASON_HAZARD_FLAG)) {
            risk = GG_RISK_CAUTION;
        } else {
            risk = GG_RISK_SAFE;
            reasons |= GG_REASON_SAME_DIR_CLEAR;
        }
    } else {
        /* ---- Gate 5: Interval Overlap & Gap Analysis ---- */
        float ov_start = maxf(out->ego_t_low_s, out->peer_t_low_s);
        float ov_end   = minf(out->ego_t_high_s, out->peer_t_high_s);
        float overlap  = ov_end - ov_start;

        if (overlap > 0.0f) {
            out->overlap_duration_s = overlap;
            out->interval_gap_s     = 0.0f;
            float ego_span  = maxf(0.1f, out->ego_t_high_s - out->ego_t_low_s);
            float peer_span = maxf(0.1f, out->peer_t_high_s - out->peer_t_low_s);
            float union_span = maxf(ov_end, maxf(out->ego_t_high_s, out->peer_t_high_s))
                             - minf(ov_start, minf(out->ego_t_low_s, out->peer_t_low_s));
            out->overlap_ratio = clampf(overlap / maxf(0.1f, minf(union_span, maxf(ego_span, peer_span))), 0.0f, 1.0f);

            if (ov_start <= p->warning_horizon_s) {
                reasons |= GG_REASON_INTERVAL_OVERLAP;
                if (ov_start <= maxf(p->danger_min_eta_s, out->adaptive_stop_s) ||
                    (out->ego_t_low_s <= out->adaptive_stop_s && out->peer_t_low_s <= out->adaptive_stop_s)) {
                    risk = GG_RISK_DANGER;
                    reasons |= GG_REASON_IMMINENT_ENTRY;
                } else {
                    /* Early overlap still inside warning horizon: DANGER if high overlap, else CAUTION */
                    risk = (out->overlap_duration_s >= 0.75f && !(reasons & GG_REASON_PEER_STALE))
                           ? GG_RISK_DANGER : GG_RISK_CAUTION;
                }
            } else {
                reasons |= GG_REASON_OUT_OF_HORIZON;
                risk = (high_unc || (reasons & GG_REASON_PEER_STALE)) ? GG_RISK_CAUTION : GG_RISK_SAFE;
            }
        } else {
            float gap = ov_start - ov_end; /* positive separation in seconds */
            out->overlap_duration_s = 0.0f;
            out->interval_gap_s     = gap;
            out->overlap_ratio      = 0.0f;

            float eff_caution_gap = p->caution_gap_s + (ego->hard_brake || peer->hard_brake ? 1.0f : 0.0f);
            float nearest_entry = minf(out->ego_t_low_s, out->peer_t_low_s);

            if (nearest_entry > p->warning_horizon_s) {
                reasons |= GG_REASON_OUT_OF_HORIZON;
                risk = (high_unc || (reasons & GG_REASON_PEER_STALE)) ? GG_RISK_CAUTION : GG_RISK_SAFE;
            } else if (gap <= eff_caution_gap) {
                reasons |= GG_REASON_SMALL_GAP;
                risk = GG_RISK_CAUTION;
            } else if (high_unc || (reasons & GG_REASON_PEER_STALE) || (reasons & GG_REASON_HAZARD_FLAG)) {
                risk = GG_RISK_CAUTION;
            } else {
                risk = GG_RISK_SAFE;
            }
        }

        /* Manual hazard from approaching peer always at least CAUTION */
        if (peer->manual_hazard && risk == GG_RISK_SAFE) {
            risk = GG_RISK_CAUTION;
        }
    }

    out->raw_risk = risk;
    out->reason_mask = reasons;

    /* ---- Hysteresis: escalate immediately, hold before de-escalating ---- */
    if (ctx) {
        if (risk >= ctx->held_risk) {
            ctx->held_risk = risk;
            ctx->hold_since_ms = now_ms;
            out->risk = risk;
        } else if ((now_ms - ctx->hold_since_ms) >= p->risk_hold_ms) {
            ctx->held_risk = risk;
            ctx->hold_since_ms = now_ms;
            out->risk = risk;
        } else {
            out->risk = ctx->held_risk;
        }
    } else {
        out->risk = risk;
    }
}

const char *gg_risk_level_str(gg_risk_level_t r) {
    switch (r) {
        case GG_RISK_SAFE:    return "SAFE";
        case GG_RISK_CAUTION: return "CAUTION";
        case GG_RISK_DANGER:  return "DANGER";
        default:              return "CAUTION";
    }
}

void gg_reason_primary_str(uint16_t mask, char *buf, uint16_t buf_len) {
    if (!buf || buf_len == 0U) return;
    const char *s = "CLEAR";
    if      (mask & GG_REASON_NO_PEER)          s = "NO PEER";
    else if (mask & GG_REASON_PEER_TIMEOUT)     s = "LINK LOST";
    else if (mask & GG_REASON_EGO_GPS_INVALID)  s = "MY GPS BAD";
    else if (mask & GG_REASON_PEER_GPS_INVALID) s = "PEER GPS BAD";
    else if (mask & GG_REASON_ROUTE_INVALID)    s = "NO ROUTE";
    else if (mask & GG_REASON_IMMINENT_ENTRY)   s = "ETA OVERLAP!";
    else if (mask & GG_REASON_INTERVAL_OVERLAP) s = "CONFLICT";
    else if (mask & GG_REASON_PEER_STALE)       s = "STALE DATA";
    else if (mask & GG_REASON_HIGH_UNCERTAINTY) s = "HIGH GPS UNC";
    else if (mask & GG_REASON_HAZARD_FLAG)      s = "HAZARD ALERT";
    else if (mask & GG_REASON_SMALL_GAP)        s = "LOW GAP";
    else if (mask & GG_REASON_DEPARTED)         s = "PASSED CURVE";
    else if (mask & GG_REASON_OUT_OF_HORIZON)   s = "FAR AWAY";
    else if (mask & GG_REASON_SAME_DIR_CLEAR)   s = "NO CONFLICT";
    snprintf(buf, buf_len, "%s", s);
}
