#ifndef GG_COLLISION_H
#define GG_COLLISION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * GHATGUARD Collision Assessment Engine
 *
 * Implements BOTH:
 *   1) Proposed Uncertainty-Aware Adaptive Arrival-Time Interval algorithm
 *   2) Conventional Fixed-Threshold Straight-Line Distance baseline algorithm
 *
 * Pure portable C11 (zero Pico SDK dependency) so identical code runs on
 * RP2040 hardware and in host-side C unit tests.
 * ============================================================================ */

typedef enum {
    GG_RISK_SAFE    = 0,
    GG_RISK_CAUTION = 1,
    GG_RISK_DANGER  = 2
} gg_risk_level_t;

/* Bitmask explaining WHY a risk level was produced */
#define GG_REASON_NONE              0x0000U
#define GG_REASON_NO_PEER           (1U << 0)
#define GG_REASON_PEER_TIMEOUT      (1U << 1)
#define GG_REASON_PEER_STALE        (1U << 2)
#define GG_REASON_EGO_GPS_INVALID   (1U << 3)
#define GG_REASON_PEER_GPS_INVALID  (1U << 4)
#define GG_REASON_ROUTE_INVALID     (1U << 5)
#define GG_REASON_HIGH_UNCERTAINTY  (1U << 6)
#define GG_REASON_INTERVAL_OVERLAP  (1U << 7)
#define GG_REASON_SMALL_GAP         (1U << 8)
#define GG_REASON_IMMINENT_ENTRY    (1U << 9)
#define GG_REASON_HAZARD_FLAG       (1U << 10)
#define GG_REASON_DEPARTED          (1U << 11)
#define GG_REASON_OUT_OF_HORIZON    (1U << 12)
#define GG_REASON_HARD_BRAKE        (1U << 13)
#define GG_REASON_HIGH_YAW          (1U << 14)
#define GG_REASON_SAME_DIR_CLEAR    (1U << 15)

typedef struct {
    bool   valid_gps;
    bool   valid_route;
    bool   approaching;
    bool   past_curve;
    bool   hard_brake;
    bool   high_yaw;
    bool   manual_hazard;
    double lat_deg;
    double lon_deg;
    float  speed_mps;
    float  heading_deg;
    float  hdop;
    float  pos_unc_m;         /* Horizontal position std/CEP (m) */
    float  route_dist_m;      /* Signed distance to conflict center (m), + = approaching */
    float  data_age_s;        /* Age of this state estimate (s) */
} gg_vehicle_state_t;

typedef struct {
    float    gps_base_uere_m;
    float    gps_hdop_scale_m;
    float    max_usable_unc_m;
    float    speed_min_floor_mps;
    float    speed_base_unc_mps;
    float    speed_rel_unc;
    float    vehicle_length_m;
    float    conflict_width_m;
    float    exit_clearance_m;
    float    comm_delay_margin_s;
    float    max_peer_stale_s;
    float    max_peer_timeout_s;
    float    warning_horizon_s;
    float    danger_min_eta_s;
    float    caution_gap_s;
    float    driver_reaction_s;
    float    brake_decel_mps2;
    uint32_t risk_hold_ms;
    float    baseline_caution_m;
    float    baseline_danger_m;
} gg_collision_params_t;

typedef struct {
    /* Proposed uncertainty-aware output */
    gg_risk_level_t risk;
    gg_risk_level_t raw_risk;          /* Before hysteresis */
    uint16_t        reason_mask;
    float           ego_t_low_s;
    float           ego_t_high_s;
    float           peer_t_low_s;
    float           peer_t_high_s;
    float           ego_eff_margin_m;  /* Expanded spatial uncertainty margin */
    float           peer_eff_margin_m;
    float           overlap_duration_s;
    float           interval_gap_s;    /* 0 if overlapping, >0 if separated */
    float           overlap_ratio;     /* 0..1 proxy for conflict confidence */
    float           adaptive_stop_s;   /* Reaction + braking + comm time */
    float           straight_dist_m;   /* Haversine separation (for telemetry) */

    /* Conventional fixed-threshold baseline output */
    gg_risk_level_t baseline_risk;
    float           baseline_closing_mps;
} gg_collision_result_t;

typedef struct {
    gg_risk_level_t held_risk;
    uint32_t        hold_since_ms;
    float           prev_straight_dist_m;
    uint32_t        prev_eval_ms;
    bool            has_prev_dist;
} gg_collision_ctx_t;

gg_collision_params_t gg_default_collision_params(void);
void gg_collision_ctx_init(gg_collision_ctx_t *ctx);

/* Geographic helper: Haversine distance between two WGS-84 points (meters) */
float gg_haversine_m(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg);

/* Project GPS position + heading onto a blind-curve conflict zone.
 * Outputs signed route_dist_m (+ approaching, - past) and sets approaching flag.
 * Returns true if the point is within corridor_max_m of either leg. */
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
                           bool  *out_past_curve);

/* Evaluate both uncertainty-aware and baseline collision risk. */
void gg_collision_evaluate(gg_collision_ctx_t *ctx,
                           const gg_collision_params_t *p,
                           const gg_vehicle_state_t *ego,
                           const gg_vehicle_state_t *peer,
                           bool has_peer,
                           float comm_delay_s,
                           uint32_t now_ms,
                           gg_collision_result_t *out);

const char *gg_risk_level_str(gg_risk_level_t r);

/* Format primary reason string into buf (compact, OLED-friendly) */
void gg_reason_primary_str(uint16_t mask, char *buf, uint16_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* GG_COLLISION_H */
