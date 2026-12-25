#ifndef GG_CURVE_PROFILE_H
#define GG_CURVE_PROFILE_H

#include <stdint.h>

/* ============================================================================
 * Configurable Blind Ghat-Curve Conflict-Region Profile
 *
 * A real hairpin bend is modeled with:
 *   - Conflict zone center (latitude, longitude in WGS-84 degrees)
 *   - Two approach bearings (Leg A and Leg B) entering the blind apex
 *   - Conflict-region arc length (m)
 *
 * Default coordinates use a placeholder test site in Tamil Nadu / Western Ghats
 * style terrain (10.000000 N, 77.500000 E). Replace with your exact campus
 * curve or outdoor test coordinates before field trials.
 * ============================================================================ */

typedef struct {
    double center_lat_deg;
    double center_lon_deg;
    float  leg_a_in_bearing_deg;  /* Bearing of approach from Leg A toward apex */
    float  leg_b_in_bearing_deg;  /* Bearing of approach from Leg B toward apex */
    float  conflict_half_len_m;   /* Half-length of shared narrow curve apex */
    float  max_corridor_offset_m; /* Max perpendicular offset from curve road */
} gg_curve_profile_t;

static inline gg_curve_profile_t gg_default_curve_profile(void) {
    gg_curve_profile_t c;
    c.center_lat_deg        = 10.000000;
    c.center_lon_deg        = 77.500000;
    c.leg_a_in_bearing_deg  = 0.0f;     /* Approaching Northbound into bend */
    c.leg_b_in_bearing_deg  = 210.0f;   /* Approaching SSW around hairpin */
    c.conflict_half_len_m   = 4.0f;     /* 8 m total conflict zone */
    c.max_corridor_offset_m = 25.0f;
    return c;
}

#endif /* GG_CURVE_PROFILE_H */
