#ifndef GG_SIM_H
#define GG_SIM_H

#include <stdint.h>
#include "gg_collision.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    GG_SIM_HEAD_ON_CONFLICT     = 0,
    GG_SIM_SAFE_STAGGERED       = 1,
    GG_SIM_HIGH_GPS_UNCERTAINTY = 2,
    GG_SIM_LORA_PACKET_LOSS     = 3,
    GG_SIM_HIGH_SPEED_DESCENT   = 4,
    GG_SIM_HAIRPIN_FALSE_ALARM  = 5,
    GG_SIM_SCENARIO_COUNT       = 6
} gg_sim_scenario_t;

typedef struct {
    gg_sim_scenario_t scenario;
    uint32_t          start_ms;
    float             duration_s;
} gg_sim_ctx_t;

void gg_sim_init(gg_sim_ctx_t *sim, gg_sim_scenario_t sc, uint32_t now_ms);
void gg_sim_set_scenario(gg_sim_ctx_t *sim, gg_sim_scenario_t sc, uint32_t now_ms);
const char *gg_sim_scenario_name(gg_sim_scenario_t sc);

/* Generate synthetic ego & peer vehicle states at time now_ms.
 * vehicle_id: 1 = Vehicle A, 2 = Vehicle B.
 * Returns whether the simulated peer packet is considered "received". */
bool gg_sim_sample(gg_sim_ctx_t *sim,
                   uint32_t now_ms,
                   uint8_t vehicle_id,
                   gg_vehicle_state_t *ego_out,
                   gg_vehicle_state_t *peer_out);

#ifdef __cplusplus
}
#endif

#endif /* GG_SIM_H */
