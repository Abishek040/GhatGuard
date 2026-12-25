#ifndef IO_WARNING_H
#define IO_WARNING_H

#include <stdbool.h>
#include <stdint.h>
#include "gg_collision.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BTN_EV_NONE = 0,
    BTN_EV_SHORT,
    BTN_EV_LONG
} btn_event_t;

typedef struct {
    uint8_t  pin;
    bool     stable_pressed;
    bool     raw_pressed;
    bool     long_fired;
    uint32_t last_change_ms;
    uint32_t press_start_ms;
} gg_button_t;

typedef struct {
    gg_button_t btn_mode;
    gg_button_t btn_action;
    bool        muted;
    gg_risk_level_t last_risk;
} gg_io_t;

void gg_io_init(gg_io_t *io);
void gg_io_set_muted(gg_io_t *io, bool muted);

/* Non-blocking LED & active buzzer pattern update */
void gg_io_update_warning(gg_io_t *io, gg_risk_level_t risk, uint32_t now_ms);

/* Poll debounced button events */
void gg_io_poll_buttons(gg_io_t *io,
                        uint32_t now_ms,
                        btn_event_t *out_mode_ev,
                        btn_event_t *out_action_ev);

/* Startup self-test flash (non-annoying brief sweep) */
void gg_io_self_test(void);

#ifdef __cplusplus
}
#endif

#endif /* IO_WARNING_H */
