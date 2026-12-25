#include "io_warning.h"
#include "gg_config.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include <string.h>

static void init_output(uint8_t pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
}

static void init_button(gg_button_t *b, uint8_t pin) {
    memset(b, 0, sizeof(*b));
    b->pin = pin;
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin); /* Active LOW button to GND */
}

void gg_io_init(gg_io_t *io) {
    if (!io) return;
    memset(io, 0, sizeof(*io));
    init_output(GG_LED_GREEN_PIN);
    init_output(GG_LED_YELLOW_PIN);
    init_output(GG_LED_RED_PIN);
    init_output(GG_BUZZER_PIN);
    init_button(&io->btn_mode, GG_BTN_MODE_PIN);
    init_button(&io->btn_action, GG_BTN_ACTION_PIN);
    io->last_risk = GG_RISK_CAUTION;
}

void gg_io_set_muted(gg_io_t *io, bool muted) {
    if (io) io->muted = muted;
}

void gg_io_update_warning(gg_io_t *io, gg_risk_level_t risk, uint32_t now_ms) {
    if (!io) return;

    /* Automatically unmute if risk escalates from SAFE/CAUTION into DANGER */
    if (risk == GG_RISK_DANGER && io->last_risk != GG_RISK_DANGER) {
        io->muted = false;
    }
    io->last_risk = risk;

    bool g = false, y = false, r = false, buz = false;
    uint32_t phase = now_ms % 1000U;

    switch (risk) {
        case GG_RISK_SAFE:
            g = true;
            break;

        case GG_RISK_CAUTION:
            /* Solid yellow + slow brief chirp every 2 s (if unmuted) */
            y = true;
            if (!io->muted && (now_ms % 2000U) < 90U) {
                buz = true;
            }
            break;

        case GG_RISK_DANGER:
            /* Rapid alternating red strobe + urgent double-beep */
            r = ((now_ms % 250U) < 150U);
            if (!io->muted && (phase < 180U || (phase >= 280U && phase < 460U) ||
                               (phase >= 560U && phase < 740U))) {
                buz = true;
            }
            break;
    }

    gpio_put(GG_LED_GREEN_PIN,  g ? 1 : 0);
    gpio_put(GG_LED_YELLOW_PIN, y ? 1 : 0);
    gpio_put(GG_LED_RED_PIN,    r ? 1 : 0);
    gpio_put(GG_BUZZER_PIN,     buz ? 1 : 0);
}

static btn_event_t poll_one_button(gg_button_t *b, uint32_t now_ms) {
    bool raw = !gpio_get(b->pin); /* Active LOW */
    if (raw != b->raw_pressed) {
        b->raw_pressed = raw;
        b->last_change_ms = now_ms;
    }

    btn_event_t ev = BTN_EV_NONE;
    if ((now_ms - b->last_change_ms) >= GG_BTN_DEBOUNCE_MS) {
        if (raw != b->stable_pressed) {
            b->stable_pressed = raw;
            if (raw) {
                b->press_start_ms = now_ms;
                b->long_fired = false;
            } else if (!b->long_fired) {
                ev = BTN_EV_SHORT;
            }
        } else if (raw && !b->long_fired &&
                   (now_ms - b->press_start_ms) >= GG_BTN_LONG_PRESS_MS) {
            b->long_fired = true;
            ev = BTN_EV_LONG;
        }
    }
    return ev;
}

void gg_io_poll_buttons(gg_io_t *io,
                        uint32_t now_ms,
                        btn_event_t *out_mode_ev,
                        btn_event_t *out_action_ev) {
    if (!io) return;
    btn_event_t m = poll_one_button(&io->btn_mode, now_ms);
    btn_event_t a = poll_one_button(&io->btn_action, now_ms);
    if (out_mode_ev)   *out_mode_ev   = m;
    if (out_action_ev) *out_action_ev = a;
}

void gg_io_self_test(void) {
    gpio_put(GG_LED_GREEN_PIN, 1);  sleep_ms(120); gpio_put(GG_LED_GREEN_PIN, 0);
    gpio_put(GG_LED_YELLOW_PIN, 1); sleep_ms(120); gpio_put(GG_LED_YELLOW_PIN, 0);
    gpio_put(GG_LED_RED_PIN, 1);    gpio_put(GG_BUZZER_PIN, 1);
    sleep_ms(80);
    gpio_put(GG_BUZZER_PIN, 0);     sleep_ms(80);
    gpio_put(GG_LED_RED_PIN, 0);
}
