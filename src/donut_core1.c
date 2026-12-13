#include "donut_core1.h"
#include "donut_profile.h"
#include "motor_driver.h"
#include "led_driver.h"
#include "donut_drive.h"
#include "pico/multicore.h"
#include "pico/flash.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"

#ifndef TRANSLATION_LEAD_US
    #define TRANSLATION_LEAD_US 0
#endif

typedef struct {
    uint64_t published_us;  // when core 0 wrote this plan
    bool spinning;          // true: spin plan below; false: fixed throttles m1/m2
    uint16_t m1, m2;
    spin_plan_t spin;
} output_plan_t;

// Written only by core 0 (main loop), read by core 1. plan_seq is odd while a write is in progress;
// the reader retries until it sees the same even value before and after copying.
static output_plan_t plan;
static volatile uint32_t plan_seq = 0;

// core 0's own copy of the last fixed throttles (it's the only writer)
static uint16_t fixed_m1 = 0, fixed_m2 = 0;
static bool published_spinning = false;

static volatile bool running = false;
static volatile uint8_t motors_enabled = MOTORS_BOTH;
static volatile uint32_t heartbeat = 0;
static volatile bool stale_cut_pending = false;
static volatile bool stale_cut_was_driving = false;
static volatile uint32_t stale_cut_age_us = 0;

// ---------- core 0 side ----------

static void publish(const output_plan_t* p) {
    plan_seq++; // odd: write in progress
    __dmb();
    plan = *p;
    plan.published_us = time_us_64();
    __dmb();
    plan_seq++; // even: done
}

void core1_set_fixed(uint16_t m1, uint16_t m2) {
    fixed_m1 = m1;
    fixed_m2 = m2;
    published_spinning = false;
    output_plan_t p = { .spinning = false, .m1 = m1, .m2 = m2 };
    publish(&p);
}

void core1_set_spin(const spin_plan_t* spin) {
    published_spinning = true;
    output_plan_t p = { .spinning = true, .m1 = fixed_m1, .m2 = fixed_m2, .spin = *spin };
    publish(&p);
}

void core1_get_fixed(uint16_t* m1, uint16_t* m2, bool* spinning) {
    if (m1) *m1 = fixed_m1;
    if (m2) *m2 = fixed_m2;
    if (spinning) *spinning = published_spinning;
}

void core1_set_motors_enabled(uint8_t motors) {
    motors_enabled = motors;
}

bool core1_running(void) {
    return running;
}

bool core1_take_stale_cut(bool* was_driving, uint32_t* stale_us) {
    if (!stale_cut_pending) {
        return false;
    }
    if (was_driving) *was_driving = stale_cut_was_driving;
    if (stale_us) *stale_us = stale_cut_age_us;
    stale_cut_pending = false;
    return true;
}

void core1_watchdog_feed(void) {
    static uint32_t last_heartbeat = 0;
    static uint64_t last_change_us = 0;
    uint64_t now = time_us_64();
    uint32_t hb = heartbeat;
    // (right after a flash write core 1 was paused, so one pass may skip the feed; the next feeds)
    if (!running || hb != last_heartbeat || last_change_us == 0) {
        last_heartbeat = hb;
        last_change_us = now;
    }
    if (now - last_change_us <= CORE1_HEARTBEAT_TIMEOUT_US) {
        watchdog_update();
    }
}

// ---------- core 1 side ----------
//
// The loop and what it calls on every pass run from RAM (__not_in_flash_func): both cores fetch
// code from flash through one shared cache, and core 1 spinning in flash slowed core 0's main
// loop by ~20%. The DShot frame code (5 kHz) and cos (only while spinning) still run from flash.

static void __not_in_flash_func(read_plan)(output_plan_t* out) {
    uint32_t before, after;
    do {
        before = plan_seq;
        __dmb();
        *out = plan;
        __dmb();
        after = plan_seq;
    } while (before != after || (before & 1));
}

// rotation fraction (0..1) the spin plan puts the bot at, at time t
static double __not_in_flash_func(fraction_at)(const spin_plan_t* s, uint64_t t) {
    double f = s->frac_ref + (double)(int64_t)(t - s->t_ref_us) / s->us_per_rotation;
    double whole = (double)(int64_t)f; // floor() without a call into flash
    if (whole > f) {
        whole -= 1;
    }
    return f - whole;
}

// Melty motor throttles at time `now` (formerly handle_all_spin). Sinusoidal translation: one motor
// gets more and the other less throttle, following cos of the rotation angle, so the bot is pushed
// towards the heading; https://www.desmos.com/calculator/iwp9mwik4o shows the curves.
//
// TRANSLATION_LEAD_US: the wheel force follows the throttle a few ms late (ESC response, rotor
// inertia), so the push lands later in the rotation than commanded and the bot travels at an angle
// to the heading LED. Evaluating the modulation this far ahead makes the push land on the heading;
// a fixed time is the right angle at every rpm and either spin direction.
static void spin_throttles(const spin_plan_t* s, uint64_t now, uint16_t* m1, uint16_t* m2) {
    double base = s->base;
    double distance_to_edge = fmin(1 - fabs(base), fabs(base));
    double c = cos(2 * M_PI * fraction_at(s, now + TRANSLATION_LEAD_US));
    *m1 = percentThrottleToThrottleCommand(base + distance_to_edge * s->translation * c);
    *m2 = percentThrottleToThrottleCommand(base - distance_to_edge * s->translation * c);
}

// Heading LED at time `now` (formerly handle_spin_led): on within led_half_width_frac either side
// of the heading, shifted by led_offset_frac
static uint8_t __not_in_flash_func(spin_led)(const spin_plan_t* s, uint64_t now) {
    #ifdef RSSI_RPM_FALLBACK_LED_STROBE_US
        if (s->led_strobe && (now / (RSSI_RPM_FALLBACK_LED_STROBE_US / 2)) % 2) {
            return 0;
        }
    #endif
    double x = fraction_at(s, now) + s->led_offset_frac;
    if (x >= 1) {
        x -= 1; // fraction and offset are both < 1
    }
    return x >= 1 - s->led_half_width_frac || x <= s->led_half_width_frac;
}

static void __not_in_flash_func(core1_main)(void) {
    flash_safe_execute_core_init(); // lets core 0's flash writes pause this core
    running = true;

    bool cut = false;
    uint64_t cut_plan_us = 0;
    int last_led = -1;
    uint32_t next_frame_us = time_us_32();

    while (true) {
        PROF_START(PROF_CORE1);
        heartbeat++;

        output_plan_t p;
        read_plan(&p);
        uint64_t now = time_us_64(); // after the read, so it's never earlier than published_us
        uint64_t age = now - p.published_us;

        if (!cut && p.published_us != 0 && age > CORE1_PLAN_TIMEOUT_US) {
            // core 0 stopped updating (hung, or blocked: a flash write, a log dump, a USB stall)
            cut = true;
            cut_plan_us = p.published_us;
            stale_cut_was_driving = p.spinning || p.m1 != 0 || p.m2 != 0;
            stale_cut_age_us = age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
            stale_cut_pending = true;
        }
        if (cut && p.published_us != cut_plan_us && !p.spinning && p.m1 == 0 && p.m2 == 0) {
            cut = false; // core 0 is back and has stopped the motors itself
        }

        bool spinning = p.spinning && !cut && p.spin.us_per_rotation > 0;
        if (spinning) {
            int led = spin_led(&p.spin, now);
            if (led != last_led) {
                led_put(led);
                last_led = led;
            }
        } else {
            last_led = -1; // core 0 has the LED; take it over with a fresh write next time
        }

        uint32_t now32 = (uint32_t)now;
        if ((int32_t)(now32 - next_frame_us) >= 0) {
            // scheduled from now, not from the previous target: after a pause (flash write) there
            // is no burst of catch-up frames
            next_frame_us = now32 + DSHOT_FRAME_INTERVAL_US;
            uint16_t m1 = 0, m2 = 0;
            if (spinning) {
                spin_throttles(&p.spin, now, &m1, &m2);
            } else if (!cut) {
                m1 = p.m1;
                m2 = p.m2;
            }
            uint8_t enabled = motors_enabled;
            motor_send_frames((enabled & 1) ? m1 : 0, (enabled & 2) ? m2 : 0);
        }
        PROF_STOP(PROF_CORE1);
    }
}

void core1_start(void) {
    if (running) {
        return;
    }
    core1_set_fixed(0, 0);
    multicore_launch_core1(core1_main);
    while (!running) {
        tight_loop_contents();
    }
}
