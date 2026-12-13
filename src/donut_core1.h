#ifndef DONUT_CORE1_H
#define DONUT_CORE1_H

#include "donut_config.h"

// Core 1: the timing-critical outputs (both motors' DShot frames and, while spinning, the heading
// LED). Everything else stays on core 0.
//
// In melty the LED edges and the translation push used to be decided once per main loop pass, so
// they landed up to one pass late (passes reach 1-2 ms with the accelerometer reads; 1 ms = 12 deg
// at 2000 rpm). Now core 0 publishes a plan: either fixed throttles, or the rotation model (where
// in the rotation the bot was at a given time, and the rotation period) plus the stick values.
// Core 1 runs a tight loop that works out the LED state and each DShot frame's throttles from that
// plan at the moment it acts, so the timing no longer depends on how long core 0's passes take.
//
// Safety:
//  - Core 0 publishes on every pass (every path through the drive code sets the motors). If no plan
//    arrives for CORE1_PLAN_TIMEOUT_US, core 1 cuts both motors to zero itself and keeps them there
//    until core 0 has published a stop (fixed zero throttle). Core 0 sees the cut
//    (core1_take_stale_cut), starts the input lockout and logs an 'X' event.
//  - Core 1 bumps a heartbeat every loop; core 0 only feeds the watchdog while it keeps moving.
//  - If core 1 stops, the DShot frames stop with it and the ESCs cut on signal loss.
//  - Flash writes pause core 1 (multicore lockout via flash_safe_execute).
//  - The plan is read with a sequence counter, so core 1 never acts on a half-written plan.

typedef struct {
    uint64_t t_ref_us;           // time_us_64() at which the rotation was at frac_ref
    double frac_ref;             // rotation fraction at t_ref_us (0 = heading, before the LED offset)
    double us_per_rotation;      // rotation period (> 0)
    double base;                 // base melty throttle -1..1 (after traction control)
    double translation;          // translation amount -1..1 (0 = just spin)
    double led_offset_frac;      // rotation fraction the LED arc is shifted by (LED_OFFSET_PERCENT)
    double led_half_width_frac;  // LED on within this fraction either side of the heading
    bool led_strobe;             // blank the LED every other half strobe period (accel rpm fallback)
} spin_plan_t;

// Launches core 1. Call once, after the DShot outputs are set up (motor_init_all does this).
void core1_start(void);
bool core1_running(void);

// Core 0: constant throttle commands (0-2000, 3D mode). Core 0 keeps driving the LED.
void core1_set_fixed(uint16_t m1, uint16_t m2);
// Core 0, melty: core 1 times both motors and the heading LED from this plan until the next one.
void core1_set_spin(const spin_plan_t* plan);
// Core 0: which motors may run (bit 0 = motor 1, bit 1 = motor 2); the others get zero throttle,
// whatever the plan says.
void core1_set_motors_enabled(uint8_t motors);
// The last fixed throttles core 0 published, and whether a spin plan has replaced them.
void core1_get_fixed(uint16_t* m1, uint16_t* m2, bool* spinning);

// Core 0, every pass: true once after core 1 cut the motors because the plan went stale.
// was_driving = a spin plan or a nonzero throttle was active at the time; stale_us = plan age then.
bool core1_take_stale_cut(bool* was_driving, uint32_t* stale_us);

// Core 0: feeds the watchdog, unless core 1's heartbeat has stopped for CORE1_HEARTBEAT_TIMEOUT_US.
void core1_watchdog_feed(void);

#endif
