#include "donut_traction.h"

#ifdef TRACTION_CONTROL

#include <stddef.h>
#include <string.h>
#include "donut_flash.h"

// motor rpm per bot rpm in use: the learnt/saved ratio (TC_RATIO_LEARN), or the configured one
static double ratio = TC_MOTOR_RPM_PER_BOT_RPM;

static bool enabled = TC_ENABLED_AT_BOOT;
static uint8_t state = TC_STATE_OFF;

static uint64_t last_call_us = 0;     // 0 = reset, next call starts a new spin-up
static uint64_t launch_start_us = 0;
static uint64_t last_accel_us = 0;
static uint64_t last_log_us = 0;

static double accel_rpm = 0;          // filtered, curve-corrected accelerometer rpm
static double wheel_motor_rpm = 0;    // filtered max motor rpm
static double ceiling_int = 1.0;      // integrated throttle cap
static double ceiling = 1.0;          // cap actually applied (integrator minus proportional term)
static double reference_rpm = 0;
static double launch_base_rpm = 0;   // bot speed the launch ramp starts from (already rolling)
static bool accel_trusted = false;    // latched once the accelerometer passes TC_ACCEL_TRUST_RPM
static double slip = 0;
static bool slip_valid = false;
static double applied_throttle = 0;   // what traction_limit_throttle returned last call

#ifdef TC_RATIO_LEARN
#define RATIO_MAGIC 0x52435254u // "TRCR"
// 2: records the bot. A board moved to the other bot (board 2, 3lb -> 1lb at the 2026-12-12
// competition) kept the other bot's ratio whenever it fell inside both bots' bounds (2.30-2.35).
// Version 1 records don't say which bot they're from, so they're ignored: the ratio starts from
// TC_MOTOR_RPM_PER_BOT_RPM and is learnt again (~10 s of steady spinning).
#define RATIO_VERSION 2
#ifdef BOT
    #define RATIO_BOT BOT
#else
    #define RATIO_BOT 0
#endif

// stored in the first page of the TC_RATIO_FLASH_OFFSET sector
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t bot;      // BOT it was learnt on
    float ratio;
    uint32_t checksum; // FNV-1a over everything above
} ratio_record_t;

_Static_assert(TC_RATIO_FLASH_OFFSET % FLASH_SECTOR_SIZE == 0, "TC_RATIO_FLASH_OFFSET must be sector aligned");
_Static_assert(TC_RATIO_FLASH_OFFSET + FLASH_SECTOR_SIZE <= RPM_CURVE_FLASH_OFFSET ||
               TC_RATIO_FLASH_OFFSET >= RPM_CURVE_FLASH_OFFSET + FLASH_SECTOR_SIZE,
               "TC_RATIO_FLASH_OFFSET overlaps the rpm curve's sector");

static bool ratio_flash_ok = false;
static bool ratio_from_flash = false;
static double saved_ratio = TC_MOTOR_RPM_PER_BOT_RPM; // what flash holds (or the default)
static uint64_t killed_since_us = 0;

static double accel_slow = 0;         // slower low pass of accel_rpm: the difference gives the slope
static uint64_t learn_last_us = 0;
static float lowest[TC_RATIO_LEARN_WINDOW]; // the window's lowest samples, ascending
static int n_lowest = 0;
static int window_n = 0;
#endif

#ifdef TC_TOGGLE_CHANNEL
static bool button_armed = false;
static bool button_held = false;
#endif

// first-order low pass with time constant TC_FILTER_TAU_US; the same filter on the wheel and bot
// rpm keeps their delays matched, so a spin-up doesn't look like slip just because one lags
static double low_pass(double prev, double x, uint64_t dt_us) {
    double k = (double)dt_us / (TC_FILTER_TAU_US + (double)dt_us);
    return prev + k * (x - prev);
}

static double clamp(double x, double lo, double hi) {
    return fmin(fmax(x, lo), hi);
}

#ifdef TC_RATIO_LEARN
static uint32_t ratio_checksum(const ratio_record_t* r) {
    const uint8_t* bytes = (const uint8_t*)r;
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < offsetof(ratio_record_t, checksum); i++) {
        h = (h ^ bytes[i]) * 16777619u;
    }
    return h;
}

static void persist_ratio(void) {
    ratio_record_t rec = { .magic = RATIO_MAGIC, .version = RATIO_VERSION, .bot = RATIO_BOT, .ratio = (float)ratio };
    rec.checksum = ratio_checksum(&rec);
    uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 0xFF, sizeof(page));
    memcpy(page, &rec, sizeof(rec));
    donut_flash_erase_sector(TC_RATIO_FLASH_OFFSET);
    donut_flash_program_page(TC_RATIO_FLASH_OFFSET, page);
    printf("TRACTION ratio %.3f written to flash (was %.3f)\n", ratio, saved_ratio);
    saved_ratio = ratio;
}

// One steady-spin sample of motor rpm / bot rpm. Keeps the window's lowest few; when the window is
// full, its 10th percentile pulls the ratio a step towards it.
static void learn_sample(float x) {
    int k = (int)(TC_RATIO_LEARN_WINDOW * TC_RATIO_LEARN_PERCENTILE);
    if (k < 1) {
        k = 1;
    }
    if (n_lowest < k || x < lowest[n_lowest - 1]) {
        int i = (n_lowest < k) ? n_lowest++ : n_lowest - 1; // a new slot, or replace the largest kept
        while (i > 0 && lowest[i - 1] > x) {
            lowest[i] = lowest[i - 1];
            i--;
        }
        lowest[i] = x;
    }
    if (++window_n < TC_RATIO_LEARN_WINDOW) {
        return;
    }
    double p = clamp(lowest[n_lowest - 1], TC_RATIO_MIN, TC_RATIO_MAX);
    double step = clamp(TC_RATIO_LEARN_GAIN * (p - ratio),
        -ratio * TC_RATIO_LEARN_MAX_DOWN, ratio * TC_RATIO_LEARN_MAX_UP);
    ratio = clamp(ratio + step, TC_RATIO_MIN, TC_RATIO_MAX);
    window_n = 0;
    n_lowest = 0;
}
#endif

static bool telemetry_fresh(motor_telemetry_t* m1, motor_telemetry_t* m2) {
    bool have1 = motor_get_telemetry(1, m1);
    bool have2 = motor_get_telemetry(2, m2);
    return have1 && have2 &&
        m1->erpm_age_us <= TC_MAX_ERPM_AGE_US && m2->erpm_age_us <= TC_MAX_ERPM_AGE_US;
}

// ESC start-up glitch filter (TC_START_GLITCH_*), one per motor: the rpm traction control believes
typedef struct {
    bool have;
    double rpm;             // last reading that counted
    uint64_t high_since_us; // when readings started jumping above it (0 = they aren't)
} rpm_gate_t;
static rpm_gate_t rpm_gates[2];

static double gate_rpm(rpm_gate_t* g, double reading, uint64_t now) {
    if (g->have && g->rpm < TC_START_GLITCH_FROM_RPM && reading > g->rpm + TC_START_GLITCH_JUMP_RPM) {
        if (g->high_since_us == 0) {
            g->high_since_us = now;
        }
        if (now - g->high_since_us < TC_START_GLITCH_CONFIRM_US) {
            return g->rpm; // not believed yet
        }
    }
    g->have = true;
    g->high_since_us = 0;
    g->rpm = reading;
    return reading;
}

// state when not limiting: what traction control would do if the throttle were applied now
static uint8_t idle_state(bool telemetry_ok) {
    if (!enabled || donut_motors_selected() != MOTORS_BOTH) {
        return TC_STATE_OFF;
    } else if (!(ratio > 0)) {
        return TC_STATE_UNCALIBRATED;
    } else if (!telemetry_ok) {
        return TC_STATE_NO_TELEMETRY;
    }
    return TC_STATE_WATCHING;
}

void traction_reset(void) {
    last_call_us = 0;
    ceiling_int = 1.0;
    ceiling = 1.0;
    slip_valid = false;
    // keep the state current while idle too, so the transmitter shows x.2 on the bench when an ESC
    // isn't sending eRPM (it used to sit at x.0 from boot until the first spin-up, which looked like
    // traction control was off; spinup_traction30.csv ran the whole spin-up at x.2, motor 2 silent)
    motor_telemetry_t m1, m2;
    state = idle_state(telemetry_fresh(&m1, &m2));
}

void traction_init(void) {
    #ifdef TC_RATIO_LEARN
        ratio_flash_ok = donut_flash_region_safe(TC_RATIO_FLASH_OFFSET, FLASH_SECTOR_SIZE);
        if (!ratio_flash_ok) {
            printf("TRACTION flash region overlaps firmware, the learnt ratio will not be saved\n");
        } else if (TC_MOTOR_RPM_PER_BOT_RPM > 0) { // 0 = log only: nothing to learn or load
            const ratio_record_t* r = (const ratio_record_t*)donut_flash_read_ptr(TC_RATIO_FLASH_OFFSET);
            if (r->magic == RATIO_MAGIC && r->version == RATIO_VERSION && r->checksum == ratio_checksum(r) &&
                r->bot == RATIO_BOT && isfinite(r->ratio) && r->ratio >= TC_RATIO_MIN && r->ratio <= TC_RATIO_MAX) {
                ratio = r->ratio;
                ratio_from_flash = true;
            } else if (r->magic == RATIO_MAGIC) {
                printf("TRACTION saved ratio ignored (version %lu, bot %lu, %.3f): learning again\n",
                    (unsigned long)r->version, (unsigned long)(r->version >= 2 ? r->bot : 0),
                    r->version >= 2 ? r->ratio : 0.0f);
            }
        }
        saved_ratio = ratio;
    #endif
    printf("TRACTION ratio %.3f (%s)\n", ratio, traction_ratio_learnt() ? "learnt, from flash" : "configured");
}

double traction_ratio(void) {
    return ratio;
}

bool traction_ratio_learnt(void) {
    #ifdef TC_RATIO_LEARN
        return ratio_from_flash || ratio != TC_MOTOR_RPM_PER_BOT_RPM;
    #else
        return false;
    #endif
}

bool traction_controls_throttle(void) {
    return state == TC_STATE_WATCHING || state == TC_STATE_LIMITING;
}

uint8_t traction_state(void) {
    return state;
}

double traction_ceiling(void) {
    return ceiling;
}

bool traction_slip(double* out) {
    *out = slip;
    return slip_valid;
}

double traction_target_slip(void) {
    #ifdef TC_SLIP_KNOB
        return TC_SLIP_KNOB_MIN + receiver_get_percent_for_channel(SLIDER_CH12) * (TC_SLIP_KNOB_MAX - TC_SLIP_KNOB_MIN);
    #else
        return TC_TARGET_SLIP;
    #endif
}

static int16_t logged_target_pct = -1; // -1 = log the target with the next record
static int32_t logged_ratio = -1;      // same for the ratio

static uint16_t clamp_u16(double x) {
    return (uint16_t)clamp(x, 0, UINT16_MAX);
}

static void log_tick(uint64_t now, const motor_telemetry_t* m1, const motor_telemetry_t* m2) {
    #ifdef USE_FLASH_LOGGER
        if (now - last_log_us < TC_LOG_INTERVAL_US) {
            return;
        }
        last_log_us = now;
        // both motors in one record: b = the faster motor's rpm, a = bit 7 set if that's motor 2,
        // bits 0-6 = how much slower the other motor is, in 32 rpm steps (saturates at 4064)
        uint16_t rpm1 = clamp_u16(m1->rpm);
        uint16_t rpm2 = clamp_u16(m2->rpm);
        bool m2_faster = rpm2 > rpm1;
        uint16_t fast = m2_faster ? rpm2 : rpm1;
        uint16_t slow = m2_faster ? rpm1 : rpm2;
        uint32_t steps = ((uint32_t)(fast - slow) + 16) / 32;
        logger_log_record('M', (uint8_t)((m2_faster ? 0x80 : 0) | (steps > 127 ? 127 : steps)), fast);
        logger_log_record('T', state, clamp_u16(accel_rpm));
        logger_log_record('U', (uint8_t)clamp(ceiling * 100.0 + 0.5, 0, 255), clamp_u16(reference_rpm));
        if (slip_valid) {
            // slip = a/100 - 1, so -1.00..+1.55 fits in a byte
            logger_log_record('V', (uint8_t)clamp((slip + 1.0) * 100.0 + 0.5, 0, 255),
                clamp_u16(wheel_motor_rpm / ratio));
        }
        // slip target, only when it changes (and once per spin-up): a = target * 100, b = raw CH12
        int16_t target_pct = (int16_t)clamp(traction_target_slip() * 100.0 + 0.5, 0, 255);
        if (target_pct != logged_target_pct) {
            logged_target_pct = target_pct;
            logger_log_record('S', (uint8_t)target_pct, receiver_get_channel(SLIDER_CH12));
        }
        // ratio in use, when it changes (and once per spin-up): b = ratio * 10000
        uint16_t ratio_x10000 = clamp_u16(ratio * 10000.0 + 0.5);
        if (ratio_x10000 != logged_ratio) {
            logged_ratio = ratio_x10000;
            logger_log_record('N', 0, ratio_x10000);
        }
    #endif
}

double traction_limit_throttle(double throttle) {
    uint64_t now = time_us_64();
    bool fresh_start = (last_call_us == 0);
    uint64_t dt_us = fresh_start ? 0 : now - last_call_us;
    if (dt_us > 10000) {
        dt_us = 10000; // a long stall (flash save etc.) shouldn't make one giant step
    }
    last_call_us = now;

    if (fresh_start) {
        launch_start_us = now;
        logged_target_pct = -1;
        logged_ratio = -1;
        last_accel_us = 0;
        accel_rpm = 0;
        wheel_motor_rpm = 0;
        ceiling_int = 1.0;
        ceiling = 1.0;
    }

    // ---- measurements (also gathered while off/uncalibrated, so the log can calibrate) ----

    motor_telemetry_t m1, m2;
    bool telemetry_ok = telemetry_fresh(&m1, &m2);
    if (telemetry_ok) {
        // the faster wheel is the one slipping (the log's 'M' records keep the raw readings)
        double motor_rpm = fmax(gate_rpm(&rpm_gates[0], m1.rpm, now), gate_rpm(&rpm_gates[1], m2.rpm, now));
        wheel_motor_rpm = fresh_start ? motor_rpm : low_pass(wheel_motor_rpm, motor_rpm, dt_us);
    }
    if (fresh_start) {
        // throttle reapplied while the bot is still coasting: the wheels were rolling unpowered,
        // so their speed is the bot's speed, and the launch ramp starts from there instead of 0
        // (from 0 it would read as huge slip and cut the throttle until the ramp caught up)
        launch_base_rpm = (telemetry_ok && ratio > 0) ?
            fmin(wheel_motor_rpm / ratio, TC_ACCEL_TRUST_RPM) : 0;
        accel_trusted = false;
    }

    if (last_accel_us == 0 || now - last_accel_us >= TC_ACCEL_INTERVAL_US) {
        uint64_t accel_dt = last_accel_us == 0 ? 0 : now - last_accel_us;
        last_accel_us = now;
        double raw = accel_read_raw_rpm_2accel();
        if (raw >= 0 && isfinite(raw)) {
            double corrected = raw * rpm_curve_factor(raw);
            accel_rpm = accel_dt == 0 ? corrected : low_pass(accel_rpm, corrected, accel_dt);
            #ifdef TC_RATIO_LEARN
                if (accel_dt == 0) {
                    accel_slow = accel_rpm;
                } else {
                    double k = (double)accel_dt / (TC_RATIO_LEARN_SLOW_TAU_US + (double)accel_dt);
                    accel_slow += k * (accel_rpm - accel_slow);
                }
            #endif
        }
    }

    // below TC_ACCEL_TRUST_RPM the accelerometer reading is mostly offset error and noise (it reads
    // ~330 rpm standing still), which would let the wheels slip at launch, so only the launch ramp
    // counts there. Once the accelerometer passes the threshold it takes over for the rest of the
    // spin-up: switching back and forth while it hovers around the threshold made the reference
    // jump every few ms (spinup_one.csv). The ramp stops at the threshold so the handover doesn't
    // jump either: a ramp running ahead of the real bot is exactly what lets the wheels burn out.
    if (accel_rpm >= TC_ACCEL_TRUST_RPM) {
        accel_trusted = true;
    }
    double launch_rpm = fmin(launch_base_rpm + TC_LAUNCH_RPM_PER_S * ((now - launch_start_us) / 1000000.0),
        TC_ACCEL_TRUST_RPM);
    reference_rpm = accel_trusted ? accel_rpm : launch_rpm;

    // ---- state ----

    uint8_t base = idle_state(telemetry_ok);
    if (base != TC_STATE_WATCHING || state < TC_STATE_WATCHING) {
        state = base; // LIMITING stays until the controller below decides otherwise
    }

    #ifdef TC_RATIO_LEARN
        // steady spinning only: the slope is how far the filtered rpm runs ahead of a slower filter
        // of it. Skips the first half second of a spin-up while the slow filter settles.
        if (TC_MOTOR_RPM_PER_BOT_RPM > 0 && telemetry_ok && donut_motors_selected() == MOTORS_BOTH && accel_trusted && !fresh_start &&
            now - launch_start_us >= 2 * TC_RATIO_LEARN_SLOW_TAU_US &&
            now - learn_last_us >= TC_RATIO_LEARN_INTERVAL_US) {
            learn_last_us = now;
            double slope = (accel_rpm - accel_slow) / ((TC_RATIO_LEARN_SLOW_TAU_US - TC_FILTER_TAU_US) / 1000000.0);
            if (accel_rpm >= TC_RATIO_LEARN_MIN_RPM && fabs(slope) <= TC_RATIO_LEARN_MAX_SLOPE &&
                applied_throttle >= TC_RATIO_LEARN_MIN_THROTTLE && wheel_motor_rpm > 0) {
                learn_sample((float)(wheel_motor_rpm / accel_rpm));
            }
        }
    #endif

    slip_valid = telemetry_ok && ratio > 0;
    if (slip_valid) {
        double wheel_rpm = wheel_motor_rpm / ratio;
        slip = (wheel_rpm - reference_rpm) / fmax(reference_rpm, TC_MIN_REF_RPM);
    }

    if (!traction_controls_throttle()) {
        ceiling_int = 1.0;
        ceiling = 1.0;
        log_tick(now, &m1, &m2);
        applied_throttle = fabs(throttle);
        return throttle;
    }

    // ---- controller: a throttle cap that drops fast on slip and recovers slowly ----

    double magnitude = fabs(throttle);
    double dt = dt_us / 1000000.0;
    double error = slip - traction_target_slip();
    if (error > 0) {
        // start cutting from the throttle actually applied, not from a cap far above it
        ceiling_int = fmin(ceiling_int, magnitude);
        ceiling_int -= TC_CUT_GAIN * error * dt;
    } else {
        ceiling_int += TC_RECOVER_PER_S * dt;
    }
    ceiling_int = clamp(ceiling_int, TC_MIN_CEILING, 1.0);
    ceiling = clamp(ceiling_int - TC_KP * fmax(error, 0), TC_MIN_CEILING, 1.0);

    state = (magnitude > ceiling) ? TC_STATE_LIMITING : TC_STATE_WATCHING;
    log_tick(now, &m1, &m2);

    applied_throttle = fmin(magnitude, ceiling);
    if (magnitude <= ceiling) {
        return throttle;
    }
    return throttle > 0 ? ceiling : -ceiling;
}

void traction_update(bot_state_t* bot_state, bool killed) {
    #ifdef TC_RATIO_LEARN
        // write a ratio that has moved to flash only while killed: erasing stalls the loop (~50 ms)
        if (killed) {
            uint64_t now = time_us_64();
            if (killed_since_us == 0) {
                killed_since_us = now;
            }
            if (ratio_flash_ok && fabs(ratio - saved_ratio) >= saved_ratio * TC_RATIO_SAVE_CHANGE &&
                now - killed_since_us >= (uint64_t)TC_RATIO_PERSIST_DELAY_MS * 1000) {
                persist_ratio();
            }
        } else {
            killed_since_us = 0;
        }
    #else
        (void)killed;
    #endif
#ifndef TC_TOGGLE_CHANNEL
    (void)bot_state; // no toggle button: traction control stays at TC_ENABLED_AT_BOOT
#else
    // same pattern as the CH10 curve button: only trust real channel data, and only accept a press
    // after the button has been seen released
    uint16_t ch = receiver_get_channel(TC_TOGGLE_CHANNEL);
    if (bot_state->is_failsafed) {
        button_armed = false;
        button_held = false;
    } else if (!button_armed) {
        button_armed = ch < RECEIVER_MIDDLEST_CHANNEL_VALUE + 200;
    } else if (!button_held && ch > RECEIVER_MIDDLEST_CHANNEL_VALUE + 400) {
        button_held = true;
        enabled = !enabled;
        // when switched on, start as "not controlling" (old ramp) until the next
        // traction_limit_throttle call has checked calibration and telemetry
        state = enabled ? TC_STATE_NO_TELEMETRY : TC_STATE_OFF;
        printf("TRACTION control %s\n", enabled ? "ON" : "OFF");
    } else if (button_held && ch < RECEIVER_MIDDLEST_CHANNEL_VALUE + 200) {
        button_held = false;
    }
#endif
}

#else // TRACTION_CONTROL not defined: everything passes through

double traction_limit_throttle(double throttle) { return throttle; }
void traction_reset(void) {}
bool traction_controls_throttle(void) { return false; }
void traction_init(void) {}
void traction_update(bot_state_t* bot_state, bool killed) { (void)bot_state; (void)killed; }
double traction_ratio(void) { return 0; }
bool traction_ratio_learnt(void) { return false; }
uint8_t traction_state(void) { return TC_STATE_OFF; }
double traction_ceiling(void) { return 1.0; }
bool traction_slip(double* out) { *out = 0; return false; }
double traction_target_slip(void) { return 0; }

#endif
