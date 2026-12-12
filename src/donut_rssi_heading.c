#include "donut_rssi_heading.h"
#include <string.h>

#ifdef RSSI_HEADING

#define H RSSI_HEADING_HARMONICS
#define SAMPLE_BUF 256     // the window (~200 samples at 1 kHz) plus what arrives while it's processed
#define CHUNK 48           // samples processed per main loop call (keeps each call well under 100 us)
#define SEARCH_STEPS 72    // phase error candidates per update (5 deg apart, then refined)
#define UPDATE_S (RSSI_HEADING_UPDATE_US / 1000000.0)
#define TWO_PI_F 6.28318530718f

_Static_assert(RSSI_HEADING_WINDOW_US / 1000 + 40 <= SAMPLE_BUF, "RSSI_HEADING_WINDOW_US too long for SAMPLE_BUF");

// ---------- raw RSSI samples ----------
static uint32_t s_t[SAMPLE_BUF]; // arrival time (low 32 bits of time_us_64) minus RSSI_HEADING_LATENCY_US
static uint8_t s_v[SAMPLE_BUF];
static uint16_t s_head = 0;
static uint16_t s_count = 0;

// ---------- rotation model: phase(t) = phase_ref + freq_hz * (t - t_ref) ----------
static bot_state_t* _user_bot_state;
static uint8_t state = RSSI_HEADING_IDLE;
static double phase_ref = 0;     // turns, kept in [0, 1)
static uint64_t t_ref_us = 0;
static double freq_hz = 0;
static double accel_scale = 1;   // true rpm / raw accel rpm, learned from the RSSI phase

// the tracker's own accelerometer rpm: raw readings with a short low pass, and its value at the last
// updates for the trend
#define ACCEL_READ_US 2000
static double fast_rpm = 0;      // 0 = not spinning / not live
static uint64_t fast_last_us = 0;
#define FAST_HIST 12             // 0.55 s: reaches back to the middle of the RSSI rpm's window
static double fast_hist[FAST_HIST]; // at the last updates, oldest first
static uint64_t fast_hist_us[FAST_HIST];
static uint64_t ratio_mid_us = 0; // the last RSSI rpm estimate compared with the accelerometer
static uint8_t fast_n = 0;

// pattern template (harmonic phasors in the model frame, fundamental pinned to phase 0)
static float tmpl_re[H], tmpl_im[H];
static bool tmpl_valid = false;
static int8_t tmpl_dir = -1;

// heading offset ("forward" relative to the pattern frame) per spin direction, turns
static double offset[2];
static bool offset_valid[2] = { false, false };

static uint16_t good_run = 0;    // consecutive accepted updates
static uint64_t last_locked_us = 0; // last update that ended LOCKED (0 = not since the last restart)
static uint16_t bad_run = 0;     // consecutive rejected updates
static uint8_t jump_run = 0;     // consecutive good matches > RSSI_HEADING_MAX_ERR_DEG off that agree on the error
static double jump_err = 0;      // phase error of the last of them, turns
static uint8_t rpm_diff_run = 0; // consecutive estimates with the RSSI rpm > RSSI_HEADING_MAX_RPM_DIFF away
static uint64_t last_update_us = 0;
static uint64_t last_rssi_ok_us = 0;

// ---------- the window being processed (spread over several calls) ----------
typedef enum { HD_WAIT, HD_ACCUM, HD_FINISH } hd_step_t;
static hd_step_t step = HD_WAIT;
static uint32_t win_end;         // window end time (32-bit us)
static double win_phase_end;     // model phase at the window end
static double win_freq;
static uint16_t win_idx;         // next ring index to process
static uint16_t win_left;        // samples left to process
static uint16_t win_n;
static float acc_v;
static float acc_ve_re[H], acc_ve_im[H]; // sum of v * e^{-j 2 pi h phase}
static float acc_e_re[H], acc_e_im[H];   // sum of e^{-j 2 pi h phase} (to remove the window mean)

static double frac(double x) {
    return x - floor(x);
}

static int current_dir(void) {
    return donut_should_spin_clockwise() ? 1 : 0;
}

void rssi_heading_init(bot_state_t* user_bot_state) {
    _user_bot_state = user_bot_state;
    s_head = 0;
    s_count = 0;
    state = RSSI_HEADING_IDLE;
    step = HD_WAIT;
}

void rssi_heading_add_sample(uint64_t timestamp_us, uint8_t rssi) {
    s_t[s_head] = (uint32_t)(timestamp_us - RSSI_HEADING_LATENCY_US);
    s_v[s_head] = rssi;
    s_head = (s_head + 1) % SAMPLE_BUF;
    if (s_count < SAMPLE_BUF) {
        s_count++;
    }
}

// ACQUIRING within RSSI_HEADING_HOLD_US of the last LOCKED update: the model still has the angle,
// it's just going through a stretch of rejected updates (bouncing, tilting)
static bool holding(uint64_t now) {
    return state == RSSI_HEADING_ACQUIRING && last_locked_us != 0 &&
           now - last_locked_us < (uint64_t)RSSI_HEADING_HOLD_US;
}

uint8_t rssi_heading_state(void) {
    return holding(time_us_64()) ? RSSI_HEADING_HOLDING : state;
}

double rssi_heading_rpm(void) {
    return state == RSSI_HEADING_IDLE ? 0 : freq_hz * 60.0;
}

static void go_idle(void) {
    state = RSSI_HEADING_IDLE;
    good_run = 0;
    bad_run = 0;
    jump_run = 0;
    rpm_diff_run = 0;
    last_locked_us = 0; // the angle is gone: no holding
}

static void read_fast_rpm(uint64_t now) {
    if (_user_bot_state->rpm == 0) { // zeroed while the bot isn't live
        fast_rpm = 0;
        fast_n = 0;
        return;
    }
    uint64_t dt = now - fast_last_us;
    if (dt < ACCEL_READ_US) {
        return;
    }
    fast_last_us = now;
    double raw = accel_read_raw_rpm_2accel();
    if (!(raw >= 0) || !isfinite(raw)) {
        return;
    }
    fast_rpm = fast_rpm == 0 ? raw : fast_rpm + (double)dt / (RSSI_HEADING_ACCEL_TAU_US + (double)dt) * (raw - fast_rpm);
}

// call once per update: the speed trend (least squares, rpm/s) over the last RSSI_HEADING_SLOPE_UPDATES
static double fast_rpm_slope(uint64_t now) {
    if (fast_rpm == 0) {
        return 0;
    }
    if (fast_n == FAST_HIST) {
        memmove(fast_hist, fast_hist + 1, (FAST_HIST - 1) * sizeof(fast_hist[0]));
        memmove(fast_hist_us, fast_hist_us + 1, (FAST_HIST - 1) * sizeof(fast_hist_us[0]));
        fast_n--;
    }
    fast_hist_us[fast_n] = now - RSSI_HEADING_ACCEL_TAU_US; // the low pass runs that far behind
    fast_hist[fast_n++] = fast_rpm;
    if (fast_n < RSSI_HEADING_SLOPE_UPDATES) {
        return 0;
    }
    double num = 0, den = 0;
    for (int i = 0; i < RSSI_HEADING_SLOPE_UPDATES; i++) {
        double dx = i - (RSSI_HEADING_SLOPE_UPDATES - 1) / 2.0; // sums to 0, so the mean drops out
        num += dx * fast_hist[fast_n - RSSI_HEADING_SLOPE_UPDATES + i];
        den += dx * dx;
    }
    return fmin(fmax(num / den / UPDATE_S, -RSSI_HEADING_MAX_SLOPE), RSSI_HEADING_MAX_SLOPE);
}

// RSSI rpm / accel rpm at the moment the RSSI rpm describes (its window's middle, ~0.26 s ago). Moving
// the RSSI rpm to now with the speed trend instead left it several % off in a spin-up. True once per
// RSSI estimate.
static bool rssi_accel_ratio(double* ratio) {
    double rpm;
    uint64_t mid;
    if (!rssi_rpm_measured(&rpm, &mid) || mid == ratio_mid_us) {
        return false;
    }
    for (int i = 1; i < fast_n; i++) {
        if (fast_hist_us[i - 1] <= mid && mid <= fast_hist_us[i]) {
            double f = (double)(mid - fast_hist_us[i - 1]) / (double)(fast_hist_us[i] - fast_hist_us[i - 1]);
            double accel = fast_hist[i - 1] + f * (fast_hist[i] - fast_hist[i - 1]);
            if (accel < RSSI_RPM_MIN_SEED_RPM) {
                return false;
            }
            ratio_mid_us = mid;
            *ratio = rpm / accel;
            return true;
        }
    }
    return false;
}

static void log_update(float quality, double err_turns) {
    #ifdef USE_FLASH_LOGGER
        double rpm10 = fmin(fmax(rssi_heading_rpm() * 10.0, 0), 65535);
        logger_log_record('H', rssi_heading_state(), (uint16_t)rpm10);
        double err10 = fmin(fmax(err_turns * 3600.0, -32767), 32767); // 0.1 deg
        logger_log_record('J', (uint8_t)fminf(fmaxf(quality * 100.0f + 0.5f, 0), 255), (uint16_t)(int16_t)err10 + 32768u);
    #else
        (void)quality;
        (void)err_turns;
    #endif
}

// starts a new update: checks there is something to track, advances the model to now and
// captures the window. Returns false when there is nothing to process this time.
static bool start_window(uint64_t now) {
    double rssi_rpm, slope;
    bool rssi_ok = rssi_rpm_current(&rssi_rpm, &slope) && rssi_rpm >= RSSI_RPM_MIN_SEED_RPM;
    // the raw accel rpm, not the corrected one: the left stick trim and CH10 curve saves change the
    // correction mid-run, which shifted the tracker speed by the same few % with nothing to notice
    // (board2_dualcore_spin.csv: trimmed during the run, scale 4% off, heading slipped round ~1/s)
    double accel_slope = fast_rpm_slope(now);
    double ratio = 0;
    bool new_ratio = rssi_accel_ratio(&ratio);
    double accel_rpm = fast_rpm + accel_slope * RSSI_HEADING_ACCEL_TAU_US / 1000000.0; // undo the low pass's delay
    bool accel_ok = _user_bot_state->rpm >= RSSI_RPM_MIN_SEED_RPM && accel_rpm >= RSSI_RPM_MIN_SEED_RPM;

    if (rssi_ok) {
        last_rssi_ok_us = now;
    } else if (now - last_rssi_ok_us > 500000 &&
               (!accel_ok || !(state == RSSI_HEADING_LOCKED || holding(now)))) {
        // no RSSI rpm for a while: stopped, or the link is gone. While locked, the RSSI rpm is only a
        // cross-check: its confidence dips below threshold for ~0.3 s now and then while the phase
        // match is still fine (heading_drive2.csv, 107 s and 121 s: going idle there threw away a
        // good lock and re-learned the angle, a small heading jump each time). A dead link still
        // ends the lock: windows without enough samples count as rejected updates below.
        go_idle();
    }

    int dir = current_dir();
    if (dir != tmpl_dir) {
        // the pattern is traversed the other way round: relearn it
        tmpl_dir = dir;
        tmpl_valid = false;
        go_idle();
    }

    if (state == RSSI_HEADING_IDLE) {
        // start from the RSSI rpm, unless the speed is changing too fast to follow
        if (!new_ratio || !accel_ok || fabs(accel_slope) >= RSSI_HEADING_MAX_SLOPE) {
            return false;
        }
        accel_scale = ratio;
        freq_hz = accel_scale * accel_rpm / 60.0;
        phase_ref = 0;
        t_ref_us = now;
        state = RSSI_HEADING_ACQUIRING;
        good_run = 0;
        bad_run = 0;
    }

    // take the new speed from the accelerometer and advance the model to now at the mean of both speeds:
    // it follows speed changes within a rotation or two (translation costs ~100-200 rpm in a second,
    // which a phase loop alone fell behind on and lost the lock: heading_shadow.csv), and the RSSI
    // phase corrects its scale (accel_scale) and pins the angle
    double freq_before = freq_hz;
    if (accel_ok) {
        freq_hz = accel_scale * accel_rpm / 60.0;
    }
    phase_ref = frac(phase_ref + (freq_before + freq_hz) / 2 * (double)(now - t_ref_us) / 1000000.0);
    t_ref_us = now;
    if (new_ratio) {
        if (fabs(ratio / accel_scale - 1) <= RSSI_HEADING_MAX_RPM_DIFF) {
            accel_scale += RSSI_HEADING_SCALE_GAIN * (ratio - accel_scale);
            rpm_diff_run = 0;
        } else if (++rpm_diff_run >= RSSI_HEADING_RESEED_UPDATES) {
            // the scale is well off (accel noise, or locked onto noise): take the RSSI's, keep the angle
            // and earn the lock back. Only after several estimates in a row: a single one can be a
            // harmonic alias (heading_drive1.csv: one 1504 among ~2005s, exactly 3/4), and one update
            // at the wrong speed turns the heading 150 deg.
            rpm_diff_run = 0;
            accel_scale = ratio;
            state = RSSI_HEADING_ACQUIRING;
            good_run = 0;
        }
    }

    // the samples in (now - window, now], oldest first
    uint32_t now32 = (uint32_t)now;
    uint16_t n = 0;
    while (n < s_count) {
        uint16_t i = (s_head + SAMPLE_BUF - 1 - n) % SAMPLE_BUF;
        int32_t age = (int32_t)(now32 - s_t[i]);
        if (age >= RSSI_HEADING_WINDOW_US) {
            break;
        }
        n++;
    }
    if (n < (RSSI_HEADING_WINDOW_US / 1000) * 6 / 10) {
        // link gap: not enough samples for a measurement. Counts as a rejected update, so a lock
        // can't outlive the link (it drops after RSSI_HEADING_LOSE_UPDATES, then the hold runs out)
        bad_run++;
        good_run = 0;
        if (state == RSSI_HEADING_LOCKED && bad_run >= RSSI_HEADING_LOSE_UPDATES) {
            state = RSSI_HEADING_ACQUIRING;
        }
        if (bad_run >= 4 * RSSI_HEADING_LOSE_UPDATES) {
            go_idle();
        }
        return false;
    }

    win_end = now32;
    win_phase_end = phase_ref;
    win_freq = freq_hz;
    win_idx = (s_head + SAMPLE_BUF - n) % SAMPLE_BUF;
    win_left = n;
    win_n = n;
    acc_v = 0;
    for (int h = 0; h < H; h++) {
        acc_ve_re[h] = acc_ve_im[h] = acc_e_re[h] = acc_e_im[h] = 0;
    }
    return true;
}

static void accumulate_chunk(void) {
    for (int k = 0; k < CHUNK && win_left > 0; k++, win_left--) {
        uint16_t i = win_idx;
        win_idx = (win_idx + 1) % SAMPLE_BUF;
        double dt = (double)(int32_t)(s_t[i] - win_end) / 1000000.0; // <= 0
        float ph = (float)frac(win_phase_end + win_freq * dt);
        float c1 = cosf(TWO_PI_F * ph);
        float s1 = -sinf(TWO_PI_F * ph); // e^{-j 2 pi phase}
        float v = (float)s_v[i];
        float cr = c1, ci = s1;
        for (int h = 0; h < H; h++) {
            acc_ve_re[h] += v * cr;
            acc_ve_im[h] += v * ci;
            acc_e_re[h] += cr;
            acc_e_im[h] += ci;
            float nr = cr * c1 - ci * s1; // next harmonic: multiply by e^{-j 2 pi phase} again
            ci = cr * s1 + ci * c1;
            cr = nr;
        }
        acc_v += v;
    }
}

static void finish_window(void) {
    // harmonic phasors with the window mean removed
    float mean = acc_v / win_n;
    float z_re[H], z_im[H];
    float z_norm2 = 0;
    for (int h = 0; h < H; h++) {
        z_re[h] = (acc_ve_re[h] - mean * acc_e_re[h]) / win_n;
        z_im[h] = (acc_ve_im[h] - mean * acc_e_im[h]) / win_n;
        z_norm2 += z_re[h] * z_re[h] + z_im[h] * z_im[h];
    }

    if (!tmpl_valid) {
        // first window in this direction: it becomes the template, rotated so the fundamental has phase 0
        float a1 = atan2f(z_im[0], z_re[0]);
        for (int h = 0; h < H; h++) {
            float r = -(h + 1) * a1;
            tmpl_re[h] = z_re[h] * cosf(r) - z_im[h] * sinf(r);
            tmpl_im[h] = z_re[h] * sinf(r) + z_im[h] * cosf(r);
        }
        tmpl_valid = true;
        log_update(0, 0);
        return;
    }

    // match: the shift d maximising S(d) = Re sum_h conj(C_h) z_h e^{j 2 pi h d}
    float w_re[H], w_im[H];
    float c_norm2 = 0;
    for (int h = 0; h < H; h++) {
        w_re[h] = tmpl_re[h] * z_re[h] + tmpl_im[h] * z_im[h];  // conj(C) * z
        w_im[h] = tmpl_re[h] * z_im[h] - tmpl_im[h] * z_re[h];
        c_norm2 += tmpl_re[h] * tmpl_re[h] + tmpl_im[h] * tmpl_im[h];
    }
    float S[SEARCH_STEPS];
    int best = 0;
    for (int k = 0; k < SEARCH_STEPS; k++) {
        float d = (float)k / SEARCH_STEPS - 0.5f;
        float sum = 0;
        for (int h = 0; h < H; h++) {
            float a = TWO_PI_F * (h + 1) * d;
            sum += w_re[h] * cosf(a) - w_im[h] * sinf(a);
        }
        S[k] = sum;
        if (sum > S[best]) {
            best = k;
        }
    }
    float a = S[(best + SEARCH_STEPS - 1) % SEARCH_STEPS];
    float b = S[best];
    float c = S[(best + 1) % SEARCH_STEPS];
    float den = a - 2.0f * b + c;
    float refine = den < 0 ? fmaxf(-0.5f, fminf(0.5f, 0.5f * (a - c) / den)) : 0;
    double shift = ((double)best + refine) / SEARCH_STEPS - 0.5; // rotation aligning z with the template
    double err = -shift;                                         // turns the model is behind the pattern
    float quality = b / (sqrtf(c_norm2 * z_norm2) + 1e-12f);

    bool rejected = quality < RSSI_HEADING_Q_MIN || fabs(err) > RSSI_HEADING_MAX_ERR_DEG / 360.0;
    if (!rejected) {
        phase_ref = frac(phase_ref + RSSI_HEADING_KP * err);
        // a steady phase error means the speed is off by err / UPDATE_S turns/s: fold that into
        // the accel scale (slowly, so accel noise isn't learned)
        if (freq_hz > 0) {
            accel_scale *= 1.0 + RSSI_HEADING_KS * err / UPDATE_S / freq_hz;
        }

        // learn the pattern: fold in the measurement aligned to the model, then re-pin the fundamental
        float alpha = (float)(RSSI_HEADING_UPDATE_US / (double)RSSI_HEADING_TEMPLATE_TAU_US);
        for (int h = 0; h < H; h++) {
            float r = TWO_PI_F * (h + 1) * (float)shift;
            float ar = z_re[h] * cosf(r) - z_im[h] * sinf(r);
            float ai = z_re[h] * sinf(r) + z_im[h] * cosf(r);
            tmpl_re[h] = (1 - alpha) * tmpl_re[h] + alpha * ar;
            tmpl_im[h] = (1 - alpha) * tmpl_im[h] + alpha * ai;
        }
        float a1 = atan2f(tmpl_im[0], tmpl_re[0]);
        for (int h = 0; h < H; h++) {
            float r = -(h + 1) * a1;
            float nr = tmpl_re[h] * cosf(r) - tmpl_im[h] * sinf(r);
            tmpl_im[h] = tmpl_re[h] * sinf(r) + tmpl_im[h] * cosf(r);
            tmpl_re[h] = nr;
        }
        good_run++;
        bad_run = 0;
        jump_run = 0;
    } else {
        bad_run++;
        good_run = 0;
        // A good match far from the model, several times at the same error: the model slipped round (a
        // hit, a speed error) and the pattern has the real angle, so move the model onto it. The
        // template and heading offset still hold. With no trusted angle (starting up) the model's
        // phase is arbitrary: take the first good match, the lock still has to be earned.
        if (quality < RSSI_HEADING_JUMP_Q) {
            jump_run = 0;
        } else {
            double change = frac(err - jump_err + 0.5) - 0.5;
            bool agrees = jump_run > 0 && fabs(change) < RSSI_HEADING_JUMP_SPREAD_DEG / 360.0;
            jump_run = agrees ? jump_run + 1 : 1;
            jump_err = err;
            bool angle_trusted = state == RSSI_HEADING_LOCKED || holding(time_us_64());
            if (jump_run >= (angle_trusted ? RSSI_HEADING_JUMP_UPDATES : 1)) {
                phase_ref = frac(phase_ref + err);
                jump_run = 0;
                bad_run = 0;
            }
        }
    }

    if (state == RSSI_HEADING_ACQUIRING && good_run >= RSSI_HEADING_LOCK_UPDATES) {
        state = RSSI_HEADING_LOCKED;
    } else if (state == RSSI_HEADING_LOCKED && bad_run >= RSSI_HEADING_LOSE_UPDATES) {
        state = RSSI_HEADING_ACQUIRING;
    }
    if (bad_run >= 4 * RSSI_HEADING_LOSE_UPDATES) {
        go_idle();
    }
    if (state == RSSI_HEADING_LOCKED) {
        last_locked_us = time_us_64();
    }
    log_update(quality, err);
}

void rssi_heading_update(void) {
    read_fast_rpm(time_us_64());
    switch (step) {
        case HD_WAIT: {
            uint64_t now = time_us_64();
            if (now - last_update_us < RSSI_HEADING_UPDATE_US) {
                return;
            }
            last_update_us = now;
            if (start_window(now)) {
                step = HD_ACCUM;
            }
            return;
        }
        case HD_ACCUM:
            accumulate_chunk();
            if (win_left == 0) {
                step = HD_FINISH;
            }
            return;
        case HD_FINISH:
            finish_window();
            step = HD_WAIT;
            return;
    }
}

bool rssi_heading_timing(uint64_t now_us, double right_x_percent, double rpm_timing_fraction,
                         double* us_per_rotation, double* elapsed_us) {
    static uint64_t last_call_us = 0;
    double dt = last_call_us == 0 ? 0 : fmin((double)(now_us - last_call_us) / 1000000.0, 0.1);
    last_call_us = now_us;

    #ifndef RSSI_HEADING_DRIVE
        (void)dt; (void)right_x_percent; (void)rpm_timing_fraction; (void)us_per_rotation; (void)elapsed_us;
        return false; // shadow mode: track and log only
    #else
        // locked, or holding through a short stretch of rejected updates
        if (!(state == RSSI_HEADING_LOCKED || holding(now_us)) || !(freq_hz > 0)) {
            return false;
        }
        int dir = current_dir();
        double phase = phase_ref + freq_hz * (double)(now_us - t_ref_us) / 1000000.0;
        if (!offset_valid[dir]) {
            // first lock in this direction: start where the rpm-based timing has the heading
            offset[dir] = frac(rpm_timing_fraction - phase);
            offset_valid[dir] = true;
        }
        // right stick X: same heading rate as the rpm-based trim (rpm * x * sensitivity)
        offset[dir] = frac(offset[dir] + freq_hz * right_x_percent * HEADING_CONTROL_SENSITIVITY * dt);
        *us_per_rotation = 1000000.0 / freq_hz;
        *elapsed_us = frac(phase + offset[dir]) * *us_per_rotation;
        return true;
    #endif
}

#else // RSSI_HEADING not defined

void rssi_heading_init(bot_state_t* user_bot_state) { (void)user_bot_state; }
void rssi_heading_add_sample(uint64_t timestamp_us, uint8_t rssi) { (void)timestamp_us; (void)rssi; }
void rssi_heading_update(void) {}
bool rssi_heading_timing(uint64_t now_us, double right_x_percent, double rpm_timing_fraction,
                         double* us_per_rotation, double* elapsed_us) {
    (void)now_us; (void)right_x_percent; (void)rpm_timing_fraction; (void)us_per_rotation; (void)elapsed_us;
    return false;
}
uint8_t rssi_heading_state(void) { return RSSI_HEADING_IDLE; }
double rssi_heading_rpm(void) { return 0; }

#endif
