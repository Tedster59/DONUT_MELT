#include "donut_rssi_heading.h"
#include <string.h>

#ifdef RSSI_HEADING

#define H RSSI_HEADING_HARMONICS
#define SAMPLE_BUF 256     // the window (~200 samples at 1 kHz) plus what arrives while it's processed
#define CHUNK 48           // samples processed per main loop call (keeps each call well under 100 us)
#define BINS 72            // shift candidates (5 deg apart, then refined)
#define BLUR 8             // the belief can spread this many bins per update (40 deg)
#define UPDATE_S (RSSI_HEADING_UPDATE_US / 1000000.0)
#define TWO_PI_F 6.28318530718f

_Static_assert(RSSI_HEADING_WINDOW_US / 1000 + 40 <= SAMPLE_BUF, "RSSI_HEADING_WINDOW_US too long for SAMPLE_BUF");

// ---------- raw RSSI samples ----------
static uint32_t s_t[SAMPLE_BUF]; // arrival time (low 32 bits of time_us_64) minus RSSI_HEADING_LATENCY_US
static uint8_t s_v[SAMPLE_BUF];
static uint16_t s_head = 0;
static uint16_t s_count = 0;

// ---------- rotation model: bot angle in the pattern frame = model phase - shift ----------
static bot_state_t* _user_bot_state;
static uint8_t state = RSSI_HEADING_IDLE;
static double freq_hz = 0;       // the speed now, for going on from the last accelerometer reading
static double accel_scale = 1;   // true rpm / raw accel rpm, learned from the RSSI
static bool scale_proven = false; // has locked with it since boot

// the model phase: raw accel rpm x accel_scale, summed up at every reading, with its recent history so
// each RSSI sample gets the phase at its own moment. Assuming one speed for the whole window smeared
// the pattern in a hard spin-up until half a turn off matched as well (board2_1lb_match.csv, 63 s).
#define ACCEL_READ_US 2000
#define PHASE_HIST 160           // 0.32 s: the window plus the time it takes to process
static double ph_hist[PHASE_HIST]; // turns, not wrapped
static uint32_t ph_hist_us[PHASE_HIST];
static uint32_t ph_n = 0;        // readings so far; reading i is at i % PHASE_HIST
static double raw_rpm = 0;

// the same readings with a short low pass, and its value at the last updates for the trend
static double fast_rpm = 0;      // 0 = not spinning / not live
static double fast_slope = 0;    // rpm/s
static uint64_t fast_last_us = 0;
#define FAST_HIST 12             // 0.55 s: reaches back to the middle of the RSSI rpm's window
static double fast_hist[FAST_HIST]; // at the last updates, oldest first
static uint64_t fast_hist_us[FAST_HIST];
static uint64_t ratio_mid_us = 0; // the last RSSI rpm estimate compared with the accelerometer
static uint8_t fast_n = 0;

// the learned pattern per spin direction (harmonic phasors; it starts with the fundamental at phase 0)
typedef struct {
    float re[H], im[H];
    uint16_t n;      // windows learned, 0 = none yet
    bool proven;     // has locked on it
} template_t;
static template_t tmpl[2];
static int8_t tmpl_dir = -1;

// How likely each shift is, given every window so far (log, 0 = the likeliest, at least
// -RSSI_HEADING_BELIEF_CAP). A window that matches elsewhere, or several, can't move the heading until
// they outweigh what came before.
static float belief[BINS];
static double shift = 0;         // the shift steered by, turns
static float match = 0;          // how well the windows fit at that shift, averaged: 1 = perfectly, ~0 on noise

// heading offset ("forward" relative to the pattern frame) per spin direction, turns
static double offset[2];
static bool offset_valid[2] = { false, false };

static uint16_t good_run = 0;    // updates in a row with a good match and no rival shift
static uint64_t last_locked_us = 0; // last update that ended LOCKED (0 = not since the last restart)
static uint16_t away_run = 0;    // updates in a row with another angle clearly likelier than the one steered by
static uint64_t last_hit_us = 0; // the last sudden speed change
static uint16_t bad_run = 0;     // updates in a row with a bad match
static uint8_t rpm_diff_run = 0; // consecutive estimates with the RSSI rpm > RSSI_HEADING_MAX_RPM_DIFF away
static uint64_t last_update_us = 0;
static uint64_t last_rssi_ok_us = 0;

// ---------- the window being processed (spread over several calls) ----------
typedef enum { HD_WAIT, HD_ACCUM, HD_FINISH } hd_step_t;
static hd_step_t step = HD_WAIT;
static uint32_t win_ph;          // the last phase reading before the sample being processed
static double win_freq;          // speed, for samples newer than the last reading
static uint16_t win_idx;         // next ring index to process
static uint16_t win_left;        // samples left to process
static uint16_t win_n;
static float acc_v;
static float acc_ve_re[H], acc_ve_im[H]; // sum of v * e^{-j 2 pi h phase}
static float acc_e_re[H], acc_e_im[H];   // sum of e^{-j 2 pi h phase} (to remove the window mean)

static double frac(double x) {
    return x - floor(x);
}

// to -0.5..0.5 turns
static double wrap(double x) {
    return frac(x + 0.5) - 0.5;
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
    away_run = 0;
    good_run = 0;
    bad_run = 0;
    rpm_diff_run = 0;
    last_locked_us = 0; // the angle is gone: no holding
    match = 0;
    memset(belief, 0, sizeof(belief)); // it can be anywhere
    if (tmpl_dir >= 0 && !tmpl[tmpl_dir].proven) {
        tmpl[tmpl_dir].n = 0; // never locked on it, so it may have been learned from noise
    }
}

static double model_phase(uint64_t now) {
    return ph_n == 0 ? 0 : ph_hist[(ph_n - 1) % PHASE_HIST] + freq_hz * (double)(now - fast_last_us) / 1000000.0;
}

// A hit, or a wheel catching on the floor, changes the speed much faster than the motors can.
static void look_for_hit(uint64_t now) {
    static double before = 0, middle = 0; // fast_rpm one to two and zero to one RSSI_HEADING_HIT_SPAN_US ago
    static uint64_t middle_us = 0;
    if (now - middle_us > 4 * RSSI_HEADING_HIT_SPAN_US) { // wasn't spinning
        before = middle = fast_rpm;
        middle_us = now;
    } else if (now - middle_us >= RSSI_HEADING_HIT_SPAN_US) {
        before = middle;
        middle = fast_rpm;
        middle_us = now;
    }
    if (fabs(fast_rpm - before) > RSSI_HEADING_HIT_RPM + RSSI_HEADING_HIT_FRACTION * before) {
        last_hit_us = now;
    }
}

static void read_fast_rpm(uint64_t now) {
    if (_user_bot_state->rpm == 0) { // zeroed while the bot isn't live
        fast_rpm = 0;
        fast_slope = 0;
        fast_n = 0;
        freq_hz = 0;
        return;
    }
    uint64_t dt = now - fast_last_us;
    if (dt < ACCEL_READ_US) {
        return;
    }
    double raw = accel_read_raw_rpm_2accel();
    if (!(raw >= 0) || !isfinite(raw)) {
        return;
    }
    if (fast_rpm == 0) { // first reading: nothing to sum up yet
        raw_rpm = raw;
        fast_rpm = raw;
        dt = 0;
    }
    double phase = ph_n == 0 ? 0 : ph_hist[(ph_n - 1) % PHASE_HIST];
    phase += (raw_rpm + raw) / 2 * accel_scale / 60.0 * (double)dt / 1000000.0;
    ph_hist[ph_n % PHASE_HIST] = phase;
    ph_hist_us[ph_n % PHASE_HIST] = (uint32_t)now;
    ph_n++;
    raw_rpm = raw;
    fast_last_us = now;
    fast_rpm += (double)dt / (RSSI_HEADING_ACCEL_TAU_US + (double)dt) * (raw - fast_rpm);
    look_for_hit(now);
    // undo the low pass's delay
    freq_hz = fmax(accel_scale * (fast_rpm + fast_slope * RSSI_HEADING_ACCEL_TAU_US / 1000000.0) / 60.0, 0);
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
// RSSI estimate, false for one that can't be right.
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
            return fabs(*ratio - 1) <= RSSI_HEADING_MAX_SCALE_OFF;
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

static void end_update(bool good, bool bad);

// starts a new update: checks there is something to track and captures the window. Returns false when
// there is nothing to process this time.
static bool start_window(uint64_t now) {
    double rssi_rpm, slope;
    bool rssi_ok = rssi_rpm_current(&rssi_rpm, &slope) && rssi_rpm >= RSSI_RPM_MIN_SEED_RPM;
    // the raw accel rpm, not the corrected one: the left stick trim and CH10 curve saves change the
    // correction mid-run, which shifted the tracker speed by the same few % with nothing to notice
    // (board2_dualcore_spin.csv: trimmed during the run, scale 4% off, heading slipped round ~1/s)
    fast_slope = fast_rpm_slope(now);
    double ratio = 0;
    bool new_ratio = rssi_accel_ratio(&ratio);
    bool accel_ok = _user_bot_state->rpm >= RSSI_RPM_MIN_SEED_RPM && fast_rpm >= RSSI_RPM_MIN_SEED_RPM;

    if (rssi_ok) {
        last_rssi_ok_us = now;
    } else if (now - last_rssi_ok_us > 500000 &&
               (!accel_ok || !(state == RSSI_HEADING_LOCKED || holding(now)))) {
        // no RSSI rpm for a while: stopped, or the link is gone. While locked, the RSSI rpm is only a
        // cross-check: its confidence dips below threshold for ~0.3 s now and then while the phase
        // match is still fine (heading_drive2.csv, 107 s and 121 s: going idle there threw away a
        // good lock and re-learned the angle, a small heading jump each time). A dead link still
        // ends the lock: windows without enough samples count as bad updates below.
        go_idle();
    }

    int dir = current_dir();
    if (dir != tmpl_dir) {
        // the pattern is traversed the other way round: it has its own template
        go_idle();
        tmpl_dir = dir;
    }

    if (state == RSSI_HEADING_IDLE) {
        // start once the RSSI rpm confirms the bot is spinning; a scale it has locked with before still holds
        if (!accel_ok || !(new_ratio || (scale_proven && rssi_ok))) {
            return false;
        }
        if (!scale_proven) {
            accel_scale = ratio;
        }
        state = RSSI_HEADING_ACQUIRING;
    }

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
        // link gap: not enough samples for a measurement. Counts as a bad update, so a lock can't
        // outlive the link (it drops after RSSI_HEADING_LOSE_UPDATES, then the hold runs out)
        end_update(false, true);
        return false;
    }

    win_ph = ph_n > PHASE_HIST - 20 ? ph_n - (PHASE_HIST - 20) : 0; // (leaves room for readings while processing)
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

// model phase when a sample arrived (samples come oldest first)
static double phase_at(uint32_t t) {
    while (win_ph + 1 < ph_n && (int32_t)(t - ph_hist_us[(win_ph + 1) % PHASE_HIST]) >= 0) {
        win_ph++;
    }
    uint32_t t0 = ph_hist_us[win_ph % PHASE_HIST];
    double p0 = ph_hist[win_ph % PHASE_HIST];
    double hz = win_freq;
    if (win_ph + 1 < ph_n) {
        int32_t dt = (int32_t)(ph_hist_us[(win_ph + 1) % PHASE_HIST] - t0);
        if (dt > 0) {
            hz = (ph_hist[(win_ph + 1) % PHASE_HIST] - p0) / dt * 1000000.0;
        }
    }
    return p0 + hz * (double)(int32_t)(t - t0) / 1000000.0;
}

static void accumulate_chunk(void) {
    for (int k = 0; k < CHUNK && win_left > 0; k++, win_left--) {
        uint16_t i = win_idx;
        win_idx = (win_idx + 1) % SAMPLE_BUF;
        float ph = (float)frac(phase_at(s_t[i]));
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

// how well the window fits the template at each shift, -1..1
static void score_shifts(const template_t* t, const float* z_re, const float* z_im, float* score) {
    float w_re[H], w_im[H];
    float c2 = 0, z2 = 0;
    for (int h = 0; h < H; h++) {
        w_re[h] = t->re[h] * z_re[h] + t->im[h] * z_im[h];  // conj(C) * z
        w_im[h] = t->re[h] * z_im[h] - t->im[h] * z_re[h];
        c2 += t->re[h] * t->re[h] + t->im[h] * t->im[h];
        z2 += z_re[h] * z_re[h] + z_im[h] * z_im[h];
    }
    float norm = 1.0f / (sqrtf(c2 * z2) + 1e-12f);
    for (int k = 0; k < BINS; k++) {
        // e^{j a}, e^{j 2a}, ... by repeated multiplication
        float a = TWO_PI_F * k / BINS;
        float c1 = cosf(a), s1 = sinf(a), c = c1, s = s1, sum = 0;
        for (int h = 0; h < H; h++) {
            sum += w_re[h] * c - w_im[h] * s;
            float nc = c * c1 - s * s1;
            s = c * s1 + s * c1;
            c = nc;
        }
        score[k] = sum * norm;
    }
}

// the shift may have moved a little since the last update (speed error)
static void spread_belief(void) {
    float old[BINS];
    memcpy(old, belief, sizeof(old));
    for (int d = -BLUR; d <= BLUR; d++) {
        float sigmas = d * 360.0f / BINS / RSSI_HEADING_DRIFT_DEG;
        float cost = 0.5f * sigmas * sigmas;
        for (int k = 0; k < BINS; k++) {
            float v = old[(k + d + BINS) % BINS] - cost;
            if (v > belief[k]) {
                belief[k] = v;
            }
        }
    }
}

// peak of a curve over the bins, refined between them, in turns
static double peak(const float* v, int best) {
    float a = v[(best + BINS - 1) % BINS], b = v[best], c = v[(best + 1) % BINS];
    float den = a - 2.0f * b + c;
    float refine = den < 0 ? fmaxf(-0.5f, fminf(0.5f, 0.5f * (a - c) / den)) : 0;
    return ((double)best + refine) / BINS;
}

static int argmax(const float* v) {
    int best = 0;
    for (int k = 1; k < BINS; k++) {
        if (v[k] > v[best]) {
            best = k;
        }
    }
    return best;
}

// the likeliest shift within RSSI_HEADING_MAX_ERR_DEG of the one steered by
static int nearby(void) {
    int centre = (int)(shift * BINS + 0.5), reach = RSSI_HEADING_MAX_ERR_DEG * BINS / 360;
    int best = centre % BINS;
    for (int d = -reach; d <= reach; d++) {
        int k = (centre + d + BINS) % BINS;
        if (belief[k] > belief[best]) {
            best = k;
        }
    }
    return best;
}

// the likeliest shift more than 45 deg away from this one
static float rival(int bin) {
    float r = -1e9f;
    for (int d = BINS / 8; d <= BINS - BINS / 8; d++) {
        r = fmaxf(r, belief[(bin + d) % BINS]);
    }
    return r;
}

static void end_update(bool good, bool bad) {
    good_run = good ? good_run + 1 : 0;
    bad_run = bad ? bad_run + 1 : 0;
    if (state == RSSI_HEADING_ACQUIRING && good_run >= RSSI_HEADING_LOCK_UPDATES) {
        state = RSSI_HEADING_LOCKED;
        tmpl[tmpl_dir].proven = true;
        scale_proven = true;
    } else if (state == RSSI_HEADING_LOCKED && bad_run >= RSSI_HEADING_LOSE_UPDATES) {
        state = RSSI_HEADING_ACQUIRING;
    }
    if (bad_run >= 4 * RSSI_HEADING_LOSE_UPDATES) {
        go_idle();
    }
    if (state == RSSI_HEADING_LOCKED) {
        last_locked_us = time_us_64();
    }
}

static void finish_window(void) {
    // harmonic phasors with the window mean removed
    float mean = acc_v / win_n;
    float z_re[H], z_im[H];
    for (int h = 0; h < H; h++) {
        z_re[h] = (acc_ve_re[h] - mean * acc_e_re[h]) / win_n;
        z_im[h] = (acc_ve_im[h] - mean * acc_e_im[h]) / win_n;
    }

    template_t* t = &tmpl[tmpl_dir];
    if (t->n == 0) {
        // first window in this direction: it becomes the template, turned so the fundamental has phase 0
        shift = frac(-atan2f(z_im[0], z_re[0]) / TWO_PI_F);
        memcpy(t->re, z_re, sizeof(z_re));
        memcpy(t->im, z_im, sizeof(z_im));
        for (int h = 0; h < H; h++) {
            float r = TWO_PI_F * (float)frac((h + 1) * shift);
            t->re[h] = z_re[h] * cosf(r) - z_im[h] * sinf(r);
            t->im[h] = z_re[h] * sinf(r) + z_im[h] * cosf(r);
        }
        t->n = 1;
        score_shifts(t, z_re, z_im, belief);
        for (int k = 0; k < BINS; k++) {
            belief[k] = (belief[k] - 1) * RSSI_HEADING_WINDOW_WEIGHT;
        }
        log_update(0, 0);
        return;
    }

    float score[BINS];
    score_shifts(t, z_re, z_im, score);
    spread_belief();
    for (int k = 0; k < BINS; k++) {
        belief[k] += RSSI_HEADING_WINDOW_WEIGHT * score[k];
    }
    int best = argmax(belief);
    float top = belief[best];
    for (int k = 0; k < BINS; k++) {
        belief[k] = fmaxf(belief[k] - top, -RSSI_HEADING_BELIEF_CAP);
    }

    bool trusted = state == RSSI_HEADING_LOCKED || holding(time_us_64());
    bool clear = rival(best) < -RSSI_HEADING_CLEAR_LEAD;
    // Without a hit the bot can't have turned far from where the accelerometers put it. When another angle
    // fits better anyway, the bot has driven to where the signal's pattern looks different
    // (board2_1lb_match2.csv: 110 deg off at 35.5 s and back at 36.4 s, coasting smoothly all along):
    // stay, and learn how it looks here. Only if that doesn't settle it, the angle was wrong.
    bool away = fabs(wrap(peak(belief, best) - shift)) > RSSI_HEADING_MAX_ERR_DEG / 360.0;
    away_run = away && clear ? away_run + 1 : 0;
    bool stay = trusted && away && time_us_64() - last_hit_us > RSSI_HEADING_HIT_US &&
                away_run < RSSI_HEADING_AWAY_UPDATES;
    if (stay) {
        best = nearby();
    }
    double likeliest = peak(belief, best);
    double move = wrap(likeliest - shift);
    int alone = argmax(score);                      // where this window on its own would put it
    double err = -wrap(peak(score, alone) - shift); // turns the model is behind that (for the log)
    if (stay || fabs(move) <= RSSI_HEADING_MAX_ERR_DEG / 360.0) {
        shift = frac(shift + RSSI_HEADING_KP * move);
        // a steadily moving shift means the speed is off by move / UPDATE_S turns/s: fold that into the
        // accel scale (slowly, so accel noise isn't learned)
        if (freq_hz > 0) {
            accel_scale *= 1.0 - RSSI_HEADING_KS * move / UPDATE_S / freq_hz;
        }
    } else if (clear || !trusted) {
        // the evidence for another angle now clearly outweighs this one (a hit turned the bot)
        shift = frac(likeliest);
        good_run = 0;
    }

    float fit = score[(int)(shift * BINS + 0.5) % BINS];
    match += RSSI_HEADING_MATCH_GAIN * (fit - match);

    // learn the pattern: fold in the window turned into the template's frame. The first ones count
    // equally, then it adapts slowly.
    if (stay || (clear && fit >= RSSI_HEADING_Q_MIN)) {
        double tau_us = stay ? RSSI_HEADING_STAY_TAU_US : RSSI_HEADING_TEMPLATE_TAU_US;
        float alpha = fmaxf((float)(RSSI_HEADING_UPDATE_US / tau_us), 1.0f / (t->n + 1));
        for (int h = 0; h < H; h++) {
            float r = TWO_PI_F * (float)frac((h + 1) * likeliest);
            t->re[h] += alpha * (z_re[h] * cosf(r) - z_im[h] * sinf(r) - t->re[h]);
            t->im[h] += alpha * (z_re[h] * sinf(r) + z_im[h] * cosf(r) - t->im[h]);
        }
        if (t->n < 1000) {
            t->n++;
        }
    }

    end_update(clear && match >= RSSI_HEADING_MATCH_GOOD, match < RSSI_HEADING_MATCH_BAD);
    log_update(score[alone], err);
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
        double phase = model_phase(now_us) - shift;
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
