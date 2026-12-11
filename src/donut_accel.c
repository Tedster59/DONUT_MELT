#include "donut_accel.h"
#include "donut_profile.h"

static bot_state_t* _user_bot_state;
static accelerometer_t* accel_1;
static accelerometer_t* accel_2;

#define RPM_WINDOW_SIZE 8   // ~8 rotations of smoothing at 10-15k RPM = a few tens of ms
// smooth_rpm wraps its index with "& (RPM_WINDOW_SIZE - 1)", which only works for powers of two
_Static_assert((RPM_WINDOW_SIZE & (RPM_WINDOW_SIZE - 1)) == 0, "RPM_WINDOW_SIZE must be a power of 2");

static double rpm_buf[RPM_WINDOW_SIZE];
static double rpm_sum = 0;
static uint8_t rpm_idx = 0;
static uint8_t rpm_count = 0;

static inline double smooth_rpm(double raw_rpm) {
    if (rpm_count < RPM_WINDOW_SIZE) {
        rpm_sum += raw_rpm;
        rpm_buf[rpm_idx] = raw_rpm;
        rpm_count++;
    } else {
        rpm_sum += raw_rpm - rpm_buf[rpm_idx];
        rpm_buf[rpm_idx] = raw_rpm;
    }
    rpm_idx = (rpm_idx + 1) & (RPM_WINDOW_SIZE - 1);
    return rpm_sum / rpm_count;
}

// ---------- background reads (3lb) ----------
//
// Each accelerometer has its own hardware I2C controller (i2c0, i2c1). Reading one the blocking way
// (register address, repeated start, 6 data bytes: ~270 us at 400 kHz) held the main loop for
// ~560 us per pair, and the drive and traction control each read when they wanted a value. Now a
// read is queued straight into each controller's command FIFO (7 entries; the FIFO holds 16), both
// controllers run their transaction by themselves in parallel, and a later main loop pass collects
// the 6 bytes from the receive FIFO. A new pair is started every ACCEL_SAMPLE_INTERVAL_US (the
// sensors output at 1 kHz with block data update on); callers take the latest complete pair.
// A sensor that doesn't answer (NACK, timeout, stuck bus) keeps its last good reading, as before.

#ifdef DONUT_3LB_CONFIG

#define ACCEL_SAMPLE_INTERVAL_US 1000
#define ACCEL_READ_TIMEOUT_US 2000  // a read normally takes ~250 us
#define ACCEL_RECOVER_AFTER_FAILS 20 // failed reads in a row (~40 ms): free the bus and reset the controller

typedef struct {
    accelerometer_t* dev;
    i2c_hw_t* hw;
    bool busy;          // a read is in flight
    bool aborting;      // a timed-out read is being aborted
    uint32_t start_us;
    double g[3];        // latest good reading, g, no offsets
    uint32_t errors;
    uint32_t fail_run;  // failed reads in a row
    uint32_t recoveries;
} accel_bg_t;

static accel_bg_t bg[2];
static bool pair_in_flight = false;
static uint32_t next_start_us = 0;
static uint64_t pair_start_us = 0;
static uint64_t sample_us = 0;     // when the latest complete pair was started
static uint32_t sample_seq = 0;    // counts complete pairs

static void bg_drain(i2c_hw_t* hw) {
    while (hw->rxflr) {
        (void)hw->data_cmd;
    }
    (void)hw->clr_tx_abrt;
}

static void bg_set_target(accel_bg_t* s) {
    // one device per controller, so the target address is set once (the SDK sets it per call)
    s->hw->enable = 0;
    s->hw->tar = s->dev->accelerometer_address;
    s->hw->enable = 1;
    bg_drain(s->hw);
}

static void bg_setup(accel_bg_t* s, accelerometer_t* dev) {
    s->dev = dev;
    s->hw = i2c_get_hw(dev->i2c_port);
    s->busy = false;
    s->aborting = false;
    s->errors = 0;
    s->fail_run = 0;
    s->recoveries = 0;
    for (int i = 0; i < 3; i++) {
        s->g[i] = dev->_curr_readings[i];
    }
    bg_set_target(s);
}

// Every read has been failing: the sensor may be holding SDA low mid-byte (a connection bouncing
// under impact, or a reset mid-read). Clock it free, then reset the controller, which also ends an
// abort that can't finish on a stuck bus. ~150 us, at most every ACCEL_RECOVER_AFTER_FAILS reads.
static void bg_recover(accel_bg_t* s) {
    accelerometer_bus_recover(s->dev);
    i2c_init(s->dev->i2c_port, 400 * 1000);
    bg_set_target(s);
    s->aborting = false;
    s->fail_run = 0;
    s->recoveries++;
}

static bool bg_start(accel_bg_t* s, uint32_t now) {
    i2c_hw_t* hw = s->hw;
    if (s->aborting) {
        if (hw->enable & I2C_IC_ENABLE_ABORT_BITS) {
            return false; // the controller is still aborting the last read
        }
        s->aborting = false;
    }
    bg_drain(hw);
    hw->data_cmd = (1u << 7) | LSB_X_REGISTER_ADDRESS; // first data register, auto-increment
    for (int i = 0; i < 6; i++) {
        hw->data_cmd = I2C_IC_DATA_CMD_CMD_BITS
            | (i == 0 ? I2C_IC_DATA_CMD_RESTART_BITS : 0)
            | (i == 5 ? I2C_IC_DATA_CMD_STOP_BITS : 0);
    }
    s->busy = true;
    s->start_us = now;
    return true;
}

// 1 = new reading, -1 = failed, 0 = still running
static int bg_poll(accel_bg_t* s, uint32_t now) {
    i2c_hw_t* hw = s->hw;
    if (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) {
        bg_drain(hw); // NACK or arbitration loss: the controller already gave up
        return -1;
    }
    if (hw->rxflr >= 6) {
        uint8_t b[6];
        for (int i = 0; i < 6; i++) {
            b[i] = (uint8_t)hw->data_cmd;
        }
        for (int i = 0; i < 3; i++) {
            // little endian, 12-bit left-justified (as in accelerometer_get_all_axis)
            int16_t raw = (int16_t)(uint16_t)(b[2*i] | (b[2*i + 1] << 8)) >> 4;
            s->g[i] = raw * ACCEL_SENSITIVITY / 1000.0;
            s->dev->_curr_readings[i] = s->g[i];
        }
        return 1;
    }
    if (now - s->start_us > ACCEL_READ_TIMEOUT_US) {
        hw->enable |= I2C_IC_ENABLE_ABORT_BITS; // stop condition + flush; checked before the next start
        s->aborting = true;
        return -1;
    }
    return 0;
}

void accel_service_update(void) {
    uint32_t now = time_us_32();
    for (int i = 0; i < 2; i++) {
        if (bg[i].busy) {
            int r = bg_poll(&bg[i], now);
            if (r != 0) {
                bg[i].busy = false;
                if (r < 0) {
                    bg[i].errors++;
                    bg[i].fail_run++;
                } else {
                    bg[i].fail_run = 0;
                }
            }
        }
    }
    if (pair_in_flight && !bg[0].busy && !bg[1].busy) {
        pair_in_flight = false;
        sample_us = pair_start_us;
        sample_seq++;
    }
    if (!pair_in_flight && (int32_t)(now - next_start_us) >= 0) {
        next_start_us = now + ACCEL_SAMPLE_INTERVAL_US;
        pair_start_us = time_us_64();
        for (int i = 0; i < 2; i++) {
            if (bg[i].fail_run >= ACCEL_RECOVER_AFTER_FAILS) {
                bg_recover(&bg[i]);
            }
        }
        bool started = bg_start(&bg[0], now);
        started = bg_start(&bg[1], now) || started;
        pair_in_flight = started;
    }
}

uint32_t accel_sample_seq(void) {
    return sample_seq;
}

void accel_service_stats(uint32_t* errors_1, uint32_t* errors_2, uint32_t* recoveries, uint32_t* age_us) {
    if (errors_1) *errors_1 = bg[0].errors;
    if (errors_2) *errors_2 = bg[1].errors;
    if (recoveries) *recoveries = bg[0].recoveries + bg[1].recoveries;
    if (age_us) *age_us = sample_us == 0 ? UINT32_MAX : (uint32_t)(time_us_64() - sample_us);
}

#else

void accel_service_update(void) {}
uint32_t accel_sample_seq(void) { return 0; }
void accel_service_stats(uint32_t* errors_1, uint32_t* errors_2, uint32_t* recoveries, uint32_t* age_us) {
    if (errors_1) *errors_1 = 0;
    if (errors_2) *errors_2 = 0;
    if (recoveries) *recoveries = 0;
    if (age_us) *age_us = UINT32_MAX;
}

#endif

void accel_init(accelerometer_t* user_accel_1, accelerometer_t* user_accel_2, bot_state_t* user_bot_state) {
    accelerometer_init(user_accel_1, user_accel_2);

    accel_1 = user_accel_1;
    accel_2 = user_accel_2;

    _user_bot_state = user_bot_state;

    #ifdef DONUT_3LB_CONFIG
        // one blocking read so there's a real sample from the start, then background reads
        accelerometer_get_all_axis(accel_1);
        accelerometer_get_all_axis(accel_2);
        bg_setup(&bg[0], accel_1);
        bg_setup(&bg[1], accel_2);
        sample_us = time_us_64();
        accel_service_update();
    #endif
}

// gets rpm
// lies about rpm depending on what right_x_percent is and what LEFT_RIGHT_HEADING_CONTROL_DIVISOR is to adjust direction
double get_rpm(double right_x_percent, double accel_offset_cm) {
    #ifdef DONUT_1LB_CONFIG
        double raw_gs = accelerometer_get_y(accel_1);

        // attempts to store 2 decimal places worth of raw_gs into a uint16_t
        _user_bot_state->accel_g_value = (uint16_t) (raw_gs * 100);

        // Reasoning behind the negative sign on "right_x_percent":
        // Centripetal acceleration formula is ac = w^2 * r, meaning w = sqrt(ac/r). 
        // When right_x_percent is negative, you add to the effective radius. 
        // A larger radius results in a smaller calculated software RPM. 
        // A smaller software RPM increases the calculated us_per_rotation, 
        // causing the LED to trigger later in the physical spin (shifting it left).
        double offset_accel_mount_radius_cm = ACCEL_MOUNT_RADIUS_CM + accel_offset_cm;
        double effective_radius_in_cm = offset_accel_mount_radius_cm + (offset_accel_mount_radius_cm * -right_x_percent * HEADING_CONTROL_SENSITIVITY);

        double rpm = fabs(raw_gs - ACCEL_ZERO_G_OFFSET) * 89445.0f;
        rpm = rpm / effective_radius_in_cm;
        rpm = sqrt(rpm);

        return rpm;
    #else
        return -1;
    #endif
}

// returns a fake rpm from 0..2*FAKE_RPM, defaults to FAKE_RPM when right_x_percent == 0
// double get_fake_rpm(double right_x_percent, double accel_offset_cm) {
//     return FAKE_RPM*right_x_percent + FAKE_RPM;
// }

double get_fake_rpm(double right_x_percent, double accel_offset_cm) {
    #ifdef DONUT_1LB_CONFIG
        double raw_gs = 200;

        // attempts to store 2 decimal places worth of raw_gs into a uint16_t
        _user_bot_state->accel_g_value = (uint16_t) (raw_gs * 100);

        // Reasoning behind the negative sign on "right_x_percent":
        // Centripetal acceleration formula is ac = w^2 * r, meaning w = sqrt(ac/r). 
        // When right_x_percent is negative, you add to the effective radius. 
        // A larger radius results in a smaller calculated software RPM. 
        // A smaller software RPM increases the calculated us_per_rotation, 
        // causing the LED to trigger later in the physical spin (shifting it left).
        double offset_accel_mount_radius_cm = ACCEL_MOUNT_RADIUS_CM + accel_offset_cm;
        double effective_radius_in_cm = offset_accel_mount_radius_cm + (offset_accel_mount_radius_cm * -right_x_percent * HEADING_CONTROL_SENSITIVITY);

        double rpm = fabs(raw_gs - ACCEL_ZERO_G_OFFSET) * 89445.0f;
        rpm = rpm / effective_radius_in_cm;
        rpm = sqrt(rpm);

        return rpm;
    #else
        return -1;
    #endif
}

// TEDDY ACCEL MATH STARTS NOW

// Vector math stuff for the multi-acceleromter calcs
Vector2D vec_subtract(Vector2D v1, Vector2D v2) {
    Vector2D result;
    result.x = v1.x - v2.x;
    result.y = v1.y - v2.y;
    return result;
}

float vec_magnitude(Vector2D v) {
    return sqrtf((v.x * v.x) + (v.y * v.y));
}

// Accelerometer 1 minus accelerometer 2 in the X/Y plane (g), with the ACCEL_x_OFFSETs applied:
// the vector the rpm is computed from (rpm = sqrt(|delta| / 2 * 89445)). Latest background sample.
Vector2D accel_read_delta_g(void) {
    #ifdef DONUT_3LB_CONFIG
        accel_service_update();
        const double* Accel1RawData = bg[0].g;
        const double* Accel2RawData = bg[1].g;
        Vector2D a1 = { Accel1RawData[0] - ACCEL_1_X_OFFSET, Accel1RawData[1] - ACCEL_1_Y_OFFSET };
        Vector2D a2 = { Accel2RawData[0] - ACCEL_2_X_OFFSET, Accel2RawData[1] - ACCEL_2_Y_OFFSET };
        return vec_subtract(a1, a2);
    #else
        return (Vector2D){ 0, 0 };
    #endif
}

#define OFFSET_MEASURE_US 5000000

// Averages both sensors' raw X/Y/Z for 5 s and prints the offset #defines for donut_3lb_config.h.
// Blocks the main loop (watchdog fed): only call while the bot isn't live. The board must be flat
// and still; if it's tilted, gravity adds to both sensors equally, which doesn't change the rpm
// (only their difference counts) but makes the individual numbers less meaningful.
void accel_measure_offsets(void) {
    #ifdef DONUT_3LB_CONFIG
        double sum[2][3] = { { 0 } };
        uint32_t n = 0;
        printf("ACCEL measuring offsets for %d s: keep the board flat and still...\n", OFFSET_MEASURE_US / 1000000);
        uint64_t start = time_us_64();
        uint32_t last_seq = accel_sample_seq();
        while (time_us_64() - start < OFFSET_MEASURE_US) {
            watchdog_update();
            accel_service_update(); // every new background sample (1 kHz)
            if (accel_sample_seq() == last_seq) {
                continue;
            }
            last_seq = accel_sample_seq();
            for (int i = 0; i < 3; i++) sum[0][i] += bg[0].g[i];
            for (int i = 0; i < 3; i++) sum[1][i] += bg[1].g[i];
            n++;
        }
        double m[2][3];
        for (int s = 0; s < 2; s++) {
            for (int i = 0; i < 3; i++) m[s][i] = sum[s][i] / n;
        }
        // what the rest reading was with the configured offsets, and what it becomes with these
        double old_dx = (m[0][0] - ACCEL_1_X_OFFSET) - (m[1][0] - ACCEL_2_X_OFFSET);
        double old_dy = (m[0][1] - ACCEL_1_Y_OFFSET) - (m[1][1] - ACCEL_2_Y_OFFSET);
        double old_off = sqrt(old_dx * old_dx + old_dy * old_dy);
        printf("ACCEL offsets from %lu samples (z: accel 1 %+.2f g, accel 2 %+.2f g; ~1 g = flat).\n",
            (unsigned long)n, m[0][2], m[1][2]);
        printf("ACCEL the configured offsets leave %.2f g = %.0f rpm at rest. For BOARD_ID %d paste:\n",
            old_off, sqrt(old_off / 2 * 89445), BOARD_ID);
        printf("    #define ACCEL_1_X_OFFSET %.2f\n", m[0][0]);
        printf("    #define ACCEL_1_Y_OFFSET %.2f\n", m[0][1]);
        printf("    #define ACCEL_2_X_OFFSET %.2f\n", m[1][0]);
        printf("    #define ACCEL_2_Y_OFFSET %.2f\n", m[1][1]);
    #endif
}

// Raw (unsmoothed, uncorrected) RPM from the two accelerometers' latest background sample (no
// waiting), and doesn't touch the drive's smoothing window or bot_state, so traction control can
// call it at its own rate without changing the heading timing.
double accel_read_raw_rpm_2accel(void) {
    #ifdef DONUT_3LB_CONFIG
        accel_service_update();
        const double* Accel1RawData = bg[0].g;
        const double* Accel2RawData = bg[1].g;

        Vector2D Accel1Data, Accel2Data, Accel1Position, Accel2Position;

        Accel1Data.x = Accel1RawData[0];
        Accel1Data.y = Accel1RawData[1];

        Accel2Data.x = Accel2RawData[0];
        Accel2Data.y = Accel2RawData[1];

        Vector2D Accel1Offsets = {ACCEL_1_X_OFFSET, ACCEL_1_Y_OFFSET};
        Vector2D Accel2Offsets = {ACCEL_2_X_OFFSET, ACCEL_2_Y_OFFSET};

        Accel1Data = vec_subtract(Accel1Data, Accel1Offsets);
        Accel2Data = vec_subtract(Accel2Data, Accel2Offsets);

        Accel1Position.x = 1.00 * 1.0/sqrtf(2.0);
        Accel1Position.y = 1.00 * 1.0/sqrtf(2.0);

        Accel2Position.x = -1.00 * 1.0/sqrtf(2.0);
        Accel2Position.y = -1.00 * 1.0/sqrtf(2.0);

        Vector2D delta_A = vec_subtract(Accel1Data, Accel2Data);
        Vector2D delta_pos = vec_subtract(Accel2Position, Accel1Position);

        float mag_delta_A = vec_magnitude(delta_A);
        float mag_delta_Pos = vec_magnitude(delta_pos);

        return sqrtf((mag_delta_A / mag_delta_Pos) * 89445.0f);
    #else
        return -1;
    #endif
}

double get_rpm_2accel(double right_x_percent, double accel_offset_cm) {
    #ifdef DONUT_3LB_CONFIG
        double rpm = accel_read_raw_rpm_2accel();

        // track true unsmoothed peak before any smoothing/adjustment is applied
        if (rpm > _user_bot_state->max_rpm) {
            _user_bot_state->max_rpm = (uint32_t) rpm;
        }

        double smoothed_rpm = smooth_rpm(rpm);
        _user_bot_state->rpm = (uint32_t) smoothed_rpm;

        // non-linear accelerometer correction: saved curve interpolated at this rpm, times the live
        // left-stick trim (donut_rpm_curve.c). accel_offset_cm is not used on the 3lb.
        double correction = rpm_curve_factor(smoothed_rpm);
        _user_bot_state->rpm_correction = (float)correction;
        double adjusted_rpm = correction * smoothed_rpm;
        _user_bot_state->accel_rpm_corrected = (uint32_t)adjusted_rpm;
        // get_rpm_rssi overrides these two when it uses the RSSI estimate instead
        _user_bot_state->rpm_source = RPM_SOURCE_ACCEL;
        _user_bot_state->drive_rpm = (uint32_t)adjusted_rpm;
        return adjusted_rpm + adjusted_rpm * right_x_percent * HEADING_CONTROL_SENSITIVITY;
    #else
        return -1;
    #endif
}
