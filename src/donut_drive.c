#include "donut_drive.h"
#include "donut_profile.h"
#include "donut_core1.h"

// takes into account curr_drive_mode whereas donut_is_throttle_zero does not 
uint8_t drive_is_throttle_zero() {
    if (donut_get_curr_drive_mode() == DRIVE_MODE_MELTY) {
        return donut_is_throttle_zero();
    }

    if (donut_get_curr_drive_mode() == DRIVE_MODE_TANK) {
        return receiver_is_channel_near_value(RIGHT_JOYSTICK_X, RECEIVER_MIDDLEST_CHANNEL_VALUE, 50)
        && receiver_is_channel_near_value(RIGHT_JOYSTICK_Y, RECEIVER_MIDDLEST_CHANNEL_VALUE, 100);
    }

    // unknown drive mode: report zero throttle so the caller idles the motors
    // (previously fell off the end of the function, which returns garbage in C)
    return 1;
}

// the tank button has taken over: stays true until it's released, so turning fast in tank mode
// doesn't cut the motors again
static bool tank_button_engaged = false;
static uint8_t tank_button_slow_reads = 0;

void drive_tank_button_reset(void) {
    tank_button_engaged = false;
    tank_button_slow_reads = 0;
}

// true while the tank button is held but the bot is still spinning too fast for tank mode: the
// motors have to coast
static bool tank_button_must_coast(bot_state_t* bot_state, double (*get_rpm)(double, double)) {
    #ifdef TANK_BUTTON_CHANNEL
        if (!donut_is_tank_button_held()) {
            drive_tank_button_reset();
            return false;
        }
        if (donut_is_tank_switch_on()) {
            tank_button_engaged = true; // already in tank mode: the button only lifts the caps
        }
        if (tank_button_engaged) {
            return false;
        }
        static uint64_t last_read_us = 0;
        if (time_us_64() - last_read_us >= TANK_BUTTON_READ_US) {
            last_read_us = time_us_64();
            // 0 = no heading control, which would scale the rpm by the right stick
            if (get_rpm(0, bot_state->accel_offset_cm) < TANK_BUTTON_MAX_RPM) {
                tank_button_slow_reads++;
            } else {
                tank_button_slow_reads = 0;
            }
            tank_button_engaged = tank_button_slow_reads >= TANK_BUTTON_SLOW_READS;
        }
        return !tank_button_engaged;
    #else
        return false;
    #endif
}

uint8_t drive_state(void) {
    if (donut_is_tank_button_held()) {
        return tank_button_engaged ? DRIVE_STATE_BUTTON_TANK : DRIVE_STATE_BUTTON_COAST;
    }
    return donut_get_curr_drive_mode() == DRIVE_MODE_TANK ? DRIVE_STATE_TANK : DRIVE_STATE_MELTY;
}

uint8_t is_close_enough(double num1, double num2, double tolerance) {
    return fabs(num1 - num2) <= tolerance;
}

// goes from rpm -> microseconds per rotation
double rpm_to_upr(double rpm) {
    if (!(rpm > 0)) { // 0, negative or NaN
        return 0;
    }
    // (the old "(uint64_t) 60000000.0 / rpm" only cast the constant, so it never truncated anyway)
    return 60000000.0 / rpm;
}

uint16_t percentThrottleToThrottleCommand(double percent_throttle) {
    uint16_t throttle;

    // -1..0 -> 999..0 AND 0..1 -> 1001..2000
    // 0 percent_throttle or 0.5 percent_throttle becomes a 0 throttle command
    if (percent_throttle > 0) {
        throttle = 1001 + 999*percent_throttle;
    } else if (percent_throttle < 0) {
        throttle = -999*percent_throttle;
    } else {
        throttle = 0;
    }

    return throttle;
}

void handle_idle(bot_state_t* bot_state, double left_y_percent, double right_y_percent, double right_x_percent) {
    motor_stop_all();
}

void handle_tank(bot_state_t* bot_state, double left_y_percent, double right_y_percent, double right_x_percent) {
    uint16_t left_throttle = percentThrottleToThrottleCommand(left_y_percent);
    uint16_t right_throttle = percentThrottleToThrottleCommand(right_y_percent);

    #ifndef NO_MOTOR_SPINNING
        motor_set_throttles(left_throttle, right_throttle);
    #else
        motor_stop_all(); // still tells core 1 that core 0 is running
    #endif
}

// one motor's next throttle on the way to target: the size grows by at most step, shrinking is
// immediate, and a change of direction starts again from zero
static double tank_ramp(double current, double target, double step) {
    if (current * target < 0) {
        current = 0;
    }
    if (fabs(target) <= fabs(current)) {
        return target;
    }
    double size = fmin(fabs(current) + step, fabs(target));
    return target < 0 ? -size : size;
}

void handle_one_stick_tank(bot_state_t* bot_state, double right_y_percent, double right_x_percent) {
    // turning: both motors the same way
    double m1 = -right_x_percent;
    double m2 = -right_x_percent;
    if (right_y_percent != 0) {
        // motor 1 reversed, motor 2 forward = drive forward (was the other way round, which drove
        // the 3lb bot backwards on a forward stick; turning and melty were already right)
        m1 = -right_y_percent;
        m2 = right_y_percent;
    }

    #ifdef TANK_RAMP_MS
        static double last_m1 = 0, last_m2 = 0;
        static uint64_t last_us = 0;
        uint64_t now = time_us_64();
        uint64_t dt = now - last_us;
        last_us = now;
        if (dt > 20000) { // the motors were stopped or in melty: start from zero
            last_m1 = last_m2 = 0;
            dt = 0;
        }
        double step = dt / (TANK_RAMP_MS * 1000.0);
        m1 = last_m1 = tank_ramp(last_m1, m1, step);
        m2 = last_m2 = tank_ramp(last_m2, m2, step);
    #endif
    handle_tank(bot_state, m1, m2, right_x_percent);
}

// The melty motor throttles (sinusoidal translation, TRANSLATION_LEAD_US) and the heading LED arc are
// worked out on core 1 from the spin plan handle_spin publishes (donut_core1.c: spin_throttles,
// spin_led), at the moment each DShot frame goes out and continuously for the LED.

// true while RSSI is meant to be driving but the drive is on the accelerometer fallback
static bool rpm_fallback_active(bot_state_t* bot_state) {
    #if defined(USE_RSSI_RPM) && defined(DONUT_3LB_CONFIG) && !defined(LIE_ABOUT_RPM)
        return bot_state->rpm_source != RPM_SOURCE_RSSI;
    #else
        return false;
    #endif
}

void handle_spin(bot_state_t* bot_state, double left_y_percent, double right_y_percent, double right_x_percent, double (*get_rpm)(double, double)) {
    // we only want to calculate RPM once per rotation
    // Accordingly, there's technically some other stuff 
    // we could avoid recalculating but it's mostly just 
    // math calls so I am gonna ignore it for now! - Cai
    static double rpm; 
    
    if (bot_state->this_rotations_start_time_us == ROTATION_NOT_STARTED) {
        rpm = get_rpm(right_x_percent, bot_state->accel_offset_cm);
        bot_state->this_rotations_start_time_us = time_us_64();
    }

    // No usable rotation period (RPM 0, negative or NaN): everything below divides by it, and the
    // NaNs that produced used to cut the motors for that loop and fed NaN into integer conversions.
    // Spin both motors at the commanded throttle without translation and retry the RPM read.
    if (!(rpm > 0)) {
        handle_tank(bot_state, left_y_percent, left_y_percent, 0);
        led_set_and_update_state(1);
        rpm = get_rpm(right_x_percent, bot_state->accel_offset_cm);
        bot_state->this_rotations_start_time_us = time_us_64();
        return;
    }

    // if we aren't fast enough to translate, spin up as fast as possible (can be bypassed)
    #ifndef BYPASS_MIN_TRANSLATION_RPM
        if (rpm < MIN_TRANSLATION_RPM) {
            handle_tank(bot_state, 1, 1, 0);
            led_set_and_update_state(1);
            return;
        }
    #endif

    uint64_t now = time_us_64();
    double us_per_rotation = rpm_to_upr(rpm);
    double time_elapsed_this_rotation_us = now - bot_state->this_rotations_start_time_us;

    // RSSI phase-locked heading (RSSI_HEADING_DRIVE): while locked it supplies the rotation timing.
    // The rpm-based timing keeps running underneath: its rotation start is kept in step with the
    // tracker so that losing the lock doesn't jump the heading, and get_rpm is still called once per
    // rotation (it keeps the accel rpm, the RSSI search seed and the logs current).
    static double last_heading_fraction = -1;
    bool heading_locked = false;
    {
        double hd_upr, hd_elapsed;
        double rpm_fraction = fmin(time_elapsed_this_rotation_us / us_per_rotation, 0.999999);
        if (rssi_heading_timing(now, right_x_percent, rpm_fraction, &hd_upr, &hd_elapsed)) {
            double fraction = hd_elapsed / hd_upr;
            bool wrapped = last_heading_fraction >= 0 && fraction < last_heading_fraction - 0.5;
            last_heading_fraction = fraction;
            bot_state->this_rotations_start_time_us = now - (uint64_t)(fraction * us_per_rotation);
            if (wrapped) {
                rpm = get_rpm(right_x_percent, bot_state->accel_offset_cm);
            }
            us_per_rotation = hd_upr;
            time_elapsed_this_rotation_us = hd_elapsed;
            heading_locked = true;
        } else {
            last_heading_fraction = -1;
        }
    }

    // Publish the rotation model for core 1: where in the rotation the bot is now, and the period.
    // Core 1 extrapolates from it until the next pass, so the LED edges and the translation push no
    // longer wait for this loop to come round.
    //
    // LED: on for clamp(|throttle|, MIN, MAX) of a rotation, centred on the heading shifted by
    // LED_OFFSET_PERCENT (mirrored when spinning in reverse, so it's at the "end" of the rotation
    // either way); desmos graph with the math: https://www.desmos.com/calculator/cpiiyqxjgb
    double led_fraction = fmin(MAX_LED_PERCENT_DURATION, fmax(MIN_LED_PERCENT_DURATION, fabs(left_y_percent)));
    spin_plan_t plan = {
        .t_ref_us = now,
        .frac_ref = time_elapsed_this_rotation_us / us_per_rotation,
        .us_per_rotation = us_per_rotation,
        #ifdef NO_MOTOR_SPINNING
            .base = 0,
            .translation = 0,
        #else
            .base = left_y_percent,
            // translate in the direction dictated by right_y_percent, or just spin
            .translation = is_close_enough(right_y_percent, 0, 0.1) ? 0 : right_y_percent,
        #endif
        .led_offset_frac = left_y_percent < 0 ? 1 - LED_OFFSET_PERCENT : LED_OFFSET_PERCENT,
        .led_half_width_frac = led_fraction / 2,
        .led_strobe = !heading_locked && rpm_fallback_active(bot_state),
    };
    core1_set_spin(&plan);

    // if we have completed a rotation, get ready for next rotation (the tracker handles this itself)
    if (!heading_locked && time_elapsed_this_rotation_us >= us_per_rotation) {
        // Advance the start by exactly one rotation instead of jumping to "now": the loop notices
        // the boundary up to one iteration late, and restarting from "now" adds that overshoot to
        // every rotation, which shows up as a steady heading drift. If we're more than a rotation
        // behind (stall, first loop after re-arming, rpm of 0), resync to now instead.
        if (time_elapsed_this_rotation_us >= 2 * us_per_rotation) {
            bot_state->this_rotations_start_time_us = time_us_64();
        } else {
            // round (not truncate) so the sub-microsecond remainder doesn't bias the drift one way
            bot_state->this_rotations_start_time_us += (uint64_t)(us_per_rotation + 0.5);
        }
        rpm = get_rpm(right_x_percent, bot_state->accel_offset_cm);
    }
}

// -1..1 -> -max..max
double rescalePercentThrottle(double percent_throttle, double max, bool use_deadzone) {
    if (use_deadzone && percent_throttle >= -0.025 && percent_throttle <= 0.025) {
        return 0;
    }
    return percent_throttle * max;
}

// assumes all percents given are -1..1
void drive_update_bot_state(bot_state_t* bot_state, pc_state_t* throttle_pc_state, double left_y_percent, double left_x_percent, double right_y_percent, double right_x_percent, double (*get_rpm)(double, double)) { 
    static uint64_t last_loop = 0;

    pc_update_pc_state(throttle_pc_state, time_us_64() - last_loop);

    #if defined(CAN_ADJUST_ACCEL_MOUNT_RADIUS) && defined(DONUT_3LB_CONFIG)
        // left stick X trims the rpm correction factor (saved into the curve with CH10).
        // Ignored while RSSI is driving: the trim has no visible effect then, so it would only
        // change silently and surprise you on the next fallback to the accelerometer.
        if (bot_state->rpm_source != RPM_SOURCE_RSSI) {
            rpm_curve_adjust_trim(left_x_percent, time_us_64() - last_loop);
        }
    #elif defined(CAN_ADJUST_ACCEL_MOUNT_RADIUS)
        // legacy 1lb: left stick X adjusts the accel mount radius offset in cm
        if (left_x_percent <= -0.05 || left_x_percent >= 0.05) {
            float delta = ACCEL_OFFSET_SENSITIVITY*(left_x_percent/fabs(left_x_percent));
            // delta = fmin(fmax(0.8, left_x_percent), RPM_MULTIPLIER_UPPER_LIMIT); // Bad - this caps the offset
            bot_state->accel_offset_cm += delta;

            bot_state->accel_offset_cm = fmin(fmax(0.8, bot_state->accel_offset_cm), RPM_MULTIPLIER_UPPER_LIMIT);
        }
    #endif

    // rpm is no longer read here — bot_state->rpm is kept current by
    // get_rpm/get_rpm_2accel itself, called once per rotation from handle_spin
    // (and every IDLE_RPM_REFRESH_US while idling in melty mode, below)

    if (donut_get_curr_drive_mode() == DRIVE_MODE_TANK) {
        // the next melty loop reads a fresh rpm instead of carrying on from the last spin's
        bot_state->this_rotations_start_time_us = ROTATION_NOT_STARTED;
    }

    // (checked before the zero throttle test so it also runs with the sticks centred)
    if (tank_button_must_coast(bot_state, get_rpm)) {
        led_repeat_blink(5);
        throttle_pc_state->curr_target = 0;
        throttle_pc_state->curr_value = 0;
        traction_reset();
        handle_idle(bot_state, left_y_percent, right_y_percent, right_x_percent);
        last_loop = time_us_64();
        return;
    }

    if(drive_is_throttle_zero()) {
        if (donut_get_curr_drive_mode() == DRIVE_MODE_MELTY) {
            led_repeat_blink(4);

            // handle_spin isn't running, so nothing else reads the rpm: keep it current while the
            // bot coasts, otherwise the RSSI search stays centred on the last powered speed
            static uint64_t last_idle_rpm_us = 0;
            if (time_us_64() - last_idle_rpm_us >= IDLE_RPM_REFRESH_US) {
                last_idle_rpm_us = time_us_64();
                get_rpm(right_x_percent, bot_state->accel_offset_cm);
            }
        } else {
            led_repeat_blink(5);
        }

        throttle_pc_state->curr_target = 0;
        throttle_pc_state->curr_value = 0;
        traction_reset();
        handle_idle(bot_state, left_y_percent, right_y_percent, right_x_percent);
        last_loop = time_us_64();
        return;
    }

    if (donut_get_curr_drive_mode() == DRIVE_MODE_MELTY) {
        throttle_pc_state->curr_target = rescalePercentThrottle(left_y_percent, MELTY_MAX_THROTTLE, false);

        // Traction control replaces the THROTTLE_PC_P ramp while it can act: the stick goes
        // straight through and the traction cap is the only limit. The applied (capped) value is
        // written back so that if traction control drops out (ESC telemetry lost), the ramp
        // continues from what was actually being applied instead of jumping to full stick.
        if (traction_controls_throttle()) {
            throttle_pc_state->curr_value = throttle_pc_state->curr_target;
        }
        PROF_START(PROF_TRACTION);
        throttle_pc_state->curr_value = traction_limit_throttle(throttle_pc_state->curr_value);
        PROF_STOP(PROF_TRACTION);

        handle_spin(
            bot_state, 
            throttle_pc_state->curr_value, 
            rescalePercentThrottle(right_y_percent, MELTY_MAX_TRANSLATION_AGGRESSION, true), 
            right_x_percent, 
            get_rpm
        );
        last_loop = time_us_64();
        return;
    } 
    
    if (donut_get_curr_drive_mode() == DRIVE_MODE_TANK) {
        traction_reset();
        // back in melty, the THROTTLE_PC_P ramp (if it's in use) starts from zero again
        throttle_pc_state->curr_target = 0;
        throttle_pc_state->curr_value = 0;
        led_repeat_blink(3);
        double tank_max = TANK_DRIVE_MAX_THROTTLE;
        double turning_max = TANK_DRIVE_TURNING_MAX_THROTTLE;
        if (donut_is_tank_button_held()) { // no caps
            tank_max = 1.0;
            turning_max = 1.0;
        }
        handle_one_stick_tank(
            bot_state,
            rescalePercentThrottle(right_y_percent, tank_max, true),
            rescalePercentThrottle(right_x_percent, turning_max, true)
        );
        last_loop = time_us_64();
        return;
    }
}
