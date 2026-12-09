#include "donut_drive.h"
#include "donut_profile.h"

#ifndef TRANSLATION_LEAD_US
    #define TRANSLATION_LEAD_US 0
#endif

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
        motor_motor1_set_throttle(left_throttle);
        motor_motor2_set_throttle(right_throttle);
    #endif
}

void handle_one_stick_tank(bot_state_t* bot_state, double right_y_percent, double right_x_percent) {
    if (right_y_percent != 0) {
        // motor 1 reversed, motor 2 forward = drive forward (was the other way round, which drove
        // the 3lb bot backwards on a forward stick; turning and melty were already right)
        handle_tank(bot_state, -right_y_percent, right_y_percent, right_x_percent);
        return;
    } 

    handle_tank(bot_state, -right_x_percent, -right_x_percent, right_x_percent);
}

void handle_all_spin(bot_state_t* bot_state, double left_y_percent, double right_y_percent, uint64_t time_elapsed_this_rotation_us, uint64_t us_per_rotation, double half_rotation_time, double motor_off_edge_time) {
    double distance_to_edge = fmin(1 - fabs(left_y_percent), fabs(left_y_percent));  

    // here's a desmos link for what the calculated motor throttles 
    // look like for various values of left_y_percent and right_y_percent
    // link here: https://www.desmos.com/calculator/iwp9mwik4o

    // the names "more" and "less" are true in the case of moving forwards 
    // and reversed in the case of moving backwards

    // Sinusoidal control: modulate it based on where you are in the rotation:

    // TRANSLATION_LEAD_US: the wheel force follows the throttle a few ms late (ESC response, rotor
    // inertia), so the push landed later in the rotation than commanded and the bot travelled at an
    // angle to the heading LED (30-45 deg at ~2000 rpm, gone when the stick is released). Evaluating
    // the modulation this far ahead makes the push land on the heading. A fixed time is the right
    // angle at every rpm (lead deg = 360 * rpm / 60 * lead_us / 1e6) and either spin direction.
    double angle = (2 * M_PI) * (((double)time_elapsed_this_rotation_us + TRANSLATION_LEAD_US) / (double)us_per_rotation);
    double sinVal = cos(angle);

    double more_motor_percent_throttle = left_y_percent + distance_to_edge * right_y_percent * sinVal;
    double less_motor_percent_throttle = left_y_percent + distance_to_edge * -right_y_percent * sinVal;

    // printf("more_motor_percent_throttle=%lf | ", more_motor_percent_throttle);
    // printf("less_motor_percent_throttle=%lf \n", less_motor_percent_throttle);

    handle_tank(bot_state, more_motor_percent_throttle, less_motor_percent_throttle, 0);
    
    // No longer needed with sinusoidal control. it auto-handles it :)

    // if (time_elapsed_this_rotation_us >= motor_off_edge_time &&
    //    time_elapsed_this_rotation_us <= half_rotation_time - motor_off_edge_time) {
    //    handle_tank(bot_state, more_motor_percent_throttle, less_motor_percent_throttle, 0);
    // } else if (time_elapsed_this_rotation_us >= half_rotation_time + motor_off_edge_time &&
    //    time_elapsed_this_rotation_us <= us_per_rotation - motor_off_edge_time) {
    //    handle_tank(bot_state, less_motor_percent_throttle, more_motor_percent_throttle, 0);    
    //}
}

// true while RSSI is meant to be driving but the drive is on the accelerometer fallback
static bool rpm_fallback_active(bot_state_t* bot_state) {
    #if defined(USE_RSSI_RPM) && defined(DONUT_3LB_CONFIG) && !defined(LIE_ABOUT_RPM)
        return bot_state->rpm_source != RPM_SOURCE_RSSI;
    #else
        return false;
    #endif
}

void handle_spin_led(uint64_t time_elapsed_this_rotation_us, uint64_t us_per_rotation, uint64_t led_on_us, bool strobe) {
    // time_elapsed_this_rotation_us == 0 is "forward" for the sake of spin led purposes

    #ifdef RSSI_RPM_FALLBACK_LED_STROBE_US
        // accel fallback: blank the heading arc every other half period so it visibly strobes
        if (strobe && (time_us_64() / (RSSI_RPM_FALLBACK_LED_STROBE_US / 2)) % 2) {
            led_set_and_update_state(0);
            return;
        }
    #endif

    // if facing left side or right side of 0 within led_on_us/2 us
    if (time_elapsed_this_rotation_us >= us_per_rotation - led_on_us/2 || 
        time_elapsed_this_rotation_us <= led_on_us/2) {
        led_set_and_update_state(1);
    } else {
        led_set_and_update_state(0);
    }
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

    double led_on_us = fmin(MAX_LED_PERCENT_DURATION, fmax(MIN_LED_PERCENT_DURATION, fabs(left_y_percent))) * us_per_rotation;

    double half_rotation_time = us_per_rotation/2;
    double motor_off_edge_time = (half_rotation_time - MOTOR_ON_PERCENT_DURATION*us_per_rotation)/2;

    if (is_close_enough(right_y_percent, 0, 0.1)) {
        // this should just fully spin in circles
        handle_all_spin(bot_state, left_y_percent, 0, time_elapsed_this_rotation_us, us_per_rotation, half_rotation_time, motor_off_edge_time);
    } else {
        // this should translate in the direction dictated by right_y_percent
        handle_all_spin(bot_state, left_y_percent, right_y_percent, time_elapsed_this_rotation_us, us_per_rotation, half_rotation_time, motor_off_edge_time);
    }

    // the heading led triggers at an offset time from the "0" point because of LED_OFFSET_PERCENT 
    // if the robot is spinning in reverse then the offset time needs to change to us_per_rotation - led_offset_us

    // this makes the led blink at the "end" of a rotation as opposed to the "start" 
    // The above line assumes that LED_OFFSET_PERCENT < 0.5, (it still works if it is > 0.5 tho because modulo) 

    // desmos graph with the math: https://www.desmos.com/calculator/cpiiyqxjgb
    
    float led_offset_us = LED_OFFSET_PERCENT*us_per_rotation;
    if (left_y_percent < 0) {
        led_offset_us = us_per_rotation-led_offset_us;
    }
    handle_spin_led(fmod(time_elapsed_this_rotation_us+led_offset_us, us_per_rotation), us_per_rotation, led_on_us,
        !heading_locked && rpm_fallback_active(bot_state));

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
        led_repeat_blink(3);
        double tank_max = TANK_DRIVE_MAX_THROTTLE;
        double turning_max = TANK_DRIVE_TURNING_MAX_THROTTLE;
        #ifdef TANK_UNLIMITED_CHANNEL
            // CH9 button held: no tank caps (only read here, i.e. while live with real channel data)
            if (receiver_get_channel(TANK_UNLIMITED_CHANNEL) > RECEIVER_MIDDLEST_CHANNEL_VALUE + 400) {
                tank_max = 1.0;
                turning_max = 1.0;
            }
        #endif
        handle_one_stick_tank(
            bot_state,
            rescalePercentThrottle(right_y_percent, tank_max, true),
            rescalePercentThrottle(right_x_percent, turning_max, true)
        );
        last_loop = time_us_64();
        return;
    }
}
