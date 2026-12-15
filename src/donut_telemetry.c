#include "donut_telemetry.h"

uint32_t get_seconds_since_boot() {
    return to_ms_since_boot(get_absolute_time()) / 1000.0;
}

void telemetry_output_diagnostics(bot_state_t* bot_state) {
    printf("\n---------DIAGNOSTICS START-------------\n\n");

    #ifdef TIME_SINCE_BOOT_DIAGNOSTICS
        printf("DIAGNOSTICS AT %lu SECS SINCE BOOT \n\n", (unsigned long)get_seconds_since_boot());
    #endif

    #ifdef ACCEL_DIAGNOSTICS
        printf("rpm: %lu | ", (unsigned long)bot_state->rpm);
        printf("accel_g_value: %d | ", bot_state->accel_g_value);
        #ifdef DONUT_3LB_CONFIG
            printf("rpm_correction: %.3f (trim %.3f, %u curve points) \n\n",
                bot_state->rpm_correction, rpm_curve_trim(), rpm_curve_point_count());
        #else
            printf("accel_offset_cm: %lf \n\n", bot_state->accel_offset_cm);
        #endif
    #endif

    #ifdef RSSI_RPM_DIAGNOSTICS
        printf("rssi_rpm: %lu | ", (unsigned long)bot_state->rssi_rpm);
        printf("rssi_rpm_confidence: %f | ", bot_state->rssi_rpm_confidence);
        printf("rssi_state: %u | drive_rpm: %lu (source %s) \n\n", rssi_rpm_state(),
            (unsigned long)bot_state->drive_rpm, bot_state->rpm_source == RPM_SOURCE_RSSI ? "rssi" : "accel");
    #endif

    #ifdef FULL_CONTROLLER_DIAGNOSTICS
        printf("--------FULL CONTROLLER INFO---------\n");
        printf("RIGHT_JOYSTICK_X: %d | ", receiver_get_channel(RIGHT_JOYSTICK_X));
        printf("RIGHT_JOYSTICK_Y: %d \n", receiver_get_channel(RIGHT_JOYSTICK_Y));
        printf("LEFT_JOYSTICK_Y: %d | ", receiver_get_channel(LEFT_JOYSTICK_Y));
        printf("LEFT_JOYSTICK_X: %d \n", receiver_get_channel(LEFT_JOYSTICK_X));
        printf("SWITCH_E: %d | ", receiver_get_channel(SWITCH_E));
        printf("SWITCH_B: %d | ", receiver_get_channel(SWITCH_B));
        printf("SWITCH_C: %d | ", receiver_get_channel(SWITCH_C));
        printf("SWITCH_F: %d \n", receiver_get_channel(SWITCH_F));
        printf("MOMENTARY_CH9: %d | ", receiver_get_channel(MOMENTARY_CH9));
        printf("RPM_CURVE_SAVE_SWITCH (CH10): %d \n\n", receiver_get_channel(RPM_CURVE_SAVE_SWITCH));
    #endif

    #ifdef OTHER_DIAGNOSTICS
        printf("--------OTHER INFO---------\n");
        printf("is_failsafed: %d \n", bot_state->is_failsafed);
        printf("require_zero_throttle: %d \n", bot_state->require_zero_throttle);
        printf("get_curr_drive_mode: %d \n", donut_get_curr_drive_mode());
        printf("is_killswitch_active: %d \n", donut_is_killswitch_active());
        printf("is_throttle_zero: %d \n", donut_is_throttle_zero());
        printf("left_stick_y_percent: %lf \n", receiver_get_percent_for_channel(LEFT_JOYSTICK_Y));
        printf("right_stick_y_percent: %lf \n\n", receiver_get_percent_for_channel(RIGHT_JOYSTICK_Y));
    #endif

    printf("---------DIAGNOSTICS END-------------\n\n");
}

#define LINK_DIAGNOSTICS_INTERVAL_US 1000000
#define RAW_DUMP_LINES_PER_LOOP 4 // keeps each loop's printing short so UART bytes aren't missed

void telemetry_output_link_diagnostics(bot_state_t* bot_state) {
    static uint64_t window_start_us = 0;
    static uint64_t last_call_us = 0;
    static uint32_t loops = 0;
    static uint32_t max_loop_us = 0;
    static uint32_t last_rc_frames = 0;
    static uint32_t last_link_frames = 0;

    uint64_t now = time_us_64();

    // main loop timing. CRSF bytes are buffered by the UART RX interrupt (512 bytes, ~5.5ms at
    // 921600 baud), so only a loop stall longer than that drops bytes ("uart ovf" counts them)
    if (last_call_us != 0 && now - last_call_us > max_loop_us) {
        max_loop_us = (uint32_t)(now - last_call_us);
    }
    loops++;

    #ifdef RSSI_RAW_DUMP
        // CSV lines: R,<timestamp_us>,<rssi (-dBm)>,<link quality %>
        receiver_raw_sample_t sample;
        for (int i = 0; i < RAW_DUMP_LINES_PER_LOOP && receiver_pop_raw_sample(&sample); i++) {
            printf("R,%llu,%u,%u\n", sample.timestamp_us, sample.rssi, sample.link_quality);
        }
    #endif

    if (window_start_us == 0) {
        window_start_us = now;
    }

    #ifdef RSSI_LINK_DIAGNOSTICS
        if (now - window_start_us >= LINK_DIAGNOSTICS_INTERVAL_US) {
            float secs = (now - window_start_us) / 1000000.0f;
            receiver_link_info_t info = receiver_take_link_info();
            uint32_t link_frames = info.link_stats_frames - last_link_frames;

            printf("LINK %.1fs | link_stats %.1f Hz", secs, link_frames / secs);
            if (link_frames > 1) {
                printf(" (gap min %lu max %lu us)", (unsigned long)info.min_gap_us, (unsigned long)info.max_gap_us);
            }
            printf(" | rc %.1f Hz", (info.rc_frames - last_rc_frames) / secs);
            if (link_frames > 0) {
                printf(" | rssi -%u dBm (window -%u..-%u) lq %u%% snr %d",
                    info.last.rssi, info.rssi_min, info.rssi_max, info.last.link_quality, info.last.snr);
            }
            printf(" | loop %.0f Hz max %lu us", loops / secs, (unsigned long)max_loop_us);
            // per window: the total also counts bytes dropped while the loop was blocked on purpose
            // (log dump/save, killed), which made it look like an ongoing problem
            static uint32_t last_ovf = 0;
            uint32_t ovf = receiver_uart_rx_overflows();
            printf(" | uart ovf %lu (total %lu)", (unsigned long)(ovf - last_ovf), (unsigned long)ovf);
            last_ovf = ovf;
            static const char* const state_names[] = { "unlocked", "shadow", "DRIVING" };
            printf(" | rpm accel %lu (corr %lu) rssi %lu conf %.2f %s",
                (unsigned long)bot_state->rpm, (unsigned long)bot_state->accel_rpm_corrected,
                (unsigned long)bot_state->rssi_rpm, bot_state->rssi_rpm_confidence, state_names[rssi_rpm_state()]);
            #ifdef RSSI_RAW_DUMP
                printf(" | raw dropped %lu", (unsigned long)receiver_raw_samples_overwritten());
            #endif
            printf("\n");

            last_rc_frames = info.rc_frames;
            last_link_frames = info.link_stats_frames;
            window_start_us = now;
            loops = 0;
            max_loop_us = 0;
            now = time_us_64(); // don't count our own printing as loop time
        }
    #endif

    last_call_us = now;
}

void telemetry_output_esc_diagnostics(void) {
    static uint64_t window_start_us = 0;
    static motor_telemetry_t last[2];

    uint64_t now = time_us_64();
    if (window_start_us == 0) {
        window_start_us = now;
        return;
    }
    if (now - window_start_us < LINK_DIAGNOSTICS_INTERVAL_US) {
        return;
    }
    float secs = (now - window_start_us) / 1000000.0f;
    window_start_us = now;

    printf("ESC");
    for (uint8_t m = 1; m <= 2; m++) {
        motor_telemetry_t t;
        bool any = motor_get_telemetry(m, &t);
        motor_telemetry_t* l = &last[m - 1];
        printf(" | m%u ", m);
        if (any) {
            printf("erpm %lu rpm %lu (age %lu us)", (unsigned long)t.erpm, (unsigned long)t.rpm, (unsigned long)t.erpm_age_us);
        } else {
            printf("no erpm yet");
        }
        printf(" ok %.0f/s crc %lu miss %lu other %lu",
            (t.erpm_packets - l->erpm_packets) / secs,
            (unsigned long)(t.checksum_errors - l->checksum_errors),
            (unsigned long)(t.missing - l->missing),
            (unsigned long)(t.other_packets - l->other_packets));
        if (t.edt_packets > 0) {
            printf(" | edt %lu/s", (unsigned long)((t.edt_packets - l->edt_packets) / secs + 0.5f));
            if (t.voltage_age_us != UINT32_MAX) printf(" %.2f V", t.voltage_v);
            if (t.temperature_age_us != UINT32_MAX) printf(" %lu C", (unsigned long)t.temperature_c);
            if (t.current_age_us != UINT32_MAX) printf(" %.1f A", t.current_a);
        } else {
            printf(" | no edt");
        }
        *l = t;
    }
    printf("\n");
}

#define ACCEL_REST_READ_INTERVAL_US 2000 // 500 Hz, the accelerometers update at 1 kHz

// Bot sitting still and not live: what the accelerometer rpm is made of. The rpm comes from
// |accel 1 - accel 2|, which is never negative, so at rest it reads above 0 for two reasons:
//   - a leftover offset between the sensors: the mean vector is not ~0, and |mean| ~ mean |dA|
//   - noise: the mean vector is ~0 but the samples scatter (std), and mean |dA| is still > 0
// A leftover offset also shifts readings at speed; noise only matters near standstill.
void telemetry_output_accel_rest_diagnostics(bool live) {
    static uint64_t window_start_us = 0;
    static uint64_t last_read_us = 0;
    static double sum_x, sum_y, sum_xx, sum_yy, sum_mag;
    static uint32_t n;

    uint64_t now = time_us_64();
    if (live) {
        window_start_us = 0; // only measure while still; start a fresh window afterwards
        return;
    }
    if (window_start_us == 0) {
        window_start_us = now;
        sum_x = sum_y = sum_xx = sum_yy = sum_mag = 0;
        n = 0;
    }
    if (now - last_read_us >= ACCEL_REST_READ_INTERVAL_US) {
        last_read_us = now;
        Vector2D d = accel_read_delta_g();
        sum_x += d.x;
        sum_y += d.y;
        sum_xx += (double)d.x * d.x;
        sum_yy += (double)d.y * d.y;
        sum_mag += sqrt((double)d.x * d.x + (double)d.y * d.y);
        n++;
    }
    if (now - window_start_us < LINK_DIAGNOSTICS_INTERVAL_US || n < 2) {
        return;
    }
    double mx = sum_x / n, my = sum_y / n;
    double sx = sqrt(fmax(sum_xx / n - mx * mx, 0));
    double sy = sqrt(fmax(sum_yy / n - my * my, 0));
    double mean_vec = sqrt(mx * mx + my * my);
    double mean_mag = sum_mag / n;
    // rpm = sqrt(|dA| / 2 * 89445), as in accel_read_raw_rpm_2accel
    uint32_t err1, err2, recoveries, age;
    accel_service_stats(&err1, &err2, &recoveries, &age);
    printf("ACCEL REST | mean dA x %+.2f y %+.2f g -> offset %.2f g = %.0f rpm | std x %.2f y %.2f g | mean |dA| %.2f g = %.0f rpm | n %lu | i2c errors %lu/%lu, bus recoveries %lu, sample age %lu us | tc ratio %.3f (%s)\n",
        mx, my, mean_vec, sqrt(mean_vec / 2 * 89445), sx, sy, mean_mag, sqrt(mean_mag / 2 * 89445), (unsigned long)n,
        (unsigned long)err1, (unsigned long)err2, (unsigned long)recoveries, (unsigned long)age,
        traction_ratio(), traction_ratio_learnt() ? "learnt" : "configured");
    window_start_us = 0;
}

// this function and send_telemetry work together to switch between different sets of telemetry to send to transmitter 
uint8_t get_telemetry_state() {
    #ifdef TELEMETRY_PAGE_CHANNEL
        if (receiver_get_channel(TELEMETRY_PAGE_CHANNEL) >= RECEIVER_HIGHEST_CHANNEL_VALUE){
            return TELEMETRY_MOTOR1;
        } else if (receiver_get_channel(TELEMETRY_PAGE_CHANNEL) <= RECEIVER_LOWEST_CHANNEL_VALUE){
            return TELEMETRY_MAIN;
        }
        return TELEMETRY_MOTOR2;
    #else
        return TELEMETRY_PAGE;
    #endif
}

void telemetry_send_telemetry(bot_state_t* bot_state) {
    // battery voltage per cell on its own sensor, the same on every page (nothing is sent until an
    // ESC reports one, so the radio's sensor stays absent/stale rather than reading 0 V)
    if (battery_has_voltage()) {
        receiver_send_battery_voltage(battery_cell_voltage());
    }

    switch(get_telemetry_state()){
        case TELEMETRY_MOTOR1:

            #ifdef DONUT_3LB_CONFIG
            {
                // RSSI page (TELEMETRY_MOTOR1), shown in the battery sensor fields:
                //   Volt = RSSI state: 0.0 unlocked (on accel), 1.0 locked in shadow mode, 2.0 locked and driving,
                //          3.0 RSSI heading tracker locked, 4.0 holding through rejected updates
                //          (RSSI_HEADING; steering only with RSSI_HEADING_DRIVE)
                //   Curr = confidence in % (45.0 = 0.45; locks at RSSI_RPM_MIN_CONFIDENCE, i.e. 20.0)
                //   Capa = RSSI rpm (0 when there is no estimate)
                //   Fuel = 1 (page number)
                // With USE_RSSI_RPM on, Volt 0.0 means the drive has fallen back to the accelerometer.
                // (This replaces the accel_g / LIE_ABOUT_RPM page, which the 3lb never filled in.)
                float conf = fminf(fmaxf(bot_state->rssi_rpm_confidence, 0.0f), 6.5f);
                uint8_t hd = rssi_heading_state();
                uint8_t shown_state = hd == RSSI_HEADING_LOCKED ? 3 : hd == RSSI_HEADING_HOLDING ? 4 : rssi_rpm_state();
                receiver_send_telemetry(shown_state * 10, (uint16_t)(conf * 1000.0f + 0.5f), bot_state->rssi_rpm, 1);
                break;
            }
            #endif

            #ifdef LIE_ABOUT_RPM
                int areWeLyingAboutRPM = 1*10; // the *10 is so it shows up as 1.0 on the transmitter
            #else
                int areWeLyingAboutRPM = 0;
            #endif

            receiver_send_telemetry(areWeLyingAboutRPM,bot_state->accel_g_value,bot_state->rpm,1);
            break;
        case TELEMETRY_MOTOR2:
            // multiplying by 10 to get the numbers to show up as 1.0, 2.0, etc. on the transmitter
            // drive mode decimal = traction control state (TC_STATE_*): 1.3 = melty, traction control watching
            #ifdef TC_SLIP_KNOB
                // Curr = slip target in % (Curr is sent in 0.1 A, so 300 shows as 30.0 = 30%)
                // Fuel = motors selected (MOTOR_SELECT_CHANNEL): 3 = both, 1 or 2 = only that motor
                receiver_send_telemetry(donut_get_curr_drive_mode()*10 + traction_state(),
                    (uint16_t)(traction_target_slip() * 1000.0 + 0.5), bot_state->max_rpm, donut_motors_selected());
            #else
                receiver_send_telemetry(donut_get_curr_drive_mode()*10 + traction_state(),donut_is_killswitch_active()*10,bot_state->max_rpm,donut_motors_selected());
            #endif
            break;
        case TELEMETRY_MAIN:
            #ifdef DONUT_3LB_CONFIG
                // diag2 = saved curve points (shows as N.0), diag3 = current correction factor * 10000
                receiver_send_telemetry(bot_state->is_failsafed*10, rpm_curve_point_count()*10, (uint32_t)(bot_state->rpm_correction*10000), 3);
            #else
                receiver_send_telemetry(bot_state->is_failsafed*10,(bot_state->accel_offset_cm < 0)*10,(uint32_t) fabs(bot_state->accel_offset_cm*10000),3);
            #endif
            break;
    }
}
