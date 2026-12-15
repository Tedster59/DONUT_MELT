#ifndef RECEIVER_H
#define RECEIVER_H

#include "donut_config.h"
#include "crsf.h"

typedef enum {
    RIGHT_JOYSTICK_X,
    RIGHT_JOYSTICK_Y,
    LEFT_JOYSTICK_Y,
    LEFT_JOYSTICK_X,
    SWITCH_E,
    SWITCH_B,
    SWITCH_C,
    SWITCH_F,             // CH8: TX12 switch C (3-position), motor select (MOTOR_SELECT_CHANNEL); was the telemetry page
    MOMENTARY_CH9,        // CH9: TX12 momentary button, hold = tank mode with no throttle caps (TANK_BUTTON_CHANNEL)
    RPM_CURVE_SAVE_SWITCH, // CH10: TX12 momentary button, saves an RPM correction curve point (hold while killed to clear)
    CHANNEL_11,           // CH11: unused (motor select moved to CH8)
    SLIDER_CH12           // CH12: TX12 S1 slider, traction control slip target (TC_SLIP_KNOB)
} Channel;

typedef struct {
    uint32_t rc_frames;          // total RC channel frames received since boot
    uint32_t link_stats_frames;  // total link statistics frames received since boot
    uint32_t min_gap_us;         // shortest/longest time between link stats frames this window
    uint32_t max_gap_us;
    uint8_t rssi_min;            // RSSI range this window (dBm * -1, so min is the strongest)
    uint8_t rssi_max;
    link_statistics_t last;      // most recent link stats frame
} receiver_link_info_t;

typedef struct {
    uint64_t timestamp_us;
    uint8_t rssi;
    uint8_t link_quality;
} receiver_raw_sample_t;

// returns the link counters and resets the per-window min/max fields
receiver_link_info_t receiver_take_link_info();

// only defined with RSSI_RAW_DUMP (declared unconditionally because this header is included
// from the top of donut_config.h, before the diagnostics defines exist)
// pops the oldest unprinted link stats sample; false when none are waiting
bool receiver_pop_raw_sample(receiver_raw_sample_t* out);
uint32_t receiver_raw_samples_overwritten();

// CRSF bytes dropped since boot because the UART receive ring was full (main loop stalled > ~5ms)
uint32_t receiver_uart_rx_overflows();

uint16_t receiver_get_channel(Channel channel);

double receiver_get_percent_for_channel(Channel channel);

uint8_t receiver_is_channel_near_value(Channel channel, uint16_t value, uint16_t tolerance);

void receiver_send_telemetry(uint16_t diag1, uint16_t diag2, uint32_t diag3, uint8_t diag4);
// battery voltage as its own sensor (CRSF vario frame: the radio shows "VSpd", 22.40 = 22.40 V)
void receiver_send_battery_voltage(float volts);

void receiver_init(uart_inst_t* uart_id, int tx_pin, int rx_pin, int link_quality_threshold, int rssi_threshold, bot_state_t* user_bot_state);

void receiver_update();

// why bot_state->is_failsafed is set (bitmask, 0 when not failsafed)
#define FAILSAFE_REASON_LINK 0x01       // CRSF library: last link stats LQ or RSSI past its threshold
#define FAILSAFE_REASON_RC_TIMEOUT 0x02 // no RC frame for RECEIVER_RC_TIMEOUT_US (or none since boot)
uint8_t receiver_failsafe_reasons(void);

// microseconds since the last RC channels frame (UINT32_MAX if none yet)
uint32_t receiver_rc_frame_age_us(void);

#endif