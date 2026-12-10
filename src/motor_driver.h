#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include "c_pico_dshot.h"
#include "donut_config.h"

void motor_init_all(int dshot_speed, int motor1_pin, PIO motor1_pio, int motor2_pin, PIO motor2_pio, bot_state_t* user_bot_state);

// DShot frame period. Core 1 schedules each frame from when the previous one was sent (not from
// its target time): after a pause (flash write) catching up with back-to-back frames used to
// restart the PIO mid-frame, and the ESCs could read the chopped frames as random throttles.
#define DSHOT_FRAME_INTERVAL_US 200

// Core 1 only: read both ESCs' answers to the previous frame, then send one frame to each.
// Does nothing while the outputs are suspended.
void motor_send_frames(uint16_t m1_throttle, uint16_t m2_throttle);

// Core 0: both throttles at once (one plan for core 1 instead of two)
void motor_set_throttles(uint16_t m1_throttle, uint16_t m2_throttle);

void motor_motor1_set_throttle(uint16_t throttle);

void motor_motor2_set_throttle(uint16_t throttle);

void motor_set_throttle_for_all(uint16_t throttle);

void motor_stop_all();

// true for MOTOR_ESC_ARM_HOLD_MS after motor_init_all: only zero throttle is sent meanwhile so the
// ESCs can arm (donut_is_live() stays false)
bool motor_esc_arm_hold_active(void);

// Stop sending DShot entirely (the ESCs see a clean signal loss and stop) / start again with zero
// throttle and a fresh MOTOR_ESC_ARM_HOLD_MS. Flash writes suspend the outputs: with interrupts off
// for each erase the DShot stream would otherwise break up into garbage the ESCs can misread.
void motor_outputs_suspend(void);
void motor_outputs_resume(void);
bool motor_outputs_suspended(void);

// Bench: make one ESC beep its motor (DShot beacon, no rotation) for duration_ms. Only while both
// throttles are zero; returns false otherwise. motor = 1 (MOTOR1_PIN) or 2 (MOTOR2_PIN).
bool motor_beacon(uint8_t motor, uint32_t duration_ms);

// Amps per step of the ESC's extended telemetry current frame. AM32 2.20 (our Tekko32s) sends
// current / 50 of its 10 mA units = 0.5 A steps; AM32 2.21+ sends 1 A steps (/100), as do the
// Bluejay/BLHeli_32 docs. Change this if the ESCs get a newer AM32.
#ifndef ESC_EDT_CURRENT_STEP_A
    #define ESC_EDT_CURRENT_STEP_A 0.5f
#endif

// Bidirectional DShot telemetry for one motor (1 or 2). The ESCs answer every DShot frame
// (5 kHz) with their electrical RPM; rpm = erpm / MOTOR_POLE_PAIRS is the motor shaft speed.
// The eRPM has no direction (it's the same forward and reverse in 3D mode).
typedef struct {
    uint32_t erpm;
    uint32_t rpm;
    uint32_t erpm_age_us;     // time since the last valid eRPM packet (UINT32_MAX = never)
    uint32_t erpm_packets;    // running totals since boot
    uint32_t checksum_errors;
    uint32_t missing;
    uint32_t other_packets;
    // Extended DShot Telemetry (the driver enables it while the motor is stopped; ESCs without it
    // never send these, and the ages stay UINT32_MAX)
    uint32_t edt_packets;
    float voltage_v;              // battery voltage at the ESC, 0.25 V steps
    uint32_t voltage_age_us;
    uint32_t temperature_c;       // ESC temperature
    uint32_t temperature_age_us;
    float current_a;              // amps, ESC_EDT_CURRENT_STEP_A steps (ESCs without a current sensor send 0 or nothing)
    uint32_t current_age_us;
} motor_telemetry_t;

// returns false if no eRPM packet has been received yet from that motor
bool motor_get_telemetry(uint8_t motor, motor_telemetry_t* out);

void motor_update_bot_state();

#endif