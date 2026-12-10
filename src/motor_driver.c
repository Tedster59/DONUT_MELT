#include "motor_driver.h"
#include "donut_profile.h"
#include "donut_core1.h"
#include "hardware/sync.h"

// The DShot frames are sent from core 1 (donut_core1.c, motor_send_frames). Core 0 only sets what
// they carry: motor_motor1_set_throttle etc. publish fixed throttles to core 1.

static BidirDShotX1* MOTOR1;
static BidirDShotX1* MOTOR2;

static bot_state_t* _user_bot_state;

static uint64_t _motors_init_us = 0;
static volatile bool _outputs_running = false;

// Bidirectional DShot telemetry, written only by core 1 (motor_send_frames) and read by core 0
// (motor_get_telemetry), both under _telemetry_lock so the snapshot is consistent.
typedef struct {
    uint32_t erpm;
    uint32_t last_erpm_us;   // time_us_32() of the last valid eRPM packet (0 = none yet)
    uint32_t erpm_packets;
    uint32_t checksum_errors;
    uint32_t missing;        // frames the ESC didn't answer
    uint32_t other_packets;  // extended telemetry frames we don't use (status, stress, debug)
    // Extended DShot Telemetry (enabled below): the ESC slips these in between the eRPM answers
    uint32_t voltage_q;      // 0.25 V steps
    uint32_t last_voltage_us;
    uint32_t temperature_c;
    uint32_t last_temperature_us;
    uint32_t current_a;
    uint32_t last_current_us;
    uint32_t edt_packets;    // voltage + temperature + current frames
} motor_telemetry_state_t;

static volatile motor_telemetry_state_t _telemetry[2];
static spin_lock_t* _telemetry_lock;

// The ESC answers each frame ~30us after it ends, and the answer has finished arriving well
// within the 200us frame interval, so reading right before the next send picks up exactly the
// answer to the previous frame.
static void read_telemetry(BidirDShotX1* motor, volatile motor_telemetry_state_t* t) {
    uint32_t value;
    BidirDshotX1TelemetryType type = BidirDShotX1_getTelemetryPacket(motor, &value);
    uint32_t save = spin_lock_blocking(_telemetry_lock);
    switch (type) {
        case BIDIR_ERPM:
            t->erpm = value;
            t->last_erpm_us = time_us_32();
            t->erpm_packets++;
            break;
        case BIDIR_NO_PACKET:
            t->missing++;
            break;
        case BIDIR_CHECKSUM_ERROR:
            t->checksum_errors++;
            break;
        case BIDIR_VOLTAGE:
            t->voltage_q = value;
            t->last_voltage_us = time_us_32() | 1; // never 0 (0 = none yet)
            t->edt_packets++;
            break;
        case BIDIR_TEMPERATURE:
            t->temperature_c = value;
            t->last_temperature_us = time_us_32() | 1;
            t->edt_packets++;
            break;
        case BIDIR_CURRENT:
            t->current_a = value;
            t->last_current_us = time_us_32() | 1;
            t->edt_packets++;
            break;
        default:
            t->other_packets++;
            break;
    }
    spin_unlock(_telemetry_lock, save);
}

// Beacon: DShot command 1 makes the ESC beep its motor without turning it (ESCs only accept
// commands while the motor is stopped). Used to tell the motors apart on the bench.
#define DSHOT_CMD_BEACON1 1
static volatile uint8_t _beacon_motor = 0; // 0 = none
static volatile uint32_t _beacon_until_us = 0;

// Extended DShot Telemetry (Bluejay, AM32, BLHeli_32): DShot command 13 makes the ESC send voltage,
// temperature and current frames in between its eRPM answers, until the ESC resets. ESCs only take
// commands while stopped, and settings commands must arrive several times in a row, so while a
// motor is stopped and answering but hasn't sent an EDT frame lately, send the command
// EDT_ENABLE_FRAMES times, at most every EDT_RETRY_US. It is a stop command to the ESC (no rotation),
// and an ESC without EDT support just ignores it.
#define DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE 13
#define EDT_ENABLE_FRAMES 10
#define EDT_RETRY_US 3000000u
#define EDT_STALE_US 5000000u   // no EDT frame for this long: the ESC was probably reset, enable again
static uint8_t _edt_frames_left[2];
static uint32_t _edt_last_try_us[2];

static bool edt_wanted(uint8_t number, uint32_t now) {
    volatile motor_telemetry_state_t* t = &_telemetry[number - 1];
    if (t->last_erpm_us == 0 || now - t->last_erpm_us > 100000) {
        return false; // the ESC isn't answering (not powered yet): nothing to enable
    }
    uint32_t last_edt = t->last_voltage_us > t->last_temperature_us ? t->last_voltage_us : t->last_temperature_us;
    if (last_edt != 0 && now - last_edt < EDT_STALE_US) {
        return false; // already on
    }
    return _edt_last_try_us[number - 1] == 0 || now - _edt_last_try_us[number - 1] > EDT_RETRY_US;
}

static void send_motor(BidirDShotX1* motor, uint8_t number, uint16_t throttle, uint32_t now) {
    uint8_t* edt_left = &_edt_frames_left[number - 1];
    if (throttle != 0) {
        *edt_left = 0;
    } else if (*edt_left == 0 && edt_wanted(number, now)) {
        *edt_left = EDT_ENABLE_FRAMES;
        _edt_last_try_us[number - 1] = now;
    }

    if (_beacon_motor == number && throttle == 0 && (int32_t)(_beacon_until_us - now) > 0) {
        BidirDShotX1_sendRaw11Bit(motor, DSHOT_CMD_BEACON1);
    } else if (throttle == 0 && *edt_left > 0) {
        (*edt_left)--;
        BidirDShotX1_sendRaw11Bit(motor, DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE);
    } else {
        BidirDShotX1_sendThrottle(motor, throttle);
    }
}

void motor_send_frames(uint16_t m1_throttle, uint16_t m2_throttle) {
    if (!_outputs_running) {
        return; // suspended (flash write): the ESCs see a clean signal loss
    }
    PROF_START(PROF_DSHOT_IRQ);
    read_telemetry(MOTOR1, &_telemetry[0]);
    read_telemetry(MOTOR2, &_telemetry[1]);

    uint32_t now = time_us_32();
    send_motor(MOTOR1, 1, m1_throttle, now);
    send_motor(MOTOR2, 2, m2_throttle, now);
    PROF_STOP(PROF_DSHOT_IRQ);
}

bool motor_get_telemetry(uint8_t motor, motor_telemetry_t* out) {
    if (motor < 1 || motor > 2) {
        return false;
    }
    uint32_t irq = spin_lock_blocking(_telemetry_lock);
    const volatile motor_telemetry_state_t* t = &_telemetry[motor - 1];
    uint32_t erpm = t->erpm;
    uint32_t last_erpm_us = t->last_erpm_us;
    out->erpm_packets = t->erpm_packets;
    out->checksum_errors = t->checksum_errors;
    out->missing = t->missing;
    out->other_packets = t->other_packets;
    out->edt_packets = t->edt_packets;
    uint32_t voltage_q = t->voltage_q, last_voltage_us = t->last_voltage_us;
    uint32_t temperature_c = t->temperature_c, last_temperature_us = t->last_temperature_us;
    uint32_t current_a = t->current_a, last_current_us = t->last_current_us;
    spin_unlock(_telemetry_lock, irq);

    uint32_t now = time_us_32();
    out->voltage_v = voltage_q * 0.25f;
    out->voltage_age_us = last_voltage_us == 0 ? UINT32_MAX : now - last_voltage_us;
    out->temperature_c = temperature_c;
    out->temperature_age_us = last_temperature_us == 0 ? UINT32_MAX : now - last_temperature_us;
    out->current_a = current_a * ESC_EDT_CURRENT_STEP_A;
    out->current_age_us = last_current_us == 0 ? UINT32_MAX : now - last_current_us;

    out->erpm = erpm;
    out->erpm_age_us = (last_erpm_us == 0) ? UINT32_MAX : time_us_32() - last_erpm_us;
    out->rpm = erpm / MOTOR_POLE_PAIRS;
    return last_erpm_us != 0;
}

// throttle range is 0-2000, 0 in 3D mode (forward-backward) is stopped. Each call publishes fixed
// throttles to core 1 (replacing a spin plan) and counts as core 0 being alive.
void motor_set_throttles(uint16_t m1_throttle, uint16_t m2_throttle) {
    core1_set_fixed(m1_throttle, m2_throttle);
}

void motor_motor1_set_throttle(uint16_t throttle) {
    uint16_t m2;
    core1_get_fixed(NULL, &m2, NULL);
    core1_set_fixed(throttle, m2);
}

void motor_motor2_set_throttle(uint16_t throttle) {
    uint16_t m1;
    core1_get_fixed(&m1, NULL, NULL);
    core1_set_fixed(m1, throttle);
}

void motor_set_throttle_for_all(uint16_t throttle) {
    core1_set_fixed(throttle, throttle);
}

void motor_stop_all() {
    core1_set_fixed(0, 0);
}

void motor_init_all(int dshot_speed, int motor1_pin, PIO motor1_pio, int motor2_pin, PIO motor2_pio, bot_state_t* user_bot_state) {
    MOTOR1 = BidirDShotX1_constructor(motor1_pin, dshot_speed, motor1_pio, -1);
    MOTOR2 = BidirDShotX1_constructor(motor2_pin, dshot_speed, motor2_pio, -1);
    if (BidirDShotX1_initError(MOTOR1) || BidirDShotX1_initError(MOTOR2)) {
        printf("MOTOR DShot init failed (motor1 %d, motor2 %d)\n",
            BidirDShotX1_initError(MOTOR1), BidirDShotX1_initError(MOTOR2));
    }

    _user_bot_state = user_bot_state;
    _telemetry_lock = spin_lock_instance(spin_lock_claim_unused(true));

    motor_stop_all();
    _outputs_running = true;
    core1_start(); // sends the frames from now on

    // Only zero throttle is ever sent at boot, and boot never blocks. DShot ESCs arm on zero-throttle
    // frames, which core 1 sends from now on; donut_is_live() keeps the bot down until
    // MOTOR_ESC_ARM_HOLD_MS after this, so the ESCs have time to arm before any throttle is allowed.
    //
    // This used to send 0 - 1000 - 0 with sleep_ms() between (5 s). The DShot library turns 1000
    // into 1047: FULL REVERSE in 3D mode. It was only skipped after a watchdog reboot, so any other
    // reset with the ESCs still powered (brownout, supply glitch, RUN pin, a harness connector
    // bouncing) drove both motors at full reverse for 1 s, with the main loop asleep for 5 s and
    // the killswitch unread. A reset that the full-reverse current itself causes repeats it.
    _motors_init_us = time_us_64();
}

void motor_outputs_suspend(void) {
    if (!_outputs_running) {
        return;
    }
    _outputs_running = false;
    motor_stop_all();
}

void motor_outputs_resume(void) {
    if (_outputs_running) {
        return;
    }
    motor_stop_all();
    _outputs_running = true;
    _motors_init_us = time_us_64(); // the ESCs saw the signal stop: give them the arm hold again
}

bool motor_beacon(uint8_t motor, uint32_t duration_ms) {
    uint16_t m1, m2;
    bool spinning;
    core1_get_fixed(&m1, &m2, &spinning);
    if (motor < 1 || motor > 2 || m1 != 0 || m2 != 0 || spinning || !_outputs_running) {
        return false;
    }
    _beacon_until_us = time_us_32() + duration_ms * 1000;
    _beacon_motor = motor;
    return true;
}

bool motor_outputs_suspended(void) {
    return !_outputs_running;
}

bool motor_esc_arm_hold_active(void) {
    return time_us_64() - _motors_init_us < (uint64_t)MOTOR_ESC_ARM_HOLD_MS * 1000;
}
