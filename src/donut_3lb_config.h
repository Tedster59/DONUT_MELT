#ifndef DONUT_3LB_CONFIG
#define DONUT_3LB_CONFIG

//---------------LED SETTINGS---------------

// Onboard Pico2 led is on pin 25
// For 3lb:
//  Our usual top AND bottom led pin is 20
#define HEADING_LIGHT_STRIP_PIN	25

// 3lb
#define HEADING_LIGHT_STRIP_PIN2 20

//---------------END LED SETTINGS---------------


//----------DONUT DRIVE SETTINGS---------

// The accelerometer RPM correction (left_stick_x trim + saved curve points on CH10) and its
// limits now live under "RPM CORRECTION CURVE SETTINGS" in donut_config.h (donut_rpm_curve.c).

#define ACCEL_MOUNT_RADIUS_CM 0 // this being 0 prevents accel_offset from going negative in 3lb mode

// this value will need to be tuned to a good speed - Cai
#define HEADING_CONTROL_SENSITIVITY 0.039 // tunes how fast the heading led moves left or right


// Accelerometer zero offsets (g) are different for every board. The rpm only depends on the
// difference between the two sensors, so a wrong accel 2 offset reads as rpm while standing still
// (board 1: 2.1 g, ~310 rpm at rest, a few % high below 1000 rpm).
//
// To measure a board: flash it, plug in USB, keep it killed, flat and still, and send 'z' over the
// serial console. It averages both sensors for 5 s and prints the four #define lines to paste below.
// The ACCEL REST diagnostic line (ACCEL_REST_DIAGNOSTICS) should then show an offset of ~0.
//
// The older values were measured with tests/accel_test.c, which read accelerometer 1 twice
// (fixed), so their accel 2 numbers are really accel 1's. Boards 2-4 still have those until
// they're re-measured with 'z'.
//
// V2.0 board Teddy had: 1x = -4.99, 1y = -4.14, 2x = -5.02, 2y = -4.18 (same problem)

#define BOARD_ID 1 // which V3.1.1 board is installed

// Which bot the board is in. Values that belong to the board (accelerometer offsets) follow
// BOARD_ID; values that belong to the bot (heading LED offset, battery) follow BOT. Both bots
// otherwise run the same settings.
//   BOT_3LB: the beetle, motors facing outwards, 6S
//   BOT_1LB: motors facing inwards, 4S, 35 A AM32 ESCs. Its harness has the two ESC signal wires
//            swapped and one ESC reversed so that the same commands move it the same way as the
//            beetle (tank and melty), so no motor settings differ here.
#define BOT_3LB 1
#define BOT_1LB 2
#define BOT BOT_3LB

#if BOARD_ID == 1
    // measured with 'z' on 2026-11-20 (was 1x -3.61, 1y -4.33, 2x -3.59, 2y -4.31: 2.1 g = ~310 rpm
    // left at rest). The board hung on its USB cable, so both sensors include ~1 g of gravity in
    // X/Y compared with lying flat; that's the same on both and cancels in the rpm.
    #define ACCEL_1_X_OFFSET -4.31
    #define ACCEL_1_Y_OFFSET -5.13
    #define ACCEL_2_X_OFFSET -3.64
    #define ACCEL_2_Y_OFFSET -3.08
#elif BOARD_ID == 2
    // re-measured with 'z' on 2026-12-06 in the beetle harness, mean of 3 runs that agreed within
    // 0.06 g (2026-11-20 values 1x -2.11, 1y -1.52, 2x -1.88, 2y -1.85 left ~0.06 g = ~50 rpm at
    // rest). Noisier than boards 1 and 4: ~1.9 g per axis at rest vs ~1.3 g.
    #define ACCEL_1_X_OFFSET -2.07
    #define ACCEL_1_Y_OFFSET -1.44
    #define ACCEL_2_X_OFFSET -1.78
    #define ACCEL_2_Y_OFFSET -1.74
#elif BOARD_ID == 3
    // measured with 'z' on 2026-12-04 after the repair, mean of 3 runs that agreed within 0.05 g
    // (was 1x -1.78, 1y -0.88, 2x -1.80, 2y -0.87: ~0.3 g = ~110 rpm left at rest). Noise ~1.9 g
    // per axis at rest, like board 2.
    #define ACCEL_1_X_OFFSET -1.73
    #define ACCEL_1_Y_OFFSET -1.06
    #define ACCEL_2_X_OFFSET -2.02
    #define ACCEL_2_Y_OFFSET -0.96
    // RSSI rpm / raw accel rpm at the same moment: flat at 0.981-0.990 from 600 to 3000 rpm (256
    // estimates, board3_match_failsafe.csv, 2026-12-12)
    #define RPM_CURVE_DEFAULT_FACTOR 0.985
#elif BOARD_ID == 4
    // measured with 'z' on 2026-11-20, lying flat as in the bot (was 1x -2.73, 1y -2.61,
    // 2x -2.73, 2y -2.61: 0.65 g = ~170 rpm left at rest)
    #define ACCEL_1_X_OFFSET -3.00
    #define ACCEL_1_Y_OFFSET -2.59
    #define ACCEL_2_X_OFFSET -2.37
    #define ACCEL_2_Y_OFFSET -2.44
#else
    #error "no accelerometer offsets for this BOARD_ID"
#endif


#define THROTTLE_PC_P 0.8 // was 0.5 for working translation test with 1lb on 4/29/26 - Cai

// CAN_ADJUST_ACCEL_MOUNT_RADIUS is defined here so you can use the left_stick_x to trim the
// get_rpm_2accel RPM correction factor (rate: RPM_TRIM_RATE_PER_SEC in donut_config.h)
#define CAN_ADJUST_ACCEL_MOUNT_RADIUS

#define MOTOR_ON_PERCENT_DURATION 0.5 // This might technically be a half of a half - Cai (I still have no idea what this comment means - also Cai)
#define MIN_TRANSLATION_RPM 400

// 0.25 for 1lb donut with 90 degree LED offset, 0.45 or so for 3lb donut with 45 deg LED.
#if BOT == BOT_1LB
    #define LED_OFFSET_PERCENT 0.25 // the legacy 1lb code's value; not yet checked with board 3 in it
#else
    #define LED_OFFSET_PERCENT 0.45
#endif
#define MIN_LED_PERCENT_DURATION 0.25
#define MAX_LED_PERCENT_DURATION 0.5

// MELTY_MAX_TRANSLATION_AGGRESSION is a number from 0..1 which represents how different 
// the throttle sent to each motor can be during a half-rotation
// 1 = very different
// 0 = can't differ at all
#define MELTY_MAX_TRANSLATION_AGGRESSION 0.8 

// Translation lead (us): apply the translation push this much earlier, because the wheels respond
// a few ms late and the bot otherwise travels at an angle to the heading LED. 0 = off. The angle it
// corrects grows with rpm: 1000 us = 12 deg at 2000 rpm, 15 deg at 2500 rpm (the shadow run showed
// 10-15 deg at 2000 rpm; earlier tests 30-45 deg). If the travel direction gets worse instead of
// better, the sign is the other way: try a negative value.
#define TRANSLATION_LEAD_US 1000
#define MELTY_MAX_THROTTLE 1.0

#define TANK_DRIVE_MAX_THROTTLE 0.125
#define TANK_DRIVE_TURNING_MAX_THROTTLE 0.04

// Tank throttle builds up over this long from 0 to 100% (letting off is immediate), and a reversal goes
// to zero and builds up again. Without it a stick flick with the CH9 button held put full reverse on both
// spinning motors at once. The 3lb kept resetting with it (2026-12-12), though one motor was also locked
// by a seized bearing.
#define TANK_RAMP_MS 400

// Holding the CH9 button forces tank mode, wherever the drive mode switch is, with both caps lifted
// to full throttle (same stick curve): for getting out of a pin or throwing the bot around on the
// wheels' gyro effect. Released (or unassigned) = the switch decides, with the normal caps. Releasing
// it with the switch on melty and the throttle up spins up again straight away.
#define TANK_BUTTON_CHANNEL MOMENTARY_CH9
#define TANK_BUTTON_DEBOUNCE_MS 30
// Pressed in melty, the motors coast until the accelerometer rpm has stayed under this for
// TANK_BUTTON_SLOW_READS reads in a row, so tank commands can't brake or reverse the wheels at speed.
// Then tank holds until release, however fast it turns. It can't be much lower: standing still reads
// 250-460 rpm, up to ~590 after hits (board 2 and 3 match logs, 2026-12-12). If a damaged
// accelerometer reads high all the time, the switch still gives tank mode without this check.
#define TANK_BUTTON_MAX_RPM 700
#define TANK_BUTTON_SLOW_READS 8 // fills the rpm smoothing window (RPM_WINDOW_SIZE), 16 ms in total
#define TANK_BUTTON_READ_US 2000

// Motor select, for fighting on with one dead motor: a 3-position switch on this channel. Middle (or
// unassigned) = both motors, low (172) = motor 1 only, high (1811) = motor 2 only, in melty and tank.
// CH8 = the transmitter's switch C, which used to pick the telemetry page (now fixed on one page,
// TELEMETRY_PAGE; its Fuel field shows the selection). Keep switch C in the middle for both motors.
// The other motor gets zero throttle, and traction control is off: with one wheel pushing and the
// other one dragging it took the bot not turning for wheelspin and held the throttle at
// TC_MIN_CEILING (board2_1lb_match3.csv). The stick ramp (THROTTLE_PC_P) limits the throttle instead.
#define MOTOR_SELECT_CHANNEL SWITCH_F
#define MOTOR_SELECT_DEBOUNCE_MS 50

// Battery warning (donut_battery.h): voltage from the ESCs' extended DShot telemetry.
// Warning only (transmitter sensor + log), never limits the bot. The voltage is smoothed over a
// few seconds so spin-up sag doesn't trip it. Warns at 3.5 V/cell (6S 21.0 V, 4S 14.0 V).
// The transmitter gets volts per cell, so one radio alarm (< 3.50) works for both bots.
#if BOT == BOT_1LB
    #define BATTERY_CELLS 4
    // its 35 A ESCs report ~77 A standing still (no current sensor; AM32 reads a floating input),
    // so current is ignored: no 'I' log records, no peak current
    #define ESC_NO_CURRENT_SENSOR
#else
    #define BATTERY_CELLS 6
#endif
#define BATTERY_WARN_V (3.5 * BATTERY_CELLS)
#define BATTERY_WARN_HYST_V 0.3
#define BATTERY_FILTER_TAU_US 3000000


//----------END DONUT DRIVE SETTINGS---------


#endif
