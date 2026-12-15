#ifndef DONUT_CONFIG_H
#define DONUT_CONFIG_H

#include "donut_dependencies.h"

void donut_init_bot_state();

uint8_t donut_is_throttle_zero();

uint8_t donut_is_killswitch_active();

uint8_t donut_get_curr_drive_mode();

// the tank button (TANK_BUTTON_CHANNEL, debounced) is held: tank mode with no throttle caps, whatever
// the drive mode switch says
bool donut_is_tank_button_held(void);

// the drive mode switch alone, ignoring the tank button
bool donut_is_tank_switch_on(void);

// which motors may run (MOTOR_SELECT_CHANNEL, debounced): bit 0 = motor 1, bit 1 = motor 2
#define MOTORS_BOTH 3
uint8_t donut_motors_selected(void);

uint8_t donut_should_spin_clockwise();

// Call after anything that blocked the main loop (flash writes, the USB dump, 'z'): the receiver
// input that arrived meanwhile isn't trusted, so the bot can't go live until INPUT_LOCKOUT_MS has
// passed, the receiver has been healthy for INPUT_LOCKOUT_RX_HEALTHY_MS since, and the killswitch
// has been seen killed after the lockout (a switch flipped to armed during the block is ignored).
void donut_note_loop_blocked(void);

//----------BOT TYPE----------

//#include "donut_1lb_config.h"
#include "donut_3lb_config.h"

//----------END BOT TYPE----------


//----------DEBUG SETTINGS----------

// #define RUNNING_A_TEST

//#define FAKE_RPM 60 // the fake rpm to be used in get_fake_rpm (in some capacity)

// #define LIE_ABOUT_RPM // fakes RPM data
// #define LIE_ABOUT_INPUT // fakes receiver data
// #define NO_MOTOR_SPINNING // prevents motors from spinning up if defined
#define BYPASS_MIN_TRANSLATION_RPM // lets us attempt to translate under MIN_TRANSLATION_RPM if defined

//----------END DEBUG----------


//---------------LED SETTINGS---------------

#define SLOW_BLINK 500
#define FAST_BLINK 50
#define REPEAT_BLINK 250

//---------------END LED SETTINGS---------------


//----------ACCELEROMETER SETTINGS----------

#define ACCEL_1_I2C_PORT i2c0
#define ACCEL_1_I2C_SDA 4
#define ACCEL_1_I2C_SCL 5

#define ACCEL_2_I2C_PORT i2c1
#define ACCEL_2_I2C_SDA 10
#define ACCEL_2_I2C_SCL 11

//----------END ACCELEROMETER SETTINGS----------


//----------REICEVER SETTINGS----------

#define RECEIVER_UART_ID uart1
#define RECEIVER_UART_TX_PIN 8
#define RECEIVER_UART_RX_PIN 9

#define RECEIVER_LOWEST_CHANNEL_VALUE 222 // actual lowest is 172 for knobs and 212 for joysticks
#define RECEIVER_HIGHEST_CHANNEL_VALUE 1780 // actual highest is 1790
#define RECEIVER_MIDDLEST_CHANNEL_VALUE 1001 // (222 + 1780)/2 = 1001

// failsafe if no RC channels frame arrives for this long (frames normally arrive every ~1ms at 1kHz,
// ~20ms at the slowest 50Hz ELRS rate). Catches a receiver that stops talking without reporting low LQ.
#define RECEIVER_RC_TIMEOUT_US 100000

// the killswitch (CH5) has to read the other way continuously for this long before it takes effect,
// in either direction. A single bad RC frame mid-spin otherwise kills the bot, and the kill latches
// require_zero_throttle, so it stays dead until the stick comes back to zero (seen in testing: a
// mid-spin cut with no failsafe and the switch untouched). 50ms is ~50 frames at 1kHz (2-3 at
// 50Hz), and nothing next to a multi-second spindown.
// Filtered glitches are logged as G events.
#define KILLSWITCH_DEBOUNCE_MS 50

// After a failsafe clears, stay stopped this long so the killswitch is read again (and debounced)
// before the bot can go live
#define FAILSAFE_REARM_HOLD_MS (2 * KILLSWITCH_DEBOUNCE_MS)

//----------END REICEVER SETTINGS----------


//----------RSSI RPM SETTINGS----------

// uses get_rpm_rssi (RSSI estimate, falling back to get_rpm_2accel) for the 3lb drive loop
// #define USE_RSSI_RPM

#define RSSI_RPM_GRID_INTERVAL_US 1000     // RSSI resample spacing: matches the 1kHz packet rate, Nyquist = 30000 RPM per RSSI cycle/rotation
#define RSSI_RPM_BUF_SIZE 512              // grid samples analysed: 512 * 1ms = 512ms window
#define RSSI_RPM_MAX_GAP_US 250000         // link stats gap that discards the history
#define RSSI_RPM_UPDATE_INTERVAL_US 50000  // how often a new estimate is started (the scan then runs one frequency per main loop)
#define RSSI_RPM_MIN_SEED_RPM 300          // don't search until the accel says we're spinning
#define RSSI_RPM_SEARCH_FRACTION 0.3f      // search accel_rpm * (1 +/- this)
#define RSSI_RPM_SEARCH_STEPS 48           // frequencies evaluated across that band
#define RSSI_RPM_HARMONIC 1                // RSSI cycles per rotation of the fundamental (keep 1: the summed harmonics cover multi-lobe patterns)
#define RSSI_RPM_NUM_HARMONICS 4           // power at f, 2f, 3f, 4f is summed per candidate (3lb RSSI: 3rd harmonic is the strongest)
#define RSSI_RPM_MIN_CONFIDENCE 0.20f      // minimum confidence for get_rpm_rssi to trust the estimate
                                           // (first_spin.csv replay: 99.6% locked while powered, 0 false locks)
#define RSSI_RPM_MAX_SUBHARMONIC_RATIO 0.3f // reject a peak when the power only f/2 or f/3 would add is >= this fraction
                                           // of its own: it's a harmonic of a slower rotation
#define RSSI_RPM_MAX_AGE_US 200000         // older than this and get_rpm_rssi falls back to accel
// get_rpm_rssi shifts the estimate from the middle of its window to now using the accel speed
// trend, and only drives on it while the speed is changing slower than this and the result is
// within RSSI_RPM_MAX_ACCEL_DIFF of the corrected accel rpm (spin-ups and coast-downs stay on accel)
#define RSSI_RPM_MAX_SLOPE_RPM_S 300.0     // ~2.5% lag correction at 3000 rpm; spinup_two ran 220-440 rpm/s
#define RSSI_RPM_MAX_ACCEL_DIFF 0.05       // RSSI and accel agree within ~1% at steady speed

// while live at zero throttle in melty mode, keep reading the accel rpm at this interval so the
// RSSI search stays centred on the real speed during a coast-down (it used to freeze at the last
// powered value)
#define IDLE_RPM_REFRESH_US 20000

// While USE_RSSI_RPM is driving but has fallen back to the accelerometer (or hasn't locked yet),
// the heading LED strobes on/off with this period instead of showing a steady arc.
// Solid heading arc = RSSI, strobing arc = accel fallback. Comment out to disable.
#define RSSI_RPM_FALLBACK_LED_STROBE_US 80000

// CH10 (RPM_CURVE_SAVE_SWITCH) while RSSI is locked and the speed is steady saves the MEASURED
// factor (rssi rpm / raw accel rpm) as the curve point instead of the hand-trimmed one. Works in
// shadow mode too (USE_RSSI_RPM off), so you can calibrate the accel curve with RSSI before trusting
// RSSI to drive. Commented out = CH10 always saves the hand trim (current setting: tuning by hand
// until the harmonic-sum RSSI lock has been checked against real spins).
// #define RPM_CURVE_SAVE_FROM_RSSI
// Phase-locked heading from the RSSI pattern (donut_rssi_heading.h). RSSI_HEADING runs the tracker
// and logs it (H/J records) without touching the drive; add RSSI_HEADING_DRIVE to time the heading
// LED and translation from it while it's locked (the rpm-based timing takes over whenever it isn't).
#define RSSI_HEADING
#define RSSI_HEADING_DRIVE
#define RSSI_HEADING_WINDOW_US 200000      // RSSI analysed per update (~4-10 rotations at 1200-3000 rpm)
#define RSSI_HEADING_UPDATE_US 50000       // update rate (20 Hz)
#define RSSI_HEADING_HARMONICS 4           // pattern harmonics matched (the 3rd carries most of the precision)
#define RSSI_HEADING_ACCEL_TAU_US 15000    // low pass on the tracker's own accel rpm. bot_state->rpm averages 8
                                           // rotations and runs ~0.16 s late (board3_match_failsafe.csv): 5-7%
                                           // off in a hard spin-up, so the heading never locked
// The settings from here to LOSE_UPDATES were compared on three match logs (2026-12-12) against a
// heading worked out offline from the whole log: tools/c_replay/heading_score.py
#define RSSI_HEADING_SLOPE_UPDATES 6       // updates the speed trend is fitted over (0.25 s)
#define RSSI_HEADING_MAX_SLOPE 1500.0      // rpm/s: the trend is limited to this
#define RSSI_HEADING_WINDOW_WEIGHT 12.0f   // how strongly one window (a match of 0..1) speaks for an angle
#define RSSI_HEADING_DRIFT_DEG 12.0f       // the model can be off by about this much per update
#define RSSI_HEADING_BELIEF_CAP 30.0f      // the most that can speak against an angle: how long the heading
                                           // resists before following windows that all match elsewhere
#define RSSI_HEADING_CLEAR_LEAD 3.0f       // the likeliest angle leads every other one by this: no rival
#define RSSI_HEADING_KP 0.5                // fraction of the way to the likeliest angle per update
#define RSSI_HEADING_KS 0.005              // accel-to-true-rpm scale correction per update (error / update period)
#define RSSI_HEADING_TEMPLATE_TAU_US 1000000 // how slowly the learned pattern adapts
#define RSSI_HEADING_Q_MIN 0.5f            // only learn the pattern from windows that fit it this well
#define RSSI_HEADING_MAX_ERR_DEG 40        // further off than this is a jump: only after a hit, or once it has lasted
#define RSSI_HEADING_HIT_SPAN_US 20000     // a hit: the raw accel rpm changes within 1-2 of these...
#define RSSI_HEADING_HIT_RPM 60            // ...by more than this
#define RSSI_HEADING_HIT_FRACTION 0.03     // ...plus this share of the rpm
#define RSSI_HEADING_HIT_US 600000         // jumps are allowed this long after one; otherwise only when
#define RSSI_HEADING_AWAY_UPDATES 30       // another angle has been clearly likelier this many updates in a row
#define RSSI_HEADING_STAY_TAU_US 250000    // how fast the pattern is relearned while staying
#define RSSI_HEADING_MATCH_GAIN 0.2f       // averaging of how well windows fit the angle steered by (~0.25 s)
#define RSSI_HEADING_MATCH_GOOD 0.5f       // at least this and no rival angle: good update
#define RSSI_HEADING_MATCH_BAD 0.3f        // less than this: bad update
#define RSSI_HEADING_LOCK_UPDATES 6        // good updates in a row to lock
#define RSSI_HEADING_LOSE_UPDATES 10       // bad updates in a row to lose the lock
#define RSSI_HEADING_MAX_RPM_DIFF 0.10     // tracker rpm this far from the RSSI rpm: re-seed the speed from the
                                           // RSSI rpm, keeping the angle (both speeds get noisy on rough ground)
#define RSSI_HEADING_RESEED_UPDATES 3      // ...only after this many updates in a row disagree (one RSSI rpm
                                           // can be a 3/4 or 4/3 alias; one update at that speed = 150 deg)
#define RSSI_HEADING_MAX_SCALE_OFF 0.15    // ignore RSSI rpm estimates further than this from the raw accel rpm: after
                                           // a hit one gave a scale of 0.55 (board2_1lb_match.csv, 66.9 s)
#define RSSI_HEADING_SCALE_GAIN 0.1        // accel scale: share of the way to RSSI rpm / accel rpm per RSSI estimate, both
                                           // taken at the same moment (they agree within ~1% even in a spin-up)
#define RSSI_HEADING_HOLD_US 2000000       // keep steering on the model this long after losing the lock
                                           // (heading_shadow2.csv: rough concrete, 28% locked, rejects come in bursts)
#define RSSI_HEADING_LATENCY_US 0          // RSSI measurement to arrival delay, subtracted from timestamps
                                           // (uncalibrated: 0.5 ms = 9 deg of heading at 3000 rpm)
#define RSSI_CAL_MAX_SPREAD 0.05f          // max (max-min)/mean of accel rpm, and change between RSSI estimates, over the window

//----------END RSSI RPM SETTINGS----------


//----------RPM CORRECTION CURVE SETTINGS (3lb)----------

// corrected rpm = accel rpm * clamp(curve(accel rpm) * trim). See donut_rpm_curve.h for tuning steps.
// accel rpm correction used while no curve point is saved (CH10): boards without a measured value use 1
#ifndef RPM_CURVE_DEFAULT_FACTOR
    #define RPM_CURVE_DEFAULT_FACTOR 1.0
#endif
#define RPM_CORRECTION_MIN 0.5
#define RPM_CORRECTION_MAX 1.5
#define RPM_TRIM_RATE_PER_SEC 0.25          // left stick X trim speed at FULL stick; scales down with deflection (was 0.15)
                                            // (half stick ~0.03/s, since the stick is cubed)
#define RPM_TRIM_DEADZONE 0.02              // left stick X (after input_remapping, i.e. cubed) deadzone:
                                            // 0.02 = ~27% of the stick's half-travel
#define RPM_CURVE_MAX_POINTS 8
#define RPM_CURVE_MERGE_FRACTION 0.05f      // saving within 5% of an existing point's rpm updates that point
#define RPM_CURVE_MIN_SAVE_RPM 300          // ignore save presses below this accel rpm
#define RPM_CURVE_CLEAR_HOLD_MS 3000        // hold the save switch this long while killed to clear the curve
#define RPM_CURVE_PERSIST_DELAY_MS 2000     // killswitch must be on this long before writing to flash
#define RPM_CURVE_FLASH_OFFSET (1024 * 1024 - 4096) // one sector just below the run logger's region

//----------END RPM CORRECTION CURVE SETTINGS----------


//----------TRACTION CONTROL SETTINGS (3lb)----------

// Caps the melty base throttle during spin-up so the wheels don't burn out (donut_traction.h).
// While it can act, the left stick goes straight to the throttle (no THROTTLE_PC_P ramp).
// The transmitter's telemetry page (TELEMETRY_MOTOR2) shows the state as the drive mode decimal (x.0 off,
// x.1 uncalibrated, x.2 no ESC telemetry, x.3 watching, x.4 limiting).
#define TRACTION_CONTROL
#define TC_ENABLED_AT_BOOT true
// A momentary button that toggles traction control on/off for back-to-back comparisons. Off now
// that it works: CH9 is the tank button instead (TANK_BUTTON_CHANNEL).
// #define TC_TOGGLE_CHANNEL MOMENTARY_CH9

// Motor rpm (eRPM / MOTOR_POLE_PAIRS) per bot rpm when the wheels aren't slipping. 0 = not
// calibrated: everything is measured and logged, but the throttle is never limited. Calibrate
// from a log of a few gentle steady spins: dump_log.py --plot prints a suggested value.
// Ratio = contact radius (bot centre to where the tread touches the floor) / wheel radius.
// Too high a value hides real slip; too low reads slip that isn't there, and a slip target below that
// false slip makes traction control a speed governor: it keeps lowering the cap at any stick
// (board2_heading_fix_spin.csv: 2.50 set, 10% target, stick 77%, bot sank 2800 -> 2000 rpm).
// The contact point moves with wear, more than the diameter does:
//   worn set (third_spin.csv, 52.3 mm): 2.50 = contact at ~65 mm (2.61 steady at 61% = ~4.5% slip)
//   fresh set (board2_*_spin.csv, 51.5 mm, Dec 2026): 2.70 (10th percentile of two runs) = contact at
//     ~69.5 mm, ~9 mm outside the tread centre line (60.7 mm): new wheels ride on their outer edge,
//     which is where they wear. Expect the ratio to sink toward ~2.5 as a set wears in;
//     dump_log.py prints a suggested value after every run.
// With TC_RATIO_LEARN (below) this is only the starting value: the bot learns the ratio while
// spinning, saves it to flash, and keeps it between TC_RATIO_MIN and TC_RATIO_MAX.
#if defined(BOT) && BOT == BOT_1LB
    // 1lb bot: geometry only, not yet checked against a log. 45 mm wheels, 15 mm wide, inner faces
    // 70.5 mm apart = 85.5 mm between tread centres = 42.75 mm contact radius / 22.5 mm wheel radius
    // = 1.90 (inner edge 35 mm = 1.57, outer 50 mm = 2.23). Board 3 learnt 2.030 in its 2026-12-12 match
    // (contact ~45.7 mm, a little outside the tread centre), so that's the start.
    #define TC_WHEEL_DIAMETER_MM 45.0
    #define TC_MOTOR_RPM_PER_BOT_RPM (2.03 * 45.0 / TC_WHEEL_DIAMETER_MM)
    #define TC_RATIO_MIN 1.50
    #define TC_RATIO_MAX 2.35
#else
    #define TC_WHEEL_DIAMETER_MM 51.5
    #define TC_CONTACT_RADIUS_MM 69.5     // fresh wheels; ~65 once worn in (see above)
    #define TC_MOTOR_RPM_PER_BOT_RPM (TC_CONTACT_RADIUS_MM / (TC_WHEEL_DIAMETER_MM / 2.0))
    #define TC_RATIO_MIN 2.30
    #define TC_RATIO_MAX 2.95
#endif

// Learns the ratio on the bot instead of reflashing as the wheels wear: the same 10th percentile
// dump_log.py uses, of motor rpm / accel rpm while spinning steadily (accel rpm >= MIN_RPM, changing
// less than MAX_SLOPE, applied throttle >= MIN_THROTTLE), over windows of WINDOW samples taken every
// INTERVAL (~1 s of steady spinning each). Each window moves the ratio GAIN of the way to that
// window's value, at most MAX_UP / MAX_DOWN of the ratio: slow up, because pushing against a wall
// or opponent (wheels slipping, bot steady) looks like a higher ratio, and a ratio learnt too high
// hides slip. Replayed on the logs: from 2.50, 2.70 or 2.90 it settles at 2.69-2.70 on the fresh
// set in ~10 windows (the hand-picked value) and ~2.58 on the worn set (third_spin.csv).
// The learnt ratio is written to flash once the bot is killed, when it has moved by SAVE_CHANGE,
// and used from the next power-up. Starts from TC_MOTOR_RPM_PER_BOT_RPM if nothing is saved.
// Each spin's value is logged ('N' records); dump_log.py prints it.
#define TC_RATIO_LEARN
#define TC_RATIO_LEARN_MIN_RPM 800
#define TC_RATIO_LEARN_MAX_SLOPE 250        // rpm/s; spin-ups slip, slow-downs brake the wheels
#define TC_RATIO_LEARN_SLOW_TAU_US 250000   // slope = filtered accel rpm minus this slower filter of it
#define TC_RATIO_LEARN_MIN_THROTTLE 0.15
#define TC_RATIO_LEARN_INTERVAL_US 10000
#define TC_RATIO_LEARN_WINDOW 100
#define TC_RATIO_LEARN_PERCENTILE 0.10
#define TC_RATIO_LEARN_GAIN 0.3
#define TC_RATIO_LEARN_MAX_UP 0.01          // per window
#define TC_RATIO_LEARN_MAX_DOWN 0.03        // per window
#define TC_RATIO_SAVE_CHANGE 0.005
#define TC_RATIO_PERSIST_DELAY_MS 2000      // killswitch on this long before writing to flash
#define TC_RATIO_FLASH_OFFSET (RPM_CURVE_FLASH_OFFSET - 4096) // the sector below the rpm curve's

#define TC_TARGET_SLIP 0.30         // wheels allowed this much faster than the bot (0.30 = 30%). 0.15 was in
                                    // control but took 6.1 s to 2000 rpm; off (60-100% slip) hit 2000 in ~2.9 s
                                    // but went out of control (spinup_two/three.csv). Sweeping for the trade-off.
                                    // (Those were measured with the 2.50 ratio on worn wheels.)
// The S1 slider (CH12) sets the slip target live instead of TC_TARGET_SLIP: slider bottom =
// TC_SLIP_KNOB_MIN, top = TC_SLIP_KNOB_MAX. Shown on the telemetry page (TELEMETRY_MOTOR2) in the Curr field
// (30.0 = 30%, replacing the killswitch flag there) and logged ('S' records, tc_target column).
// Comment out to use the fixed TC_TARGET_SLIP.
#define TC_SLIP_KNOB
#define TC_SLIP_KNOB_MIN 0.05               // was 0.10-1.00: the top two thirds were far past what the
#define TC_SLIP_KNOB_MAX 0.35               // wheels grip at, so the useful part was a sliver at the bottom

#define TC_MIN_REF_RPM 300         // slip is measured against at least this rpm (no divide by ~0)
#define TC_ACCEL_TRUST_RPM 500      // accelerometer rpm below this is ignored (offset error / noise)
#define TC_LAUNCH_RPM_PER_S 1000    // launch ramp: how fast the bot can spin up on grip, up to TC_ACCEL_TRUST_RPM
                                    // (3000 ran far ahead of the bot: spinup_one.csv launch burnout)
#define TC_FILTER_TAU_US 15000      // low pass on both wheel and accel rpm (matched delays); 5 ms let
                                    // 10 ms wheel chatter through, which the cap can't follow anyway
#define TC_ACCEL_INTERVAL_US 2000   // traction control accelerometer rate (takes the latest 1 kHz background sample)
#define TC_MAX_ERPM_AGE_US 5000     // ESC eRPM older than this = no telemetry, stop limiting
// ESC start-up glitch: starting a motor from (nearly) stopped, the ESCs report nonsense eRPM for
// 10-20 ms (board1_grudge_match_tail.csv: 133 -> 10036 rpm and 293 -> 5972 on both motors at the same
// instant, bot standing still at 0 A; bench_wheels_up.csv 0 -> 65535). Traction control read that as
// 155% slip and dropped its cap to TC_MIN_CEILING. So while a motor reads below FROM_RPM, a reading
// more than JUMP_RPM above it only counts once readings have stayed that high for CONFIRM_US.
// Only near standstill: at speed, translation swings each motor +-1500 rpm per rotation for real.
#define TC_START_GLITCH_FROM_RPM 1000.0
#define TC_START_GLITCH_JUMP_RPM 1500.0
#define TC_START_GLITCH_CONFIRM_US 40000
#define TC_CUT_GAIN 20.0            // cap drop per second per unit of slip over target
#define TC_KP 0.5                   // extra immediate cap drop per unit of slip over target
#define TC_RECOVER_PER_S 1.5        // cap rise per second while under target slip
#define TC_MIN_CEILING 0.05         // never cap the throttle below this (0.10 still slipped ~20% at 500 rpm)
#define TC_LOG_INTERVAL_US 10000    // M/T/U/V log records at 100 Hz while in melty with throttle
                                    // (200 Hz cut the log buffer to ~21 s)

//----------END TRACTION CONTROL SETTINGS----------


//----------FLASH LOGGER SETTINGS----------

// Records RSSI samples + RPM estimates in RAM while the bot is live, saves the run to flash once
// the killswitch has been on for LOGGER_SAVE_DELAY_MS (LED goes solid while saving, a few seconds),
// and dumps it over USB serial later: d = dump the last run, p = the run before it, x = erase both,
// s = status, h = help. Saving only happens on the killswitch, so kill the bot and wait for the save
// before cutting power. The last two runs are kept (two flash slots, saved alternately), so a short
// re-arm after a match doesn't wipe the match (board1_grudge.csv did).
#define USE_FLASH_LOGGER

#define LOGGER_BUF_BYTES (384 * 1024)      // RAM ring buffer, 8 bytes/record: the last ~37 s of a run in melty
                                           // with traction control (link stats packed two per record)
#define LOGGER_SUMMARY_BYTES (72 * 1024)   // second RAM ring: one 32-byte summary every LOGGER_SUMMARY_INTERVAL_US
                                           // (rpm, throttle, motors, currents, link, TC), the last ~230 s of a run
#define LOGGER_SUMMARY_INTERVAL_US 100000  // 10 Hz
#define LOGGER_FLASH_OFFSET (1024 * 1024)  // log region starts 1MB into flash (firmware is ~150KB); two slots of
                                           // ~460KB end below 2MB, so it fits any flash chip >= 2MB
#define LOGGER_SAVE_DELAY_MS 2000          // killswitch must be on this long before saving
#define LOGGER_STATUS_INTERVAL_US 10000    // throttle + accel RPM record rate (100 Hz)
#define LOGGER_PROFILE_INTERVAL_US 100000   // 'Q' loop profile records (LOOP_PROFILE): each part's worst pass per 100 ms
#define LOGGER_RSSI_RPM_INTERVAL_US 50000  // RSSI RPM estimate record rate (20 Hz)

//----------END FLASH LOGGER SETTINGS----------


//----------MOTOR SETTINGS----------

// ESC pins are connected as follows:
// MOTOR1_PIN was 2, MOTOR2_PIN was 3

// #define FLASHING_MOTORS 

#define MOTOR1_PIN 2 
#define MOTOR2_PIN 3

#define MOTOR1_PIO pio0
#define MOTOR2_PIO pio1

#define DSHOT_SPEED 600 // could be 150, 300, 450, 600 + some more

// motor magnet count / 2, converts the ESC's bidirectional DShot eRPM to motor shaft RPM.
// CHECK THIS against the motor spec: 7 is the usual 14-magnet (12N14P) outrunner.
#define MOTOR_POLE_PAIRS 7

// after boot, only zero throttle is sent for this long so the ESCs arm; the bot can't go live
// until it's over. Never block the main loop for this: a blocked loop doesn't read the killswitch.
#define MOTOR_ESC_ARM_HOLD_MS 3000

// after a flash write (log save, curve save) or another blocking operation, ignore all input this
// long, then require a healthy receiver (no failsafe, RC frames under INPUT_LOCKOUT_MAX_FRAME_AGE_US
// old) for INPUT_LOCKOUT_RX_HEALTHY_MS continuously, and the killswitch seen killed, before the bot
// can go live again
#define INPUT_LOCKOUT_MS 2000
#define INPUT_LOCKOUT_RX_HEALTHY_MS 1000
#define INPUT_LOCKOUT_MAX_FRAME_AGE_US 20000

#define DRIVE_MODE_MELTY 1
#define DRIVE_MODE_TANK 2

//----------END MOTOR SETTINGS----------
                  

//----------TELEMETRY SETTINGS----------

#define SHOULD_SEND_TELEMETRY_TO_TRANSMITTER

// #define OUTPUT_DIAGNOSTICS

// #define TIME_SINCE_BOOT_DIAGNOSTICS
#define ACCEL_DIAGNOSTICS
// #define RSSI_RPM_DIAGNOSTICS

// Link stats / RSSI debugging over USB serial. These print on their own schedule, so leave
// OUTPUT_DIAGNOSTICS off while using them (it prints every loop and would skew the timing).
// RSSI_LINK_DIAGNOSTICS: one "LINK ..." summary line per second (rates, gaps, RSSI, loop time)
// RSSI_RAW_DUMP: every link stats sample as "R,<timestamp_us>,<rssi>,<lq>" CSV lines
 #define RSSI_LINK_DIAGNOSTICS
// #define RSSI_RAW_DUMP

// one "ESC ..." line per second: bidirectional DShot eRPM/RPM and reply error counts per motor
// #define ESC_TELEMETRY_DIAGNOSTICS

// one "ACCEL REST ..." line per second while the bot is not live (killed/failsafed): whether the
// ~330 rpm the accelerometers read at standstill is a leftover sensor offset or noise. Bench only:
// it reads the accelerometers at 500 Hz while killed, which the bot otherwise doesn't do.
#define ACCEL_REST_DIAGNOSTICS

// Main loop profiling (donut_profile.h): times each part of the loop and logs each part's worst pass
// every LOGGER_PROFILE_INTERVAL_US as 'Q' records. LOOP_PROFILE_DIAGNOSTICS also prints one "LOOP"
// line per second over USB (worst/mean us per part).
#define LOOP_PROFILE
// #define LOOP_PROFILE_DIAGNOSTICS
// #define FULL_CONTROLLER_DIAGNOSTICS
// #define OTHER_DIAGNOSTICS

#define TELEMETRY_MOTOR1 0
#define TELEMETRY_MOTOR2 1
#define TELEMETRY_MAIN 2
// The page sent to the transmitter. Switch C (CH8) picked it, but now selects the motors
// (MOTOR_SELECT_CHANNEL). TELEMETRY_MOTOR2 = the old middle page: Volt = drive mode . traction control
// state, Curr = slip target, Capa = max rpm, Fuel = motors selected (3 both, 1 or 2 = only that one).
// Define TELEMETRY_PAGE_CHANNEL (a 3-position switch) to switch pages again: high = MOTOR1 (RSSI
// page), middle = MOTOR2, low = MAIN.
#define TELEMETRY_PAGE TELEMETRY_MOTOR2
// #define TELEMETRY_PAGE_CHANNEL CHANNEL_11

//----------END TELEMETRY SETTINGS----------


//----------MISC----------

// Core 1 output timing (donut_core1.h). Core 0 publishes the motor plan every main loop pass
// (worst passes so far ~2 ms); if none arrives for this long, core 1 cuts the motors itself.
#define CORE1_PLAN_TIMEOUT_US 20000
// core 0 stops feeding the watchdog if core 1's loop hasn't run for this long
#define CORE1_HEARTBEAT_TIMEOUT_US 50000

#define WATCH_DOG_TIMEOUT_MS 500 // changed to prevent 200 microsecond delay from having any chance of triggering watchdog

//----------END MISC----------


#endif