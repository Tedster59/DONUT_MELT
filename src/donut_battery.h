#ifndef DONUT_BATTERY_H
#define DONUT_BATTERY_H

#include "donut_config.h"

// Battery voltage from the ESCs' Extended DShot Telemetry (motor_driver enables it while the motors
// are stopped). Warning only: nothing here changes how the bot drives.
//
//   raw      = mean of the ESCs that reported a voltage in the last BATTERY_STALE_US
//   filtered = raw low-passed with BATTERY_FILTER_TAU_US, so the sag during a spin-up or a hit
//              doesn't read as a flat pack
//   low      = filtered below BATTERY_WARN_V; clears above BATTERY_WARN_V + BATTERY_WARN_HYST_V
//
// The voltage PER CELL (filtered / BATTERY_CELLS) goes to the transmitter as its own sensor (a
// CRSF vario frame: shows as "VSpd" in m/s with two decimals, so 3.85 = 3.85 V/cell; rename it and
// set an alarm on it in the radio). Per cell so one radio model and one alarm work for the 6S and
// 4S bots. The pack voltage goes into the log as 'E' records with the hotter ESC's temperature,
// at 20 Hz. Each ESC's current goes into 'I' records next to them, rounded to 1 A (ESCs without a
// current sensor send none, or 0).

void battery_update(void);
bool battery_has_voltage(void);     // false until an ESC has reported one (no EDT support, ESCs off)
float battery_voltage(void);        // filtered, volts (0 when none)
float battery_cell_voltage(void);   // battery_voltage() / BATTERY_CELLS (the transmitter sensor)
float battery_voltage_raw(void);    // latest mean of the ESCs, volts (0 when none)
bool battery_low(void);
int battery_esc_temperature_c(void); // hotter of the two ESCs, -1 when none
int battery_esc_current_a(uint8_t motor); // one ESC's current (motor 1 or 2), A, -1 when none
float battery_peak_current_a(void);  // highest total of the two ESC currents since boot, A
float battery_min_voltage(void);     // lowest unfiltered battery voltage since boot (0 when none)

#endif
