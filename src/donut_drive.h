#ifndef DONUT_DRIVE_H
#define DONUT_DRIVE_H

#include "donut_config.h"

// -1..0 -> 999..0 and 0..1 -> 1001..2000 (3D mode DShot throttle command, 0 = stopped)
uint16_t percentThrottleToThrottleCommand(double percent_throttle);

void drive_update_bot_state(bot_state_t* bot_state, pc_state_t* throttle_pdc_state, double left_y_percent, double left_x_percent, double right_y_percent, double right_x_percent, double (*get_rpm)(double, double));

#endif