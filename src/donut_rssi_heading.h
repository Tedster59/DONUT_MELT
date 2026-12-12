#ifndef DONUT_RSSI_HEADING_H
#define DONUT_RSSI_HEADING_H

#include "donut_config.h"

// Phase-locked heading from the RSSI pattern (RSSI_HEADING).
//
// The bot's antenna gives the uplink RSSI a fixed pattern over each rotation: strongest and weakest
// at the same bot angles relative to the transmitter. Timing the heading from rpm alone integrates
// any rpm error into a heading that keeps rotating (1% at 2000 rpm = one turn every 3 s). This
// tracks the rotation ANGLE instead:
//
//   angle(t) = model phase(t) - shift          [turns]
//
// The model phase sums up the raw accel rpm times a scale factor at every reading, so speed changes
// (translation, spin-up) are followed at once. Every RSSI_HEADING_UPDATE_US the last
// RSSI_HEADING_WINDOW_US of RSSI samples are matched to a learned template of the pattern at every
// possible shift. The matches add up into a belief over the shifts, which spreads a little per update
// (speed errors), and the heading follows the likeliest one. A few windows that happen to match half a
// turn away therefore don't turn the heading; it only jumps once the evidence for the other angle
// outweighs all of the evidence so far (RSSI_HEADING_BELIEF_CAP). It used to follow any 3 good matches
// in a row, which gave the 180 degree jumps in board2_1lb_match.csv.
//
// The pattern also looks different from place to place in the arena, so it can fit better at another
// angle while the bot only translates. A jump is therefore only allowed shortly after a hit (a sudden
// speed change); otherwise the heading stays with the accelerometers and the pattern is relearned
// (board2_1lb_match2.csv). Only a mismatch that outlasts RSSI_HEADING_AWAY_UPDATES still moves it.
//
// "Forward" = the pattern frame plus an offset per spin direction. The right stick X moves that
// offset (same feel as the rpm-based trim). The first time it locks in a direction the offset is
// set so the heading doesn't jump from where the rpm-based timing had it.
//
// It only takes over while locked and hands back to the rpm timing otherwise. How well it does on a
// log: tools/c_replay/heading_score.py.

#define RSSI_HEADING_IDLE 0       // no usable RSSI rpm to start from
#define RSSI_HEADING_ACQUIRING 1  // tracking, not trusted yet
#define RSSI_HEADING_LOCKED 2     // trusted (drives the heading with RSSI_HEADING_DRIVE)
#define RSSI_HEADING_HOLDING 3    // lost the lock less than RSSI_HEADING_HOLD_US ago: still drives the
                                  // heading on the model (accel speed x the RSSI-learned scale) while
                                  // the RSSI doesn't fit the pattern (bouncing, tilting)

void rssi_heading_init(bot_state_t* user_bot_state);

// one RSSI sample (called from the link stats callback, same timestamps as rssi_rpm_add_sample)
void rssi_heading_add_sample(uint64_t timestamp_us, uint8_t rssi);

// call every main loop; does a bounded slice of work per call
void rssi_heading_update(void);

// For handle_spin. When locked (and RSSI_HEADING_DRIVE is defined) fills the rotation period and
// how far into the current rotation the bot is, like the rpm-based timing, and returns true.
// rpm_timing_fraction = where the rpm-based timing has the bot (0..1), used once per direction so
// taking over doesn't jump the heading. right_x_percent trims the heading like it trims the rpm.
bool rssi_heading_timing(uint64_t now_us, double right_x_percent, double rpm_timing_fraction,
                         double* us_per_rotation, double* elapsed_us);

uint8_t rssi_heading_state(void);
double rssi_heading_rpm(void);

#endif
