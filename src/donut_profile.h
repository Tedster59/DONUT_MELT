#ifndef DONUT_PROFILE_H
#define DONUT_PROFILE_H

#include "donut_config.h"

// Main loop profiling (LOOP_PROFILE in donut_config.h).
//
// In melty the heading LED and the translation push are switched by the main loop, so every edge
// lands up to one loop pass late (1 ms = 12 deg at 2000 rpm). This times each part of the loop to
// see where a pass goes before splitting the timing-critical outputs onto core 1.
//
// Sections are timed inclusively and can nest (ACCEL runs inside DRIVE and TRACTION). DSHOT_IRQ is
// the motor timer interrupt, which can land inside any section and lengthen it.
//
//   LOOP_PROFILE_DIAGNOSTICS: one "LOOP" line per second over USB, worst and mean us per section
//   run log: 'Q' records every LOGGER_PROFILE_INTERVAL_US, each section's worst pass in that window
//            (dump_log.py prints a summary per rpm band)

typedef enum {
    PROF_LOOP,       // one whole main loop pass
    PROF_RECEIVER,   // receiver_update: CRSF parsing and callbacks
    PROF_DRIVE,      // when_failsafe_on / when_failsafe_off: drive and melty timing
    PROF_ACCEL,      // accel_service_update: collect/start background reads (was a blocking read of both)
    PROF_TRACTION,   // traction_limit_throttle (inside DRIVE)
    PROF_RSSI_RPM,   // rssi_rpm_update
    PROF_HEADING,    // rssi_heading_update
    PROF_BATTERY,    // battery_update
    PROF_LOGGER,     // logger_update
    PROF_TELEMETRY,  // telemetry to the transmitter and USB diagnostics
    PROF_RPM_CURVE,  // rpm_curve_update and traction_update_switch
    PROF_DSHOT_IRQ,  // core 1: eRPM decode and both motor frames (was the DShot timer interrupt on core 0)
    PROF_CORE1,      // one core 1 loop pass (LED + plan check; includes DSHOT_IRQ when a frame is due)
    PROF_COUNT
} prof_section_t;

#ifdef LOOP_PROFILE
    #define PROF_START(id) uint32_t _prof_start_##id = time_us_32()
    #define PROF_STOP(id) profile_add(id, time_us_32() - _prof_start_##id)

    void profile_add(prof_section_t id, uint32_t us);

    // worst time of a section since the last call for it, -1 if it didn't run (for the logger)
    int32_t profile_take_window_max(prof_section_t id);

    // prints the LOOP line once per second (call every main loop)
    void profile_output_diagnostics(void);
#else
    #define PROF_START(id)
    #define PROF_STOP(id)
#endif

#endif
