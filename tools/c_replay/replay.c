// Runs the firmware's own RSSI rpm and heading code (src/donut_rssi_rpm.c, src/donut_rssi_heading.c)
// on a dumped log. Built and started by replay.py. Reads the log on stdin as "kind t_us a b" lines in
// time order (R: rssi; A: raw accel rpm; C: corrected accel rpm, correction factor; T: traction
// control's fast corrected accel rpm) and prints one
// line per tracker update: t_us state tracker_rpm quality err_deg rssi_valid rssi_rpm
// heading (how far into the rotation the bot is steered by, 0..1, -1 = not steering).
#include <stdarg.h>
#include "donut_config.h"

#define PASS_US 100           // simulated main loop pass (the bot averages 60-100 us)
#define NOT_LIVE_US 100000    // no accel records for this long = not live, the firmware zeroes the rpm

static uint64_t sim_us = 0;
static bot_state_t bot;
static bool clockwise = false;
static double fast_rpm = 0;   // latest fast accel rpm (T records)
static uint64_t fast_us = 0;
static int h_state = 0;
static double h_rpm = 0;

// ---------- what the firmware files need from the rest of the bot ----------
uint64_t time_us_64(void) { return sim_us; }
uint8_t donut_should_spin_clockwise(void) { return clockwise; }
double get_rpm_2accel(double x, double cm) { (void)x; (void)cm; return bot.accel_rpm_corrected; }

// the log has the fast reading only while traction control runs; the smoothed rpm stands in otherwise
double accel_read_raw_rpm_2accel(void) {
    bool fresh = fast_us != 0 && sim_us - fast_us < 30000;
    return fresh ? fast_rpm / bot.rpm_correction : bot.rpm;
}

void logger_log_record(char kind, uint8_t a, uint16_t b) {
    if (kind == 'H') {
        h_state = a;
        h_rpm = b / 10.0;
    } else if (kind == 'J') {
        double rpm = 0, slope = 0;
        bool valid = rssi_rpm_current(&rpm, &slope);
        double period, elapsed;
        bool steering = rssi_heading_timing(sim_us, 0, 0, &period, &elapsed);
        printf("%llu %d %.1f %.2f %.1f %d %.0f %.4f\n", (unsigned long long)sim_us, h_state, h_rpm, a / 100.0,
               ((int)b - 32768) / 10.0, valid, rpm, steering ? elapsed / period : -1.0);
    }
}

static void run_until(uint64_t t_us, uint64_t last_accel_us) {
    for (; sim_us + PASS_US <= t_us; ) {
        sim_us += PASS_US;
        if (sim_us - last_accel_us > NOT_LIVE_US) {
            bot.rpm = 0; // when_failsafe_on()
            bot.accel_rpm_corrected = 0;
        }
        rssi_rpm_update();
        rssi_heading_update();
    }
}

int main(int argc, char** argv) {
    clockwise = argc > 1 && argv[1][0] == 'c';
    uint64_t shift_us = argc > 2 ? strtoull(argv[2], NULL, 10) : 0; // moves the 50 ms update ticks
    bot.rpm_correction = 1;
    rssi_rpm_init(&bot);
    rssi_heading_init(&bot);

    char kind;
    unsigned long long t;
    double a, b;
    uint64_t last_accel_us = 0;
    while (scanf(" %c %llu %lf %lf", &kind, &t, &a, &b) == 4) {
        if (sim_us == 0) {
            sim_us = t - 1 - shift_us;
        }
        run_until(t, last_accel_us);
        if (kind == 'R') {
            rssi_rpm_add_sample(t, (uint8_t)a);
            rssi_heading_add_sample(t, (uint8_t)a);
        } else if (kind == 'A') {
            bot.rpm = (uint32_t)a;
            last_accel_us = t;
        } else if (kind == 'T') {
            fast_rpm = a;
            fast_us = t;
        } else if (kind == 'C') {
            bot.accel_rpm_corrected = (uint32_t)a;
            bot.rpm_correction = (float)b;
        }
    }
    return 0;
}
