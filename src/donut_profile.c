#include "donut_profile.h"

#ifdef LOOP_PROFILE

#include <stdio.h>

static const char* const NAMES[PROF_COUNT] = {
    "loop", "rx", "drive", "accel", "tc", "rssi", "head", "batt", "log", "telem", "curve", "dshot", "core1",
};

typedef struct {
    uint32_t print_max;  // since the last LOOP line
    uint32_t print_sum;
    uint32_t print_count;
    uint32_t window_max; // since the last logger take
    bool window_ran;
} prof_stats_t;

// written from the main loop and (DSHOT_IRQ only) the timer interrupt; a torn update only costs one
// sample in a diagnostic
static volatile prof_stats_t stats[PROF_COUNT];
static uint64_t last_print_us = 0;

// in RAM: core 1 calls this on every loop pass (see donut_core1.c)
void __not_in_flash_func(profile_add)(prof_section_t id, uint32_t us) {
    volatile prof_stats_t* s = &stats[id];
    if (us > s->print_max) s->print_max = us;
    s->print_sum += us;
    s->print_count++;
    if (!s->window_ran || us > s->window_max) s->window_max = us;
    s->window_ran = true;
}

int32_t profile_take_window_max(prof_section_t id) {
    volatile prof_stats_t* s = &stats[id];
    if (!s->window_ran) {
        return -1;
    }
    int32_t m = (int32_t)s->window_max;
    s->window_ran = false;
    s->window_max = 0;
    return m;
}

void profile_output_diagnostics(void) {
    #ifdef LOOP_PROFILE_DIAGNOSTICS
        uint64_t now = time_us_64();
        if (now - last_print_us < 1000000) {
            return;
        }
        last_print_us = now;
        // passes per second, then worst/mean us per section that ran
        printf("LOOP %lu/s:", (unsigned long)stats[PROF_LOOP].print_count);
        for (int i = 0; i < PROF_COUNT; i++) {
            volatile prof_stats_t* s = &stats[i];
            if (s->print_count == 0) {
                continue;
            }
            printf(" %s %lu/%lu", NAMES[i], (unsigned long)s->print_max,
                (unsigned long)(s->print_sum / s->print_count));
            s->print_max = 0;
            s->print_sum = 0;
            s->print_count = 0;
        }
        printf("\n");
    #endif
}

#endif
