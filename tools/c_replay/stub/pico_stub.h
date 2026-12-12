// Just enough of the Pico SDK, CRSF and accelerometer headers to compile firmware files on a PC.
// Only types and the clock: nothing here talks to hardware.
#ifndef PICO_STUB_H
#define PICO_STUB_H
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

typedef unsigned int uint;
typedef struct uart_inst uart_inst_t;
typedef struct i2c_inst i2c_inst_t;
typedef struct pio_hw *PIO;

uint64_t time_us_64(void); // the replay's simulated clock (replay.c)
#endif
