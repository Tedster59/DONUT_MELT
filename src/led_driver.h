#ifndef LED_DRIVER_H
#define LED_DRIVER_H

#include "donut_config.h"
#include "hardware/gpio.h"

void led_init(uint8_t pin, uint8_t pin2);

void led_set_and_update_state(uint8_t state);

// Core 1 (heading LED while spinning): sets both LED pins without touching the blink state the
// functions here keep for core 0. GPIO set/clear is atomic, so both cores can write the pins.
void led_put(uint8_t state);

void led_time_blink(uint32_t millis);

void led_repeat_blink(uint8_t repeats);

#endif