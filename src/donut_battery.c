#include "donut_battery.h"

#ifndef BATTERY_WARN_V
    #define BATTERY_WARN_V 0 // no threshold configured: never low
#endif
#ifndef BATTERY_WARN_HYST_V
    #define BATTERY_WARN_HYST_V 0.3
#endif
#ifndef BATTERY_CELLS
    #define BATTERY_CELLS 1 // not configured: battery_cell_voltage() is the pack voltage
#endif
#ifndef BATTERY_FILTER_TAU_US
    #define BATTERY_FILTER_TAU_US 3000000
#endif
#define BATTERY_STALE_US 3000000u       // an ESC voltage older than this is ignored
#define BATTERY_UPDATE_US 50000         // 20 Hz, so the sag and current peak of a spin-up show in the log
#define BATTERY_LOG_INTERVAL_US 50000   // 'E' and 'I' log records at 20 Hz

static float _raw = 0;
static float _filtered = 0;
static bool _have = false;
static bool _low = false;
static int _temp_c = -1;
static int _current_a[2] = { -1, -1 };
static float _peak_current_a = 0;
static float _min_voltage = 0;

void battery_update(void) {
    static uint64_t last_us = 0;
    static uint64_t last_log_us = 0;
    uint64_t now = time_us_64();
    if (now - last_us < BATTERY_UPDATE_US) {
        return;
    }
    float dt_us = last_us == 0 ? 0 : (float)(now - last_us);
    last_us = now;

    float sum = 0;
    int n = 0;
    int temp = -1;
    int current_sum = -1;
    for (uint8_t m = 1; m <= 2; m++) {
        motor_telemetry_t t;
        motor_get_telemetry(m, &t);
        if (t.voltage_age_us < BATTERY_STALE_US && t.voltage_v > 0) {
            sum += t.voltage_v;
            n++;
        }
        if (t.temperature_age_us < BATTERY_STALE_US && (int)t.temperature_c > temp) {
            temp = (int)t.temperature_c;
        }
        #ifdef ESC_NO_CURRENT_SENSOR
            _current_a[m - 1] = -1; // the ESCs send a current frame, but it's meaningless (config)
        #else
            _current_a[m - 1] = t.current_age_us < BATTERY_STALE_US ? (int)(t.current_a + 0.5f) : -1;
        #endif
        if (_current_a[m - 1] >= 0) {
            current_sum = (current_sum < 0 ? 0 : current_sum) + _current_a[m - 1];
        }
    }
    _temp_c = temp;
    if (current_sum > _peak_current_a) {
        _peak_current_a = current_sum;
    }

    #ifdef USE_FLASH_LOGGER
        bool log_now = now - last_log_us >= BATTERY_LOG_INTERVAL_US;
        if (log_now && current_sum >= 0) {
            // a = motor 1 ESC current, b = motor 2 ESC current (A; 255 / 65535 = none)
            logger_log_record('I', _current_a[0] < 0 ? 255 : (uint8_t)(_current_a[0] > 254 ? 254 : _current_a[0]),
                              _current_a[1] < 0 ? 65535 : (uint16_t)_current_a[1]);
        }
    #endif

    if (n == 0) {
        #ifdef USE_FLASH_LOGGER
            if (log_now) {
                last_log_us = now;
            }
        #endif
        return; // keep the last values; battery_has_voltage() stays as it was
    }
    _raw = sum / n;
    if (!_have || _raw < _min_voltage) {
        _min_voltage = _raw;
    }
    if (!_have) {
        _filtered = _raw; // start from the first reading, not from 0
        _have = true;
    } else {
        _filtered += (_raw - _filtered) * fminf(dt_us / (BATTERY_FILTER_TAU_US + dt_us), 1.0f);
    }

    if (_filtered < BATTERY_WARN_V) {
        _low = true;
    } else if (_filtered > BATTERY_WARN_V + BATTERY_WARN_HYST_V) {
        _low = false;
    }

    #ifdef USE_FLASH_LOGGER
        if (log_now) {
            last_log_us = now;
            // a = hotter ESC temperature (255 = none), b = raw battery voltage * 100
            logger_log_record('E', temp < 0 ? 255 : (uint8_t)(temp > 254 ? 254 : temp),
                              (uint16_t)fminf(_raw * 100.0f + 0.5f, 65535.0f));
        }
    #else
        (void)last_log_us;
    #endif
}

bool battery_has_voltage(void) {
    return _have;
}

float battery_cell_voltage(void) {
    return battery_voltage() / BATTERY_CELLS;
}

float battery_voltage(void) {
    return _have ? _filtered : 0;
}

float battery_voltage_raw(void) {
    return _have ? _raw : 0;
}

bool battery_low(void) {
    return _low;
}

int battery_esc_temperature_c(void) {
    return _temp_c;
}

int battery_esc_current_a(uint8_t motor) {
    return motor >= 1 && motor <= 2 ? _current_a[motor - 1] : -1;
}

float battery_peak_current_a(void) {
    return _peak_current_a;
}

float battery_min_voltage(void) {
    return _have ? _min_voltage : 0;
}
