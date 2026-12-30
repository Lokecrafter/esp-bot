#pragma once

#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>

struct Mat2x2 {
    float m00, m01;
    float m10, m11;

    // Writes into the provided C-string buffer and returns it for immediate logging
    const char* toCString(char* buf, size_t len, int precision = 3) const {
        snprintf(buf, len, "[%.*f, %.*f]\n[%.*f, %.*f]",
                 precision, m00, precision, m01,
                 precision, m10, precision, m11);
        return buf;
    }
};

struct Vec2 {
    float x, y;

    const char* toCString(char* buf, size_t len, int precision = 3) const {
        snprintf(buf, len, "[%.*f, %.*f]",
                 precision, x, precision, y);
        return buf;
    }
};

inline Vec2 MV_multiply(const Mat2x2& A, const Vec2& v) {
    return {
        A.m00 * v.x + A.m01 * v.y,
        A.m10 * v.x + A.m11 * v.y
    };
}
inline Mat2x2 MM_multiply(const Mat2x2& A, const Mat2x2& B) {
    return {
        A.m00*B.m00 + A.m01*B.m10, A.m00*B.m01 + A.m01*B.m11,
        A.m10*B.m00 + A.m11*B.m10, A.m10*B.m01 + A.m11*B.m11
    };
}
inline Mat2x2 MM_add(const Mat2x2& A, const Mat2x2& B) {
    return {
        A.m00+B.m00, B.m01+A.m01,
        A.m10+B.m10, B.m11+A.m11
    };
}
inline Mat2x2 M_transpose(const Mat2x2& A) {
    return {
        A.m00, A.m10,
        A.m01, A.m11
    };
}

class Encoder {
private:
    pcnt_unit_handle_t pcnt_unit;
    pcnt_channel_handle_t pcnt_chan_a;
    pcnt_channel_handle_t pcnt_chan_b;
    uint16_t counts_per_rev;
    bool use_kalman;
    Vec2 x;
    Mat2x2 P;

    int64_t total_counts = 0;
    int16_t prev_raw_count = 0;
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

    void kalman_filer_task();

    static void kalman_filter_task_entry(void* pvParameters) {
        auto* self = static_cast<Encoder*>(pvParameters);
        self->kalman_filer_task();
    }

public:
    Encoder(gpio_num_t pin_a, gpio_num_t pin_b, uint32_t counts_per_rev, bool use_kalman_filter);
    ~Encoder();

    int64_t get_count();
    void clear_count() IRAM_ATTR; // Vi lägger till denna så externa klasser kan nollställa!
    float get_total_angle_rad();
    float get_angle_rad();
    float get_angle_deg();
};