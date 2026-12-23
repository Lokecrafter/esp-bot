# pragma once
# ifndef MOTOR_H
# define MOTOR_H




#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_err.h"
#include <cstdint>

enum class MotorBrakeMode {
    Coast,  // Frirullning (båda låga)
    Brake,  // Kortslutningsbroms (båda höga, om H-bryggan stödjer det)
};

struct MotorConfig {
    gpio_num_t pin_a;
    gpio_num_t pin_b;
    int group_id = 0;
    uint32_t resolution_hz = 10000000; // 10 MHz -> 100 ns upplösning
    uint32_t pwm_freq_hz = 20000;      // 20 kHz (utanför hörbart område)
};

class Motor {
public:
    esp_err_t init(const MotorConfig& cfg);
    esp_err_t set_speed(float duty); // -1.0f till +1.0f
    esp_err_t stop(MotorBrakeMode mode = MotorBrakeMode::Coast);

private:
    uint32_t period_ticks_ = 0;
    mcpwm_timer_handle_t timer_ = nullptr;
    mcpwm_oper_handle_t oper_ = nullptr;
    mcpwm_cmpr_handle_t cmpr_a_ = nullptr;
    mcpwm_cmpr_handle_t cmpr_b_ = nullptr;
    mcpwm_gen_handle_t gen_a_ = nullptr;
    mcpwm_gen_handle_t gen_b_ = nullptr;
};








# endif // MOTOR_H