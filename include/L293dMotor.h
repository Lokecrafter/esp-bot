#pragma once
#include "driver/gpio.h"
#include "driver/mcpwm_cmpr.h"
#include "driver/mcpwm_gen.h"
#include "driver/mcpwm_oper.h"
#include "driver/mcpwm_prelude.h"
#include "esp_check.h"
#include "esp_err.h"
#include <cmath>

struct L293dPwmConfig {
    gpio_num_t en_pin;
    gpio_num_t in1_pin;
    gpio_num_t in2_pin;
    uint32_t pwm_freq_hz = 20000; // Helt ok för L293D; undvik hörbart tjut
};

class L293dMotor {
public:
    esp_err_t init(const L293dPwmConfig &cfg) {
        cfg_ = cfg;

        gpio_config_t io_cfg = {};
        io_cfg.pin_bit_mask = (1ULL << cfg_.in1_pin) | (1ULL << cfg_.in2_pin);
        io_cfg.mode = GPIO_MODE_OUTPUT;
        io_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        io_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_cfg.intr_type = GPIO_INTR_DISABLE;
        ESP_RETURN_ON_ERROR(gpio_config(&io_cfg), "L293D", "gpio_config failed");

        mcpwm_timer_config_t timer_cfg = {};
        timer_cfg.group_id = 0;
        timer_cfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
        timer_cfg.resolution_hz = 1000000; // 1 MHz tick -> 50 ticks vid 20 kHz
        timer_cfg.period_ticks = timer_cfg.resolution_hz / cfg_.pwm_freq_hz;
        timer_cfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
        ESP_RETURN_ON_ERROR(mcpwm_new_timer(&timer_cfg, &timer_), "L293D", "new_timer failed");

        mcpwm_operator_config_t oper_cfg = {};
        oper_cfg.group_id = 0;
        ESP_RETURN_ON_ERROR(mcpwm_new_operator(&oper_cfg, &oper_), "L293D", "new_operator failed");
        ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(oper_, timer_), "L293D", "connect_timer failed");

        mcpwm_comparator_config_t cmpr_cfg = {};
        cmpr_cfg.flags.update_cmp_on_tez = true;
        ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper_, &cmpr_cfg, &cmpr_), "L293D", "new_comparator failed");

        mcpwm_generator_config_t gen_cfg = {};
        gen_cfg.gen_gpio_num = cfg_.en_pin;
        ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper_, &gen_cfg, &gen_), "L293D", "new_generator failed");

        mcpwm_gen_timer_event_action_t timer_action = {};
        timer_action.direction = MCPWM_TIMER_DIRECTION_UP;
        timer_action.event = MCPWM_TIMER_EVENT_EMPTY;
        timer_action.action = MCPWM_GEN_ACTION_HIGH;
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_timer_event(gen_, timer_action),
            "L293D", "set_action empty failed");

        mcpwm_gen_compare_event_action_t cmp_action = {};
        cmp_action.direction = MCPWM_TIMER_DIRECTION_UP;
        cmp_action.comparator = cmpr_;
        cmp_action.action = MCPWM_GEN_ACTION_LOW;
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_compare_event(gen_, cmp_action),
            "L293D", "set_action cmp failed");

        period_ticks_ = timer_cfg.period_ticks;
        ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_, 0), "L293D", "set_cmp failed");
        ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer_), "L293D", "timer_enable failed");
        ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(timer_, MCPWM_TIMER_START_NO_STOP), "L293D", "timer_start failed");

        return set_speed(0.0f);
    }

    // duty i [-1.0f, 1.0f]
    esp_err_t set_speed(float duty) {
        if (duty > 1.0f) duty = 1.0f;
        if (duty < -1.0f) duty = -1.0f;

        if (std::fabs(duty) < 1e-4f) {
            gpio_set_level(cfg_.in1_pin, 0);
            gpio_set_level(cfg_.in2_pin, 0);
            return mcpwm_comparator_set_compare_value(cmpr_, 0);
        }

        const bool forward = duty > 0.0f;
        gpio_set_level(cfg_.in1_pin, forward ? 1 : 0);
        gpio_set_level(cfg_.in2_pin, forward ? 0 : 1);

        const uint32_t cmp = static_cast<uint32_t>(std::fabs(duty) * static_cast<float>(period_ticks_));
        return mcpwm_comparator_set_compare_value(cmpr_, cmp);
    }

private:
    L293dPwmConfig cfg_{};
    mcpwm_timer_handle_t timer_ = nullptr;
    mcpwm_oper_handle_t oper_ = nullptr;
    mcpwm_cmpr_handle_t cmpr_ = nullptr;
    mcpwm_gen_handle_t gen_ = nullptr;
    uint32_t period_ticks_ = 0;
};