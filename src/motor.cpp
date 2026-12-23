#include "motor.h"
#include "pin_defs.h"
#include "esp_check.h"

#include <algorithm>
#include <cmath>

esp_err_t Motor::init(const MotorConfig& cfg) {
    period_ticks_ = cfg.resolution_hz / cfg.pwm_freq_hz;

    mcpwm_timer_config_t timer_cfg = {};
    timer_cfg.group_id = cfg.group_id;
    timer_cfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
    timer_cfg.resolution_hz = cfg.resolution_hz;
    timer_cfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
    timer_cfg.period_ticks = period_ticks_;
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&timer_cfg, &timer_), "MCPWM", "timer");

    mcpwm_operator_config_t oper_cfg = {};
    oper_cfg.group_id = cfg.group_id;
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&oper_cfg, &oper_), "MCPWM", "oper");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(oper_, timer_), "MCPWM", "connect");

    mcpwm_comparator_config_t cmpr_cfg = {};
    cmpr_cfg.flags.update_cmp_on_tez = true;
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper_, &cmpr_cfg, &cmpr_a_), "MCPWM", "cmpr_a");
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper_, &cmpr_cfg, &cmpr_b_), "MCPWM", "cmpr_b");

    mcpwm_generator_config_t gen_a_cfg = {};
    gen_a_cfg.gen_gpio_num = cfg.pin_a;
    mcpwm_generator_config_t gen_b_cfg = {};
    gen_b_cfg.gen_gpio_num = cfg.pin_b;
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper_, &gen_a_cfg, &gen_a_), "MCPWM", "gen_a");
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper_, &gen_b_cfg, &gen_b_), "MCPWM", "gen_b");

    auto setup_gen = [&](mcpwm_gen_handle_t gen, mcpwm_cmpr_handle_t cmpr) -> esp_err_t {
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_timer_event(
                gen,
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                            MCPWM_TIMER_EVENT_EMPTY,
                                            MCPWM_GEN_ACTION_HIGH)),
            "MCPWM", "timer_ev");

        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_compare_event(
                gen,
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                            cmpr,
                                            MCPWM_GEN_ACTION_LOW)),
            "MCPWM", "cmpr_ev");
        return ESP_OK;
    };

    ESP_RETURN_ON_ERROR(setup_gen(gen_a_, cmpr_a_), "MCPWM", "gen_a_cfg");
    ESP_RETURN_ON_ERROR(setup_gen(gen_b_, cmpr_b_), "MCPWM", "gen_b_cfg");

    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_a_, 0), "MCPWM", "cmp0_a");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_b_, 0), "MCPWM", "cmp0_b");

    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer_), "MCPWM", "enable");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(timer_, MCPWM_TIMER_START_NO_STOP), "MCPWM", "start");
    return stop(MotorBrakeMode::Coast);
}

esp_err_t Motor::set_speed(float duty) {
    duty = std::clamp(duty, -1.0f, 1.0f);
    uint32_t ticks = static_cast<uint32_t>(std::fabs(duty) * static_cast<float>(period_ticks_));
    if (ticks >= period_ticks_) {
        ticks = period_ticks_ - 1;
    }

    if (duty > 0.0f) {
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_b_, 0, true), "MCPWM", "f_b");
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_a_, -1, true), "MCPWM", "f_a");
        ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_b_, 0), "MCPWM", "cmp_b0");
        return mcpwm_comparator_set_compare_value(cmpr_a_, ticks);
    }
    if (duty < 0.0f) {
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_a_, 0, true), "MCPWM", "f_a");
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_b_, -1, false), "MCPWM", "f_b");
        ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_a_, 0), "MCPWM", "cmp_a0");
        return mcpwm_comparator_set_compare_value(cmpr_b_, ticks);
    }
    return stop(MotorBrakeMode::Coast);
}

esp_err_t Motor::stop(MotorBrakeMode mode) {
    int level = (mode == MotorBrakeMode::Brake) ? 1 : 0;
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_a_, 0), "MCPWM", "cmp_a");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(cmpr_b_, 0), "MCPWM", "cmp_b");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_a_, level, true), "MCPWM", "force_a");
    return mcpwm_generator_set_force_level(gen_b_, level, true);
}