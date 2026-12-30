#include "Encoder.h"
#include "esp_log.h"
#include "pin_defs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

#define KALMAN_FREQ_HZ 10

[[maybe_unused]]
static const char *TAG = "encoder";

Encoder::Encoder(gpio_num_t pin_a, gpio_num_t pin_b, uint32_t _counts_per_rev, bool use_kalman_filter) {
    counts_per_rev = _counts_per_rev;

    pcnt_unit_config_t unit_config = {};
    unit_config.high_limit = 32767;
    unit_config.low_limit = -32768;
    unit_config.intr_priority = 0;
    pcnt_unit = NULL;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &pcnt_unit));

    pcnt_glitch_filter_config_t filter_config = { .max_glitch_ns = 1000 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcnt_unit, &filter_config));

    pcnt_chan_config_t chan_a_config = { .edge_gpio_num = pin_a, .level_gpio_num = pin_b, .flags = {} };
    pcnt_chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_a_config, &pcnt_chan_a));
    
    pcnt_chan_config_t chan_b_config = { .edge_gpio_num = pin_b, .level_gpio_num = pin_a, .flags = {} };
    pcnt_chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_b_config, &pcnt_chan_b));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit));

    use_kalman = use_kalman_filter;
    if (use_kalman){
        xTaskCreatePinnedToCore(
            &kalman_filter_task_entry,
            "motor_speed_task",
            2048*4,
            this,
            0,
            NULL,
            0
        );
    }
}

Encoder::~Encoder() {
    pcnt_del_channel(pcnt_chan_a);
    pcnt_del_channel(pcnt_chan_b);
    pcnt_unit_disable(pcnt_unit);
    pcnt_del_unit(pcnt_unit);
}

int64_t Encoder::get_count() {
    int raw_pulse_count = 0;
    ESP_ERROR_CHECK(pcnt_unit_get_count(pcnt_unit, &raw_pulse_count));

    portENTER_CRITICAL(&mux);
    int delta = raw_pulse_count - prev_raw_count;
    // Handle eventual. 16-bit wrap-around
    if (delta > 32767)       delta -= 65536;
    else if (delta < -32768) delta += 65536;

    prev_raw_count = raw_pulse_count;
    total_counts += delta;
    portEXIT_CRITICAL(&mux);

    return total_counts;
}

void Encoder::clear_count() {
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    x = {0, x.y};
}

float Encoder::get_total_angle_rad() {
    return get_count() * 2*M_PI / (float)counts_per_rev;
}

float Encoder::get_angle_rad() {
    int16_t normalized_modulo = ((get_count() % counts_per_rev) + counts_per_rev) % counts_per_rev;
    return normalized_modulo * 2*M_PI / (float)counts_per_rev;
}

float Encoder::get_angle_deg() {
    return get_angle_rad() * 360.0f / (2*M_PI);
}

void Encoder::kalman_filer_task(){
    const TickType_t period = pdMS_TO_TICKS(1000/KALMAN_FREQ_HZ);
    TickType_t lastWakeTime = xTaskGetTickCount();

    // Initial values
    x = {0, 0};
    P = {
        2*M_PI, 0,
        0,   0.1
    };

    const float Ts = 1.0f/KALMAN_FREQ_HZ;
    const Mat2x2 A = {
        1, Ts,
        0, 1
    };
    const float qa = 1;
    const Mat2x2 Q = {
        qa * powf(Ts, 4) / 4.0f, qa * powf(Ts, 3) / 2.0f,
        qa * powf(Ts, 3) / 2.0f, qa * powf(Ts, 2)
    };
    const float R = 1e-5f;
    
    // Keep here to avoid assigning memory all the time.
    const Mat2x2 A_transpose = M_transpose(A);
    Vec2 x_prediction;
    Mat2x2 P_prediction;

    while (1)
    {
        // Predict
        x_prediction = MV_multiply(A, x);
        P_prediction = MM_add(MM_multiply(MM_multiply(A, P), A_transpose), Q);

        
        
        // Correct/update step
        float y = get_total_angle_rad();
        float error = y - x_prediction.x; // Innovation/measuring error

        float S = P_prediction.m00 + R; // Innovation varaince
        Vec2 K_gain = {
            P_prediction.m00 / S, 
            P_prediction.m10 / S
        }; 
        
        x = {
            x_prediction.x + K_gain.x * error,
            x_prediction.y + K_gain.y * error
        };
        // Update P: P = (I - K*C) * P_prediction
        P = {
            (1.0f - K_gain.x) * P_prediction.m00,
            (1.0f - K_gain.x) * P_prediction.m01,
            P_prediction.m10 - K_gain.y * P_prediction.m00,
            P_prediction.m11 - K_gain.y * P_prediction.m01
        };
        
        // char x_buf[32];
        // char x_p_buf[32];
        // char P_buf[64];
        // char P_p_buf[64];
        // char K_buf[32];
        
        // ESP_LOGI(
        //     TAG, 
        //     "y: \n%0.3f   x: \n%s   \nx_predict: \n%s   \nP: \n%s   \nP_predict: \n%s   \nS: \n%0.3f   \nK_gain: \n%s", 
        //     y,
        //     x.toCString(x_buf, sizeof(x_buf)),
        //     x_prediction.toCString(x_p_buf, sizeof(x_p_buf)),
        //     P.toCString(P_buf, sizeof(P_buf)),
        //     P_prediction.toCString(P_p_buf, sizeof(P_p_buf)),
        //     S,
        //     K_gain.toCString(K_buf, sizeof(K_buf))
        // );

        char x_buf[32];
        ESP_LOGI(
            TAG, 
            "y: %0.3f   x: %s   count: %" PRId64,
            y,
            x.toCString(x_buf, sizeof(x_buf)),
            get_count()
        );
        vTaskDelayUntil(&lastWakeTime, period); // Keep KALMAN_FREQ_HZ update frequency
    }
    
}