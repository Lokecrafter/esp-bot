#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <cstdio>
#include "lidar.h"
#include "driver/gpio.h"
#include "communications.h"
#include "encoder.h"
#include "esp_timer.h"
#include "neopixel.h"
#include "pin_defs.h"
#include <math.h>
// #include "motor.h"
#include "L293dMotor.h"

#include <algorithm>

static const char *TAG = "MAIN";

Encoder lidar_encoder = Encoder(LIDAR_ENCODER_PIN_A, LIDAR_ENCODER_PIN_B, 32*4, true);


void test_task(void *pvParameters) {
    ESP_LOGI(TAG, "Test task started");

    int64_t start_time = esp_timer_get_time();
    int16_t last_count = 0;
    Encoder test_encoder = Encoder(LIDAR_ENCODER_PIN_A, LIDAR_ENCODER_PIN_B, 32*4, false);

    // static Motor lidar_motor;

    // MotorConfig motor_cfg = {
    //     .pin_a = LIDAR_MOTOR_PIN_B,
    //     .pin_b = LIDAR_MOTOR_PIN_A,
    //     .group_id = 1,
    //     .resolution_hz = 10000000,
    //     .pwm_freq_hz = 1000,
    // };

    static L293dMotor temp_motor;
    L293dPwmConfig temp_cfg = {
        .en_pin = LIDAR_MOTOR_PIN_ENABLE,
        .in1_pin = LIDAR_MOTOR_PIN_A,
        .in2_pin = LIDAR_MOTOR_PIN_B,
        .pwm_freq_hz = 20000,
    };
    temp_motor.init(temp_cfg);


    // esp_err_t err = lidar_motor.init(motor_cfg);
    // if (err != ESP_OK) {
    //     ESP_LOGE(TAG, "init failed: %s (0x%x)", esp_err_to_name(err), err);
    // }

    // err = lidar_motor.set_speed(0.5f);
    // if (err != ESP_OK) {
    //     ESP_LOGE(TAG, "set_speed failed: %s (0x%x)", esp_err_to_name(err), err);
    // }



    size_t len_data = 3*sizeof(uint8_t)*NUM_LEDS;

    uint8_t* rgb_data = (uint8_t*)malloc(len_data);
    uint8_t red = 255;
    uint8_t green = 128;
    uint8_t blue = 0;

    uint8_t leading_pixel = 0;

    neopixel_init();


    float Kp = 0.01;
    float Ki = 0.01;
    float Kd = 1;

    float integral = 0;
    // float r = 120 * 360/(32*4); // Deg/s
    float r = 150; // Deg/s



    float low_pass_speed = 0;

    while (1) {
        float angle = test_encoder.get_angle_deg();
        float time_since_last = (float)(esp_timer_get_time() - start_time) / 1000000.0f;
        start_time = esp_timer_get_time();

        float speed = fabsf((test_encoder.get_count() - last_count) / time_since_last); // counts per second
        last_count = test_encoder.get_count();
        const char* fork = (gpio_get_level(OPTICAL_FORK_PIN) == 1) ? "yes" : "no";
        low_pass_speed = 0.9 * low_pass_speed + 0.1*speed;


        // Clear all colors
        for (int i = 0; i < NUM_LEDS; i++) {
            rgb_data[3*i + 0] = 0;
            rgb_data[3*i + 1] = 0;
            rgb_data[3*i + 2] = 0;
        }

        leading_pixel = NUM_LEDS - 1 - (uint8_t)floorf(NUM_LEDS * angle / 360);

        rgb_data[3*leading_pixel + 0] = red;
        rgb_data[3*leading_pixel + 1] = green;
        rgb_data[3*leading_pixel + 2] = blue;
        
        set_leds(rgb_data);


        // PID
        float e = r - low_pass_speed;
        float u = Kp * e + Ki * integral;

        float u_sat = std::clamp(u, -1.0f, 1.0f);

        // lidar_motor.set_speed(u_sat);
        // lidar_motor.set_speed(angle/360.0f);
        // temp_motor.set_speed(angle/360.0f);
        temp_motor.set_speed(u_sat);

        ESP_LOGI(TAG, "Angle: %.2f deg   Count: %d    LP-Speed: %.2f   Speed: %.2f   u: %.2f   u_sat: %.2f   integral: %.2f   Fork: %s", angle, test_encoder.get_count(), low_pass_speed, speed, u, u_sat, integral, fork);


        if (u == u_sat){
            integral += 0.010 * e;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        // leading_pixel++;
        // leading_pixel = leading_pixel % NUM_LEDS;
        
    }
    // gpio_set_direction(GPIO_NUM_13, GPIO_MODE_INPUT);
    // gpio_set_pull_mode(GPIO_NUM_13, GPIO_FLOATING);

    // while (1) {
    //     if (gpio_get_level(GPIO_NUM_13) == 0) {
    //         ESP_LOGI(TAG, "GPIO 13 Interrupted");
    //         vTaskDelay(pdMS_TO_TICKS(100));
    //     }
    //     taskYIELD();
    // }
}


void motor_speed_task(void *pvParameters) {
    ESP_LOGI(TAG, "Motor speed task started");

    int64_t start_time = esp_timer_get_time();
    int16_t last_count = 0;
    

    // static Motor lidar_motor;

    // MotorConfig motor_cfg = {
    //     .pin_a = LIDAR_MOTOR_PIN_B,
    //     .pin_b = LIDAR_MOTOR_PIN_A,
    //     .group_id = 1,
    //     .resolution_hz = 10000000,
    //     .pwm_freq_hz = 1000,
    // };

    static L293dMotor temp_motor;
    L293dPwmConfig temp_cfg = {
        .en_pin = LIDAR_MOTOR_PIN_ENABLE,
        .in1_pin = LIDAR_MOTOR_PIN_A,
        .in2_pin = LIDAR_MOTOR_PIN_B,
        .pwm_freq_hz = 20000,
    };
    temp_motor.init(temp_cfg);


    // esp_err_t err = lidar_motor.init(motor_cfg);
    // if (err != ESP_OK) {
    //     ESP_LOGE(TAG, "init failed: %s (0x%x)", esp_err_to_name(err), err);
    // }

    // err = lidar_motor.set_speed(0.5f);
    // if (err != ESP_OK) {
    //     ESP_LOGE(TAG, "set_speed failed: %s (0x%x)", esp_err_to_name(err), err);
    // }

    float Kp = 0.005;
    float Ki = 0.005;
    float Kd = 0;

    float integral = 0;
    // float r = 120 * 360/(32*4); // Deg/s
    float r = 100; // Deg/s



    float low_pass_speed = 0;

    while (1) {
        float angle = lidar_encoder.get_angle_deg();
        float time_since_last = (float)(esp_timer_get_time() - start_time) / 1000000.0f;
        start_time = esp_timer_get_time();

        float speed = fabsf((lidar_encoder.get_count() - last_count) / time_since_last); // counts per second
        last_count = lidar_encoder.get_count();
        low_pass_speed = 0.9 * low_pass_speed + 0.1*speed;

        // PID
        float e = r - low_pass_speed;
        float u = Kp * e + Ki * integral;

        float u_sat = std::clamp(u, -1.0f, 1.0f);

        // lidar_motor.set_speed(u_sat);
        // lidar_motor.set_speed(angle/360.0f);
        // temp_motor.set_speed(angle/360.0f);
        temp_motor.set_speed(u_sat);

        // ESP_LOGI(TAG, "Angle: %.2f deg   Count: %d    LP-Speed: %.2f   Speed: %.2f   u: %.2f   u_sat: %.2f   integral: %.2f", angle, test_encoder.get_count(), low_pass_speed, speed, u, u_sat, integral);


        if (u == u_sat){
            integral += 0.010 * e;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        // leading_pixel++;
        // leading_pixel = leading_pixel % NUM_LEDS;
        
    }

}


extern "C" void app_main() {

    init_wifi();

    vTaskDelay(pdMS_TO_TICKS(1000));

    // init_lidar(4096, 5, 1, &lidar_encoder);
    // websocket_init();

    static L293dMotor temp_motor;
    L293dPwmConfig temp_cfg = {
        .en_pin = LIDAR_MOTOR_PIN_ENABLE,
        .in1_pin = LIDAR_MOTOR_PIN_A,
        .in2_pin = LIDAR_MOTOR_PIN_B,
        .pwm_freq_hz = 20000,
    };

    temp_motor.init(temp_cfg);
    temp_motor.set_speed(1.0f);
    
    // xTaskCreatePinnedToCore(
    //     &motor_speed_task,
    //     "motor_speed_task",
    //     2048*4,
    //     NULL,
    //     0,
    //     NULL,
    //     0
    // );
    
    // xTaskCreatePinnedToCore(
    //     &test_task,
    //     "test_task",
    //     2048*4,
    //     NULL,
    //     0,
    //     NULL,
    //     0
    // );
}
