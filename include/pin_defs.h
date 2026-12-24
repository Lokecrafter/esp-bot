# pragma once
#include "driver/gpio.h"

// Arduino pins
// # define LIDAR_INTRRUPT_PIN A1
// # define LIDAR_Fork_PIN A2
// # define LIDAR_ENCODER_PIN_A A4
// # define LIDAR_ENCODER_PIN_B A5
// # define MOTOR_A_PIN_A 7
// # define MOTOR_A_PIN_B 6
// # define MOTOR_B_PIN_A 4
// # define MOTOR_B_PIN_B 5
// # define MOTOR_A_PIN_EN 9
// # define MOTOR_B_PIN_EN 8
// # define NEOPIXEL_PIN 10

// KiCAD pins
# define LIDAR_ENCODER_PIN_A GPIO_NUM_1
# define LIDAR_ENCODER_PIN_B GPIO_NUM_2
# define LIDAR_ENABLE_PIN GPIO_NUM_4
# define LIDAR_INTERRUPT_PIN GPIO_NUM_5
# define LIDAR_SCL_PIN GPIO_NUM_6
# define LIDAR_SDA_PIN GPIO_NUM_7
// # define LIDAR_MOTOR_PIN_A GPIO_NUM_14
// # define LIDAR_MOTOR_PIN_B GPIO_NUM_13

# define LIDAR_MOTOR_PIN_ENABLE GPIO_NUM_13
# define LIDAR_MOTOR_PIN_A GPIO_NUM_11
# define LIDAR_MOTOR_PIN_B GPIO_NUM_12

# define OPTICAL_FORK_PIN GPIO_NUM_9
# define NEOPIXEL_PIN GPIO_NUM_8

# define MOTOR_PIN_A GPIO_NUM_12
# define MOTOR_PIN_B GPIO_NUM_11

# define SERVO_PIN GPIO_NUM_10