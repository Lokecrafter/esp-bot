# pragma once
#include <stdio.h>

#define NUM_LEDS   24

void neopixel_init();

void set_leds(uint8_t* rgb_data);

void clear_leds();