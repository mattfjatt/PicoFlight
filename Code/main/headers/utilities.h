#ifndef UTILITIES_H
#define UTILITIES_H

#include "headers/pins.h"
#include "pico/stdlib.h"

typedef enum led{
    led_0,
    led_1
}led;

typedef enum led_power_state{
    led_off,
    led_on
}led_power_state;

void utilities_init_leds();

void utilities_set_led(led l, led_power_state p);

#endif
