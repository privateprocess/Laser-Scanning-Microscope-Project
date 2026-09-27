#pragma once
#include "pico/stdlib.h"
constexpr unsigned NUM_BANK0_GPIOS = 30;
constexpr bool GPIO_OUT = true;
constexpr int GPIO_IN = 0;
constexpr int GPIO_FUNC_SPI = 1;
void gpio_init(uint pin);
void gpio_set_dir(uint pin, bool output);
void gpio_put(uint pin, bool level);
bool gpio_get(uint pin);
void gpio_pull_down(uint pin);
void gpio_set_function(uint pin, int function);
