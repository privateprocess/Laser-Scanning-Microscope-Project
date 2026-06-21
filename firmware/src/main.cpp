#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include <hardware/spi.h>
#include <cstdint>

#define STEP_PIN            2
#define DIR_PIN             3
#define EN_PIN              4
#define DIAG_PIN            5
#define MS1_PIN             6
#define MS2_PIN             7

typedef enum {
    TMC2209_MICROSTEPS_8 = 0,
    TMC2209_MICROSTEPS_32 = 1,
    TMC2209_MICROSTEPS_64 = 2,
    TMC2209_MICROSTEPS_16 = 3,
} TMC2209_MICROSTEPS_t;

void set_microsteps(uint ms1_pin, uint ms2_pin, TMC2209_MICROSTEPS_t microsteps) {
    gpio_put(ms1_pin, (microsteps >> 0) & 0x1);
    gpio_put(ms2_pin, (microsteps >> 1) & 0x1);
}

void move(uint32_t pulses, uint32_t pps) {
    uint32_t half_period_us = 500000 / pps;
    for (uint32_t i = 0; i < pulses; i++) {
        gpio_put(STEP_PIN, 1);
        sleep_us(half_period_us);
        gpio_put(STEP_PIN, 0);
        sleep_us(half_period_us);
    }
}

int main() {
    stdio_init_all();

    TMC2209_MICROSTEPS_t microsteps = TMC2209_MICROSTEPS_8;

    gpio_init(STEP_PIN);
    gpio_set_dir(STEP_PIN, GPIO_OUT);
    gpio_init(DIR_PIN);
    gpio_set_dir(DIR_PIN, GPIO_OUT);
    gpio_init(EN_PIN);
    gpio_set_dir(EN_PIN, GPIO_OUT);
    gpio_init(MS1_PIN);
    gpio_set_dir(MS1_PIN, GPIO_OUT);
    gpio_init(MS2_PIN);
    gpio_set_dir(MS2_PIN, GPIO_OUT);

    set_microsteps(MS1_PIN, MS2_PIN, microsteps);
    gpio_put(EN_PIN, 0);

    char cmd[8];
    unsigned int pulses, pps;

    while (!stdio_usb_connected()) {
        sleep_ms(100);
    }
    // now safe to use printf/scanf


    while (true) {
        printf("> ");
        fflush(stdout);
        if (scanf("%7s %u %u", cmd, &pulses, &pps) == 3 && pps > 0) {
            if (strcmp(cmd, "CW") == 0) {
                gpio_put(DIR_PIN, 1);
                move(pulses, pps);
                printf("Done.\n");
            } else if (strcmp(cmd, "CCW") == 0) {
                gpio_put(DIR_PIN, 0);
                move(pulses, pps);
                printf("Done.\n");
            } else {
                printf("Usage: CW <pulses> <pps>  or  CCW <pulses> <pps>\n");
            }
        } else {
            int c;
            while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT && c != '\n') {}
        }
    }
}
