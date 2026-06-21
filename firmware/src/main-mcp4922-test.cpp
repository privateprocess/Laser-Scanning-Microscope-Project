#include <math.h>
#include "pico/stdlib.h"
#include <hardware/spi.h>
#include <cstdint>

#define DAC_SPI_PORT    spi0
#define DAC_PIN_SCK     2
#define DAC_PIN_MOSI    3
#define DAC_PIN_CS      5
#define DAC_PIN_LDAC    6

#define STEPS       360
#define TARGET_HZ   1
#define STEP_US     (1000000 / (STEPS * TARGET_HZ))

namespace MCP4922 {
    struct conf_bits {
        bool channel;    // false = ch A, true = ch B
        bool gain;       // true = 1x, false = 2x
        bool buffering;  // true = buffered VREF
        bool shutdown;   // true = active, false = shutdown
    };

    static inline uint16_t format_command(struct conf_bits conf, uint16_t data_12bit) {
        uint16_t cmd = data_12bit & 0x0FFF;
        cmd |= (uint16_t)conf.channel   << 15;
        cmd |= (uint16_t)conf.buffering << 14;
        cmd |= (uint16_t)conf.gain      << 13;
        cmd |= (uint16_t)conf.shutdown  << 12;
        return cmd;
    }
}

namespace MCP3208 {
    struct conf_bits {
        bool channel;    // false = ch 0-3, true = ch 4-7
        bool mode;       // true = single-ended, false = differential
    };

    static inline uint8_t format_command(struct conf_bits conf, uint8_t channel_3bit) {
        uint8_t cmd = channel_3bit & 0x07;
        cmd |= (uint8_t)conf.channel << 3;
        cmd |= (uint8_t)conf.mode    << 2;
        return cmd;
    }
}



int main() {
    stdio_init_all();

    spi_init(DAC_SPI_PORT, 20000000);
    spi_set_format(DAC_SPI_PORT, 16, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(DAC_PIN_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(DAC_PIN_MOSI, GPIO_FUNC_SPI);

    gpio_init(DAC_PIN_CS);
    gpio_set_dir(DAC_PIN_CS, GPIO_OUT);
    gpio_put(DAC_PIN_CS, 1);

    gpio_init(DAC_PIN_LDAC);
    gpio_set_dir(DAC_PIN_LDAC, GPIO_OUT);
    gpio_put(DAC_PIN_LDAC, 0); // tie low: latch updates on CS rising edge

    struct MCP4922::conf_bits conf = {
        .channel   = false,  // channel A
        .gain      = true,   // 2x gain
        .buffering = true,   // buffered VREF
        .shutdown  = true    // active (not shutdown)
    };

    // Precompute sawtooth table once (ramps 0 → 4095 over STEPS)
    // uint16_t sawtooth_table[STEPS];
    // for (int i = 0; i < STEPS; i++) {
    //     sawtooth_table[i] = (uint16_t)(i * 4095.0f / (STEPS - 1));
    // }
    // Precompute sine table once
    uint16_t sine_table[STEPS];
    for (int i = 0; i < STEPS; i++) {
        float angle = i * (float)M_PI / 180.0f;
        sine_table[i] = (uint16_t)((sinf(angle) + 1.0f) * 2047.5f);
    }

    while (true) {
        for (int i = 0; i < STEPS; i++) {
            uint64_t t = time_us_64();  // timestamp at start of step

            uint16_t cmd = MCP4922::format_command(conf, sine_table[i]);
            gpio_put(DAC_PIN_CS, 0);
            spi_write16_blocking(DAC_SPI_PORT, &cmd, 1);
            gpio_put(DAC_PIN_CS, 1);
            
            // Sleep only the remaining time in this step
            int64_t elapsed = (int64_t)(time_us_64() - t);
            int64_t remaining = STEP_US - elapsed;
            if (remaining > 0) sleep_us(remaining);
        }
    }
}
