/*
 * Two-channel sine generator on the MCP4922, with a settable phase offset.
 *
 * Channel A carries sin(theta), channel B sin(theta + kPhaseDegrees).  On
 * an X/Y scope the pair draws a Lissajous figure that reads the phase back
 * to you: 0 deg is a diagonal line, 90 deg a circle, 180 deg the opposite
 * diagonal, and anything between an ellipse whose tilt and fatness track
 * the offset.  Distortion of that figure is the analog chain telling you
 * something.
 *
 * Both channels are loaded and then latched together with LDAC, so the two
 * axes step at the same instant.  Without that they would move about a
 * microsecond apart and the circle would come out faintly staircased.
 *
 * Free-running: there is no command interface.  Change the waveform with
 * the constants below and reflash.  The previous serial TMC2209 firmware
 * is archived beside this file as main-tmc2209-serial.cpp.
 */

#include <math.h>
#include <stdio.h>
#include <stdint.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"

#include "drivers/MCP4922.h"

using drivers::MCP4922;

/* ---- Wiring -------------------------------------------------------- */

#define DAC_SPI       spi0
#define DAC_PIN_SCK   2
#define DAC_PIN_MOSI  3        /* SDI on the DAC */
#define DAC_PIN_CS    5
#define DAC_PIN_LDAC  6        /* -1 if the board ties LDAC low instead */

/* ---- Waveform ------------------------------------------------------ */

/* Output frequency of each channel, in Hz. */
static constexpr uint32_t kOutputHz = 1;

/* Samples per cycle.  Must be a power of two: the index wrap is a mask. */
static constexpr uint32_t kTableLen = 512;

/* Phase of channel B relative to channel A, in degrees.  Positive means B
 * leads; negative makes A lead instead.  Any value is allowed, including
 * ones past +/-360, and it is exact rather than rounded to the nearest
 * table entry because B is built from its own table. */
static constexpr float kPhaseDegrees = 90.0f;

/* Codes are 12-bit.  Centre 2047.5 with amplitude 2047.5 uses the full
 * 0..4095 range; lower the amplitude to keep an actuator inside its
 * linear region, and move the centre to bias the swing. */
static constexpr float kCentre    = 2047.5f;
static constexpr float kAmplitude = 2047.5f;

static constexpr uint32_t kSampleRateHz   = kOutputHz * kTableLen;
static constexpr uint32_t kSamplePeriodUs = 1000000u / kSampleRateHz;

static_assert((kTableLen & (kTableLen - 1)) == 0 && kTableLen >= 4,
              "kTableLen must be a power of two, at least 4");

/* One sample costs two 16-bit SPI frames plus the LDAC pulse, so roughly
 * 4 us.  Past ~100 kHz the loop stops keeping up and the output frequency
 * silently drops below kOutputHz. */
static_assert(kSampleRateHz <= 100000,
              "kOutputHz * kTableLen exceeds what the sample loop sustains");

/* One table per channel.  A shared table read at two offsets would quantise
 * the phase to whole entries -- 0.7 deg at kTableLen = 512 -- so B gets its
 * own, with the offset baked into the angle.  Both are then indexed by the
 * same counter, which makes the phase exact and drift-free. */
static uint16_t g_wave_a[kTableLen];
static uint16_t g_wave_b[kTableLen];

static uint16_t sine_code(float theta)
{
    long code = lrintf(kCentre + kAmplitude * sinf(theta));

    if (code < 0) {
        code = 0;
    } else if (code > (long)MCP4922::kMaxCode) {
        code = (long)MCP4922::kMaxCode;
    }
    return (uint16_t)code;
}

static void build_wave_tables(void)
{
    constexpr float kTwoPi = 6.283185307179586f;
    const float     phase  = kPhaseDegrees * (kTwoPi / 360.0f);

    for (uint32_t i = 0; i < kTableLen; i++) {
        float theta = kTwoPi * (float)i / (float)kTableLen;

        g_wave_a[i] = sine_code(theta);
        g_wave_b[i] = sine_code(theta + phase);
    }
}

/*
 * Deadline for sample n, measured from a fixed origin rather than stepped
 * forward one period at a time.  Sample periods rarely divide evenly into
 * microseconds -- 19.53 us here -- and adding a rounded period repeatedly
 * would walk the output frequency off by that rounding error, permanently.
 */
static absolute_time_t sample_time(absolute_time_t origin, uint64_t n)
{
    uint64_t us = (n * 1000000ULL + kSampleRateHz / 2u) / kSampleRateHz;
    return delayed_by_us(origin, us);
}

int main(void)
{
    stdio_init_all();

    MCP4922 dac({
        .spi       = DAC_SPI,
        .pin_sck   = DAC_PIN_SCK,
        .pin_mosi  = DAC_PIN_MOSI,
        .pin_cs    = DAC_PIN_CS,
        .pin_ldac  = DAC_PIN_LDAC,
        .baudrate  = MCP4922::kMaxBaudrate,
        /* x1 spans 0..VREF.  Switch to x2 for 0..2*VREF, but only if the
         * supply can carry it -- past VDD the output just clips. */
        .gain      = MCP4922::Gain::x1,
        .buffering = MCP4922::Buffering::Buffered,
    });

    build_wave_tables();

    /* Give a host a couple of seconds to attach so the banner is not lost,
     * then run regardless: this should still generate on a bare supply.
     * Nothing prints inside the loop -- a printf with no reader attached
     * blocks long enough to disturb the sample timing. */
    for (int i = 0; i < 20 && !stdio_usb_connected(); i++) {
        sleep_ms(100);
    }
    printf("SINE %lu Hz, %lu samples/cycle, %lu sps, B leads A by %.2f deg\n",
           (unsigned long)kOutputHz,
           (unsigned long)kTableLen,
           (unsigned long)kSampleRateHz,
           (double)kPhaseDegrees);

    absolute_time_t origin = get_absolute_time();
    uint64_t        n      = 0;     /* samples emitted since origin */
    uint32_t        idx    = 0;     /* phase, in table entries */

    while (true) {
        absolute_time_t due = sample_time(origin, n + 1);

        /* Fallen more than a whole sample behind?  Sprinting through the
         * backlog would compress the waveform, so re-base the timebase
         * instead.  idx is untouched, so the phase stays continuous and
         * only the missed time is lost. */
        if (absolute_time_diff_us(due, get_absolute_time())
                > (int64_t)kSamplePeriodUs) {
            origin = get_absolute_time();
            n      = 0;
            due    = sample_time(origin, 1);
        }

        while (!time_reached(due)) {
            tight_loop_contents();
        }

        dac.write_dual(g_wave_a[idx], g_wave_b[idx]);

        idx = (idx + 1) & (kTableLen - 1);
        n++;
    }
}
