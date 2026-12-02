#pragma once
#include "scan/scan.h"

// All firmware settings: edit, rebuild and flash. README.md (Configuration)
// explains each one. Python client defaults are in python/microscope_config.py.
namespace microscope {

inline scan::Scanner::Config scanner_config() {
    scan::Scanner::Config config;

    // ---- Wiring ------------------------------------------------------------
    // MCP4922 DAC: channel A = tracking coil, channel B = focus coil.
    config.dac = {
        .spi = spi0, .pin_sck = 2, .pin_mosi = 3, .pin_cs = 5, .pin_ldac = 6,
        .baudrate = 20000000,
        .gain = drivers::MCP4922::Gain::x1,
        .buffering = drivers::MCP4922::Buffering::Buffered,
    };
    // MCP3208 ADC (needs its own SPI: 8-bit frames vs the DAC's 16-bit).
    config.adc = {
        .spi = spi1, .pin_sck = 10, .pin_mosi = 11, .pin_miso = 12, .pin_cs = 13,
        .baudrate = 1000000,
    };
    config.adc_channel = drivers::MCP3208::Channel::CH0;
    config.stage_x_motor = {
        .pin_step = 16, .pin_dir = 17, .pin_en = 18,
        .pin_ms1 = 20, .pin_ms2 = 21, .pin_diag = 19,
        .dir_level_positive = false,
        .microsteps = drivers::TMC2209::Microsteps::x8,
    };

    // ---- Calibration -------------------------------------------------------
    // Position (um) at DAC code 0 and at 4095. Estimates; not yet measured.
    config.calibration.tracking = {.zero_scale_um = -500.0, .full_scale_um = 500.0};
    config.calibration.focus = {.zero_scale_um = 0.0, .full_scale_um = -1000.0};

    config.calibration.stage_x_steps_per_revolution = 200;
    config.calibration.stage_x_um_per_revolution = 500.0;
    config.calibration.stage_x_dir = false;  // stage is mounted inverted

    // PLACEHOLDER: reports raw ADC counts. 0 = uncalibrated (disables scans).
    config.calibration.signal_per_count = 1.0;
    config.calibration.signal_offset = 0.0;

    // ---- Stage X range -----------------------------------------------------
    // Absolute limits; the stage is assumed to be at 0 at power-up.
    config.stage_x_min_um = -6000.0;
    config.stage_x_max_um = 6000.0;

    // ---- Scanning ----------------------------------------------------------
    config.tracking_origin_um = 0.0;
    // Zigzag showed direction-dependent offsets between rows; use Flyback.
    config.sweep_pattern = scan::Scanner::SweepPattern::Flyback;

    // ---- Timing (seconds) --------------------------------------------------
    config.tracking_step_settle_s = 0.0001;   // estimate
    config.tracking_flyback_settle_s = 0.2;
    config.focus_settle_s = 0.0001;           // estimate
    config.stage_x_settle_s = 0.001;          // estimate
    // Lateness allowed at each scan deadline. Must exceed one sampler tick
    // (~52 us: a ~46 us ADC read plus a DAC write), which can preempt the scan.
    config.io_margin_s = 0.000120;

    // ---- FES sampler and focus servo ---------------------------------------
    // The sampler reads the FES (adc_channel) at this rate from a timer
    // interrupt on core 1, and runs the servo while locked. ~26 % of core 1 at
    // 5 kHz. Pixels average every sample in their window.
    config.sampler_hz = 5000.0;
    // Servo output limits. Narrow these to keep the lens off the sample.
    config.focus_servo_min_um = -1000.0;
    config.focus_servo_max_um = 0.0;
    // Lock lost after this many ticks off the S-curve or at a limit (10 ms).
    config.focus_lost_ticks = 50;
    // Starting gains; tune live with SERVO (the web UI suggests values from a
    // focus sweep). Zero gains hold focus where it was locked.
    config.focus_gains = {.kp = 0.0f, .ki = 0.0f, .kd = 0.0f,
                          .setpoint = 2048.0f, .lost = 0.0f, .sign = 1};

    config.max_result_bytes = 400 * 1024;  // RP2350 has 520 KiB RAM in total
    return config;
}


}  // namespace microscope
