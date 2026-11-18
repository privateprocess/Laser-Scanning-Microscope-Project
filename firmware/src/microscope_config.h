#pragma once
#include "scan/scan.h"

// Microscope hardware, calibration and timing settings. Edit here, then
// rebuild and flash. This is the only place the firmware is configured; the
// defaults in scan.h/conversions.h deliberately describe no device.
// Python client defaults live separately in python/microscope_config.py.
// See README.md (Configuration) for what each setting does.
namespace microscope {

inline scan::Scanner::Config scanner_config() {
    scan::Scanner::Config config;

    // ---- Wiring ------------------------------------------------------------
    // DAC and ADC need separate SPI peripherals (16-bit vs 8-bit frames).
    // DAC channel A drives Y (tracking coil), channel B drives Z (focus coil).
    config.dac = {
        .spi = spi0, .pin_sck = 2, .pin_mosi = 3, .pin_cs = 5, .pin_ldac = 6,
        .baudrate = 20000000,
        .gain = drivers::MCP4922::Gain::x1,
        .buffering = drivers::MCP4922::Buffering::Buffered,
    };
    config.adc = {
        .spi = spi1, .pin_sck = 10, .pin_mosi = 11, .pin_miso = 12, .pin_cs = 13,
        .baudrate = 1000000,
    };
    config.adc_channel = drivers::MCP3208::Channel::CH0;  // measured signal
    config.motor = {
        .pin_step = 16, .pin_dir = 17, .pin_en = 18,
        .pin_ms1 = 20, .pin_ms2 = 21, .pin_diag = 19,
        .dir_level_positive = false,
        .microsteps = drivers::TMC2209::Microsteps::x8,
    };

    // ---- Calibration -------------------------------------------------------
    // Position (um) at DAC code 0 and at code 4095. Either direction is fine;
    // Y must increase with code. Refine after measuring the actuators.
    config.calibration.dac_y = {.zero_scale_um = -500.0, .full_scale_um = 500.0};
    config.calibration.dac_z = {.zero_scale_um = 0.0, .full_scale_um = -1000.0};  // assumed 1 mm downward stroke

    config.calibration.motor_full_steps_per_revolution = 200;
    config.calibration.slow_um_per_revolution = 500.0;  // magnitude only
    config.calibration.slow_dir = false;                 // X is mounted inverted

    // Measured signal: z_um = z_offset_um + raw_count * z_um_per_count.
    // PLACEHOLDER: 1.0 / 0.0 reports raw ADC counts. Set z_um_per_count to 0
    // to mark the sensor uncalibrated (this disables scanning).
    config.calibration.z_um_per_count = 1.0;
    config.calibration.z_offset_um = 0.0;

    // ---- Scanning ----------------------------------------------------------
    config.fast_origin_um = 0.0;  // absolute Y that scan origins refer to
    // Flyback is preferred: Zigzag shows direction-dependent (hysteresis) offsets.
    config.sweep_pattern = scan::Scanner::SweepPattern::Flyback;

    // ---- Timing (seconds) --------------------------------------------------
    config.fast_settle_s = 0.0001;         // Y step between scan points (estimate)
    config.fast_flyback_settle_s = 0.2;    // Y full-span move: scan start, flyback, MOVE
    config.fine_settle_s = 0.0001;         // Z focus, for MOVE (estimate)
    config.slow_settle_s = 0.001;          // X stage after each move (estimate)
    // An ADC read was observed to take 46 us end to end vs 25 us of wire time;
    // 70 us leaves room for scheduling. Overruns fail the scan, never distort it.
    config.io_margin_s = 0.000070;

    // ---- Limits ------------------------------------------------------------
    // Allowed X displacement from the start of each operation. Not absolute:
    // there is no homing, so repeated jogs can accumulate.
    config.max_slow_travel_um = 1000.0;
    config.max_result_bytes = 256 * 1024;  // scan image memory (RP2350 has 520 KiB RAM)
    return config;
}

}  // namespace microscope
