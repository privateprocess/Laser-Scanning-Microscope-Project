#pragma once
#include "scan/scan.h"

// Edit microscope hardware/calibration/timing settings HERE, then rebuild and
// flash. This function sets every Scanner::Config field; class headers only
// define types and unconfigured defaults. Constructing this value does no IO.
// Python client defaults live separately in python/microscope_config.py.
namespace microscope {

inline scan::Scanner::Config scanner_config() {
    scan::Scanner::Config config;
    // Wiring and SPI: each converter owns its peripheral (different frame sizes).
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
    config.motor = {
        .pin_step = 16, .pin_dir = 17, .pin_en = 18,
        .pin_ms1 = 20, .pin_ms2 = 21, .pin_diag = 19,
        .dir_level_positive = false,
        .microsteps = drivers::TMC2209::Microsteps::x8,
    };
    config.dac_channel = drivers::MCP4922::Channel::A; // scanning Y (Z is fixed to B)
    config.adc_channel = drivers::MCP3208::Channel::CH0; // measured signal input
    config.fast_origin_um = 0.0; // absolute Y reference for scan origins
    config.sweep_pattern = scan::Scanner::SweepPattern::Flyback; // Zigzag for alternating directions (hysteresis of some kind; flyback preferred)
    // Position at DAC zero scale and full scale; each axis is independent.
    config.calibration.dac_y = {
        .zero_scale_um = -500.0,
        .full_scale_um = 500.0,
    };
    config.calibration.dac_z = {
        .zero_scale_um = 0.0,       // arbitrary reference
        .full_scale_um = -1000.0,  // assumed 1 mm downward travel
    };
    // Refine these endpoint calibrations after measuring the actuators.
    config.calibration.motor_full_steps_per_revolution = 200;
    config.calibration.slow_um_per_revolution = 500.0; // magnitude, independent of direction
    config.calibration.slow_dir = false; // inverted X mounting; true for normal orientation
    config.calibration.z_um_per_count = 1.0; // (10.0 / 1.0) * (3.3 / 4096.0); // estimate based on (10 microns / 1v) * (3.3v / 2^12 counts)
    config.calibration.z_offset_um = 0.0; // 2.5 * (10.0 / 1.0);   // Estimate based on offset of 2.5V
    // Observed 46 us ADC completion vs 25 us wire/CS time. Allow 70 us for
    // software and scheduling; runtime checks still reject longer overruns.
    config.io_margin_s = 0.000070;
    config.fast_settle_s = 0.0001;             // Estimated Y settling between scan points
    config.fast_flyback_settle_s = 0.2;       // Initial Y positioning/MOVE; also row returns in Flyback mode
    config.fine_settle_s = 0.0001;             // Estimated Z focus settling for MOVE
    config.slow_settle_s = 0.001;             // Estimated motor/stage settling
    config.max_slow_travel_um = 1000.0;        // TODO: allowed displacement from each operation start
    config.max_result_bytes = 256 * 1024; // scan arrays: 256 KiB
    return config;
}

} // namespace microscope
