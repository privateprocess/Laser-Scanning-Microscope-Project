#pragma once
#include <cstdint>
#include "drivers/TMC2209.h"

namespace motion {

// Linear DAC calibration: the position at code 0 and at full scale (4095).
// Either may be the larger. Equal endpoints mean "not calibrated".
struct DacCalibration {
    double zero_scale_um = 0.0;
    double full_scale_um = 0.0;
};

// Physical calibration (values in microscope_config.h; zero = unconfigured).
struct Calibration {
    DacCalibration tracking{};
    DacCalibration focus{};
    double stage_x_um_per_revolution = 0.0;  // > 0; direction is stage_x_dir
    uint32_t stage_x_steps_per_revolution = 0;  // motor full steps
    bool stage_x_dir = true;  // true: +X = positive driver pulses; false: inverted
    // signal = signal_offset + count * signal_per_count. A zero slope means
    // "not calibrated"; a negative slope is allowed.
    double signal_per_count = 0.0;
    double signal_offset = 0.0;
};

// Conversions between microns and hardware units. The bool-returning ones fail
// (leaving the output alone) on non-finite or out-of-range input; nothing is
// clamped.
class Conversions {
public:
    enum class DacAxis { Tracking, Focus };

    Conversions(const Calibration& calibration, drivers::TMC2209::Microsteps microsteps);
    static uint32_t microstep_count(drivers::TMC2209::Microsteps setting);

    bool dac_calibrated(DacAxis axis) const;
    bool dac_code(DacAxis axis, double position_um, uint16_t& code) const;
    // Takes a fractional code so averaged codes keep sub-code detail.
    double dac_um(DacAxis axis, double code) const;  // NaN if uncalibrated

    bool stage_x_pulses(double um, int32_t& pulses) const;  // nearest pulse
    double stage_x_um(int32_t pulses) const;
    bool stage_x_rate(double um_per_s, uint32_t& pps) const;  // rounds down; 1..kMaxPps
    // Signed stage X travel per positive driver pulse (negative when inverted).
    double um_per_pulse() const { return m_um_per_pulse; }

    bool signal_calibrated() const;
    // Takes a fractional count so averaged readings keep sub-count detail.
    double signal(double count) const;  // NaN if uncalibrated or out of range

private:
    bool dac_endpoints(DacAxis axis, double& at_zero, double& at_full) const;

    Calibration m_calibration;
    double m_um_per_pulse;
};

}  // namespace motion
