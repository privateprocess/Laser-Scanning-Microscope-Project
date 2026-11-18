#pragma once
#include <cstdint>
#include "drivers/TMC2209.h"

namespace motion {

// Linear DAC calibration: the position at code 0 and at full scale (4095).
// Either may be the larger, so reversed actuators need no special case.
// Equal endpoints mean "not calibrated".
struct DacCalibration {
    double zero_scale_um = 0.0;
    double full_scale_um = 0.0;
};

// Physical calibration. Real values are set in microscope_config.h; the zero
// defaults here mean "unconfigured".
struct Calibration {
    DacCalibration dac_y{};  // fast axis (tracking coil)
    DacCalibration dac_z{};  // fine axis (focus coil)
    double slow_um_per_revolution = 0.0;  // X travel per motor revolution, > 0
    bool slow_dir = true;  // true: +X = positive driver pulses; false: inverted
    uint32_t motor_full_steps_per_revolution = 0;
    // Measured signal: um = z_offset_um + count * z_um_per_count. A zero
    // slope means "not calibrated"; a negative slope is allowed.
    double z_um_per_count = 0.0;
    double z_offset_um = 0.0;
};

// Unit conversions between microns and hardware units. Functions returning
// bool fail (and leave the output alone) for non-finite or out-of-range
// input; nothing is clamped.
class Conversions {
public:
    enum class DacAxis { Y, Z };

    Conversions(const Calibration& calibration, drivers::TMC2209::Microsteps microsteps);
    static uint32_t microstep_count(drivers::TMC2209::Microsteps setting);

    bool dac_calibrated(DacAxis axis) const;
    bool dac_code(DacAxis axis, double position_um, uint16_t& code) const;
    double dac_um(DacAxis axis, uint16_t code) const;  // NaN if uncalibrated

    bool slow_pulses(double displacement_um, int32_t& pulses) const;  // rounds to nearest
    double slow_um(int32_t pulses) const;
    bool slow_rate(double speed_um_s, uint32_t& pps) const;  // rounds down, 1..kMaxPps
    // Signed X displacement per positive driver pulse (negative when inverted).
    double um_per_pulse() const { return m_um_per_pulse; }

    bool adc_calibrated() const;
    // Takes a fractional count so averaged readings keep sub-count detail.
    double adc_um(double count) const;  // NaN if uncalibrated or out of range

private:
    bool dac_endpoints(DacAxis axis, double& at_zero, double& at_full) const;

    Calibration m_calibration;
    double m_um_per_pulse;
};

}  // namespace motion
