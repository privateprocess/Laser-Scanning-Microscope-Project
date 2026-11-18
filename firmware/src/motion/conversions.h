#pragma once
#include <cstdint>
#include "drivers/TMC2209.h"

namespace motion {

// Linear DAC position calibration, independent of actuator type or axis name.
// These are positions at code 0 and maximum code, not min/max positions: either
// direction is supported. Equal endpoints mean the calibration is unset.
struct DacCalibration {
    double zero_scale_um = 0.0;
    double full_scale_um = 0.0;
};

// Physical calibration shared by acquisition and the command layer. ADC distance
// calibration is independent of the commanded actuator positions. Hardware
// values belong in microscope_config.h; zero defaults below mean unconfigured.
struct Calibration {
    DacCalibration dac_y{};
    DacCalibration dac_z{};
    double slow_um_per_revolution = 0.0; // positive travel magnitude; direction is separate
    bool slow_dir = true; // true: positive X uses positive driver pulses; false: inverted
    uint32_t motor_full_steps_per_revolution = 0;
    double z_um_per_count = 0.0; // zero means ADC distance is not calibrated
    double z_offset_um = 0.0;
};

class Conversions {
public:
    enum class DacAxis { Y, Z };
    Conversions(const Calibration& calibration, drivers::TMC2209::Microsteps microsteps);
    static uint32_t microstep_count(drivers::TMC2209::Microsteps setting);
    bool dac_calibrated(DacAxis axis) const;
    bool dac_code(DacAxis axis, double position_um, uint16_t& code) const;
    double dac_um(DacAxis axis, uint16_t code) const;
    bool slow_pulses(double displacement_um, int32_t& pulses) const;
    double slow_um(int32_t pulses) const;
    bool slow_rate(double speed_um_s, uint32_t& pps) const;
    // Signed displacement per positive driver pulse. Use its magnitude for
    // resolution/speed limits; its sign maps between X and motor coordinates.
    double um_per_pulse() const { return m_um_per_pulse; }
    // Accept fractional counts so averaging does not discard sub-count detail.
    double adc_um(double code) const;
    bool adc_calibrated() const;
private:
    bool dac_endpoints(DacAxis axis, double& at_zero, double& at_full) const;
    Calibration m_calibration;
    double m_um_per_pulse;
};
} // namespace motion
