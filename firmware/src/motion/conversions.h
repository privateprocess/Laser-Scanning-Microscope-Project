#pragma once
#include <cstdint>
#include "drivers/TMC2209.h"

namespace motion {

// Physical calibration shared by acquisition and the command layer. DAC channel
// A (fast Y) and channel B (fine Z) use the same position scale. ADC Z calibration
// is independent: moving fine Z does not imply a measured surface displacement.
struct Calibration {
    double fast_min_um = -500.0; // DAC code 0, for either channel
    double fast_max_um = 500.0;  // DAC code 4095
    double slow_um_per_revolution = 500.0;
    uint32_t motor_full_steps_per_revolution = 200;
    double z_um_per_count = 0.0; // zero means ADC distance is not calibrated
    double z_offset_um = 0.0;
};

class Conversions {
public:
    Conversions(const Calibration& calibration, drivers::TMC2209::Microsteps microsteps);
    static uint32_t microstep_count(drivers::TMC2209::Microsteps setting);
    bool dac_code(double position_um, uint16_t& code) const;
    double dac_um(uint16_t code) const;
    bool slow_pulses(double displacement_um, int32_t& pulses) const;
    double slow_um(int32_t pulses) const;
    bool slow_rate(double speed_um_s, uint32_t& pps) const;
    double um_per_pulse() const { return m_um_per_pulse; }
    double adc_um(uint16_t code) const;
    bool adc_calibrated() const;
private:
    Calibration m_calibration;
    double m_um_per_pulse;
};
} // namespace motion
