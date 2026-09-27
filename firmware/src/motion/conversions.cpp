#include "conversions.h"
#include <cmath>
#include <limits>
#include "drivers/MCP4922.h"

namespace motion {
uint32_t Conversions::microstep_count(drivers::TMC2209::Microsteps setting) {
    using M = drivers::TMC2209::Microsteps;
    switch (setting) {
        case M::x8: return 8;
        case M::x16: return 16;
        case M::x32: return 32;
        case M::x64: return 64;
    }
    return 0;
}
Conversions::Conversions(const Calibration& calibration, drivers::TMC2209::Microsteps microsteps)
    : m_calibration(calibration), m_um_per_pulse(0) {
    const double pulses = static_cast<double>(calibration.motor_full_steps_per_revolution) *
        microstep_count(microsteps);
    if (pulses > 0) { m_um_per_pulse = calibration.slow_um_per_revolution / pulses; }
}
bool Conversions::dac_code(double position, uint16_t& code) const {
    const auto& c = m_calibration;
    const double span = c.fast_max_um - c.fast_min_um;
    if (!std::isfinite(position) || !std::isfinite(span) || span <= 0 ||
        position < c.fast_min_um || position > c.fast_max_um) { return false; }
    code = static_cast<uint16_t>(std::lround((position - c.fast_min_um) *
        drivers::MCP4922::kMaxCode / span));
    return true;
}
double Conversions::dac_um(uint16_t code) const {
    return m_calibration.fast_min_um + code *
        (m_calibration.fast_max_um - m_calibration.fast_min_um) / drivers::MCP4922::kMaxCode;
}
bool Conversions::slow_pulses(double displacement, int32_t& pulses) const {
    if (!std::isfinite(displacement) || !std::isfinite(m_um_per_pulse) || m_um_per_pulse <= 0) {
        return false;
    }
    const double rounded = std::round(displacement / m_um_per_pulse);
    if (!std::isfinite(rounded) || std::abs(rounded) > drivers::TMC2209::kMaxSteps) { return false; }
    pulses = static_cast<int32_t>(rounded);
    return true;
}
double Conversions::slow_um(int32_t pulses) const { return pulses * m_um_per_pulse; }
bool Conversions::slow_rate(double speed, uint32_t& pps) const {
    if (!std::isfinite(speed) || speed <= 0 || !std::isfinite(m_um_per_pulse) || m_um_per_pulse <= 0) {
        return false;
    }
    const double rate = std::floor(speed / m_um_per_pulse);
    if (!std::isfinite(rate) || rate < 1 || rate > drivers::TMC2209::kMaxPps) { return false; }
    pps = static_cast<uint32_t>(rate);
    return true;
}
bool Conversions::adc_calibrated() const {
    return std::isfinite(m_calibration.z_um_per_count) && m_calibration.z_um_per_count != 0 &&
        std::isfinite(m_calibration.z_offset_um);
}
double Conversions::adc_um(uint16_t code) const {
    if (!adc_calibrated()) { return std::numeric_limits<double>::quiet_NaN(); }
    return m_calibration.z_offset_um + code * m_calibration.z_um_per_count;
}
} // namespace motion
