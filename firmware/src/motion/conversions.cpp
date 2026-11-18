#include "conversions.h"
#include <cmath>
#include <limits>
#include "drivers/MCP4922.h"
#include "drivers/MCP3208.h"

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
    if (pulses > 0 && std::isfinite(calibration.slow_um_per_revolution) &&
        calibration.slow_um_per_revolution > 0) {
        const double direction = calibration.slow_dir ? 1.0 : -1.0;
        m_um_per_pulse = direction * calibration.slow_um_per_revolution / pulses;
    }
}
bool Conversions::dac_endpoints(DacAxis axis, double& at_zero, double& at_full) const {
    switch (axis) {
        case DacAxis::Y:
            at_zero = m_calibration.dac_y.zero_scale_um;
            at_full = m_calibration.dac_y.full_scale_um;
            break;
        case DacAxis::Z:
            at_zero = m_calibration.dac_z.zero_scale_um;
            at_full = m_calibration.dac_z.full_scale_um;
            break;
        default: return false;
    }
    return std::isfinite(at_zero) && std::isfinite(at_full) &&
        std::isfinite(at_full - at_zero) && at_full != at_zero;
}
bool Conversions::dac_calibrated(DacAxis axis) const {
    double at_zero, at_full;
    return dac_endpoints(axis, at_zero, at_full);
}
bool Conversions::dac_code(DacAxis axis, double position, uint16_t& code) const {
    double at_zero, at_full;
    if (!std::isfinite(position) || !dac_endpoints(axis, at_zero, at_full)) { return false; }
    // This also works for downward focus motion: the denominator is negative.
    const double fraction = (position - at_zero) / (at_full - at_zero);
    if (!std::isfinite(fraction) || fraction < 0 || fraction > 1) { return false; }
    code = static_cast<uint16_t>(std::lround(fraction * drivers::MCP4922::kMaxCode));
    return true;
}
double Conversions::dac_um(DacAxis axis, uint16_t code) const {
    double at_zero, at_full;
    if (code > drivers::MCP4922::kMaxCode || !dac_endpoints(axis, at_zero, at_full)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return at_zero + (static_cast<double>(code) / drivers::MCP4922::kMaxCode) * (at_full - at_zero);
}
bool Conversions::slow_pulses(double displacement, int32_t& pulses) const {
    if (!std::isfinite(displacement) || !std::isfinite(m_um_per_pulse) || m_um_per_pulse == 0.0) {
        return false;
    }
    const double rounded = std::round(displacement / m_um_per_pulse);
    if (!std::isfinite(rounded) || std::abs(rounded) > drivers::TMC2209::kMaxSteps) { return false; }
    pulses = static_cast<int32_t>(rounded);
    return true;
}
double Conversions::slow_um(int32_t pulses) const { return static_cast<double>(pulses) * m_um_per_pulse; }
bool Conversions::slow_rate(double speed, uint32_t& pps) const {
    if (!std::isfinite(speed) || speed <= 0 || !std::isfinite(m_um_per_pulse) || m_um_per_pulse == 0.0) {
        return false;
    }
    const double rate = std::floor(speed / std::abs(m_um_per_pulse));
    if (!std::isfinite(rate) || rate < 1 || rate > drivers::TMC2209::kMaxPps) { return false; }
    pps = static_cast<uint32_t>(rate);
    return true;
}
bool Conversions::adc_calibrated() const {
    return std::isfinite(m_calibration.z_um_per_count) && m_calibration.z_um_per_count != 0 &&
        std::isfinite(m_calibration.z_offset_um);
}
double Conversions::adc_um(double code) const {
    if (!adc_calibrated() || !std::isfinite(code) || code < 0 ||
        code > drivers::MCP3208::kMaxCode) { return std::numeric_limits<double>::quiet_NaN(); }
    return m_calibration.z_offset_um + code * m_calibration.z_um_per_count;
}
} // namespace motion
