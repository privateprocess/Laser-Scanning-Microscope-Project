#include "conversions.h"

#include <cmath>
#include <limits>
#include "drivers/MCP3208.h"
#include "drivers/MCP4922.h"

namespace motion {

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}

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
    const double pulses_per_rev =
        static_cast<double>(calibration.motor_full_steps_per_revolution) * microstep_count(microsteps);
    const double um_per_rev = calibration.slow_um_per_revolution;
    if (pulses_per_rev > 0 && std::isfinite(um_per_rev) && um_per_rev > 0) {
        m_um_per_pulse = (calibration.slow_dir ? 1.0 : -1.0) * um_per_rev / pulses_per_rev;
    }
}

// ---- DAC (Y and Z) --------------------------------------------------------

bool Conversions::dac_endpoints(DacAxis axis, double& at_zero, double& at_full) const {
    const DacCalibration& dac = axis == DacAxis::Y ? m_calibration.dac_y : m_calibration.dac_z;
    at_zero = dac.zero_scale_um;
    at_full = dac.full_scale_um;
    return std::isfinite(at_zero) && std::isfinite(at_full) && std::isfinite(at_full - at_zero) &&
           at_full != at_zero;
}

bool Conversions::dac_calibrated(DacAxis axis) const {
    double at_zero, at_full;
    return dac_endpoints(axis, at_zero, at_full);
}

bool Conversions::dac_code(DacAxis axis, double position, uint16_t& code) const {
    double at_zero, at_full;
    if (!std::isfinite(position) || !dac_endpoints(axis, at_zero, at_full)) {
        return false;
    }
    // Works for decreasing calibrations too: the denominator is then negative.
    const double fraction = (position - at_zero) / (at_full - at_zero);
    if (!std::isfinite(fraction) || fraction < 0 || fraction > 1) {
        return false;
    }
    code = static_cast<uint16_t>(std::lround(fraction * drivers::MCP4922::kMaxCode));
    return true;
}

double Conversions::dac_um(DacAxis axis, uint16_t code) const {
    double at_zero, at_full;
    if (code > drivers::MCP4922::kMaxCode || !dac_endpoints(axis, at_zero, at_full)) {
        return kNaN;
    }
    return at_zero + (static_cast<double>(code) / drivers::MCP4922::kMaxCode) * (at_full - at_zero);
}

// ---- Stepper (X) ----------------------------------------------------------

bool Conversions::slow_pulses(double displacement, int32_t& pulses) const {
    if (!std::isfinite(displacement) || m_um_per_pulse == 0.0) {
        return false;
    }
    const double rounded = std::round(displacement / m_um_per_pulse);
    if (!std::isfinite(rounded) || std::abs(rounded) > drivers::TMC2209::kMaxSteps) {
        return false;
    }
    pulses = static_cast<int32_t>(rounded);
    return true;
}

double Conversions::slow_um(int32_t pulses) const {
    return static_cast<double>(pulses) * m_um_per_pulse;
}

bool Conversions::slow_rate(double speed, uint32_t& pps) const {
    if (!std::isfinite(speed) || speed <= 0 || m_um_per_pulse == 0.0) {
        return false;
    }
    const double rate = std::floor(speed / std::abs(m_um_per_pulse));
    if (!std::isfinite(rate) || rate < 1 || rate > drivers::TMC2209::kMaxPps) {
        return false;
    }
    pps = static_cast<uint32_t>(rate);
    return true;
}

// ---- ADC (measured signal) ------------------------------------------------

bool Conversions::adc_calibrated() const {
    return std::isfinite(m_calibration.z_um_per_count) && m_calibration.z_um_per_count != 0 &&
           std::isfinite(m_calibration.z_offset_um);
}

double Conversions::adc_um(double count) const {
    if (!adc_calibrated() || !std::isfinite(count) || count < 0 ||
        count > drivers::MCP3208::kMaxCode) {
        return kNaN;
    }
    return m_calibration.z_offset_um + count * m_calibration.z_um_per_count;
}

}  // namespace motion
