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
        static_cast<double>(calibration.stage_x_steps_per_revolution) * microstep_count(microsteps);
    const double um_per_rev = calibration.stage_x_um_per_revolution;
    if (pulses_per_rev > 0 && std::isfinite(um_per_rev) && um_per_rev > 0) {
        m_um_per_pulse = (calibration.stage_x_dir ? 1.0 : -1.0) * um_per_rev / pulses_per_rev;
    }
}

// ---- DAC: tracking and focus coils -----------------------------------------

bool Conversions::dac_endpoints(DacAxis axis, double& at_zero, double& at_full) const {
    const DacCalibration& dac = axis == DacAxis::Tracking ? m_calibration.tracking : m_calibration.focus;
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

double Conversions::dac_um(DacAxis axis, double code) const {
    double at_zero, at_full;
    if (!(code >= 0.0 && code <= drivers::MCP4922::kMaxCode) ||
        !dac_endpoints(axis, at_zero, at_full)) {
        return kNaN;
    }
    return at_zero + (code / drivers::MCP4922::kMaxCode) * (at_full - at_zero);
}

// ---- Stage X stepper --------------------------------------------------------

bool Conversions::stage_x_pulses(double um, int32_t& pulses) const {
    if (!std::isfinite(um) || m_um_per_pulse == 0.0) {
        return false;
    }
    const double rounded = std::round(um / m_um_per_pulse);
    if (!std::isfinite(rounded) || std::abs(rounded) > drivers::TMC2209::kMaxSteps) {
        return false;
    }
    pulses = static_cast<int32_t>(rounded);
    return true;
}

double Conversions::stage_x_um(int32_t pulses) const {
    return static_cast<double>(pulses) * m_um_per_pulse;
}

bool Conversions::stage_x_rate(double speed, uint32_t& pps) const {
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

// ---- ADC signal ---------------------------------------------------------------

bool Conversions::signal_calibrated() const {
    return std::isfinite(m_calibration.signal_per_count) && m_calibration.signal_per_count != 0 &&
           std::isfinite(m_calibration.signal_offset);
}

double Conversions::signal(double count) const {
    if (!signal_calibrated() || !std::isfinite(count) || count < 0 ||
        count > drivers::MCP3208::kMaxCode) {
        return kNaN;
    }
    return m_calibration.signal_offset + count * m_calibration.signal_per_count;
}

}  // namespace motion
