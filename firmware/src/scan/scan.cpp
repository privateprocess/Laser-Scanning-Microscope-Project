#include "scan.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <new>
#include "hardware/gpio.h"

namespace scan {
namespace {

bool positive(double value) { return std::isfinite(value) && value > 0.0; }

// Count points without overflowing an integer or allocating for an invalid grid.
bool point_count(double extent, double spacing, std::size_t limit, std::size_t& count) {
    const double intervals = extent / spacing;
    if (!std::isfinite(intervals) || intervals >= static_cast<double>(limit)) {
        return false;
    }
    // Accommodate arithmetic roundoff at an exactly divisible endpoint.
    const double nearest = std::round(intervals);
    const double adjusted = std::abs(intervals - nearest) <=
        8 * std::numeric_limits<double>::epsilon() * std::max(1.0, intervals)
        ? nearest : std::floor(intervals);
    if (adjusted >= static_cast<double>(limit)) {
        return false;
    }
    count = static_cast<std::size_t>(adjusted) + 1;
    return true;
}

} // namespace

Scanner::Scanner(const Config& config)
    : m_config(config), m_units(config.calibration, config.motor.microsteps) {
    mutex_init(&m_state_mutex);
    if (!valid_config()) {
        return; // Reject wiring conflicts before any GPIO/SPI initialization.
    }
    if (!positive(m_units.um_per_pulse())) { return; }
    m_fast_settle_us = static_cast<uint32_t>(std::ceil(config.fast_settle_s * 1e6));
    m_slow_settle_us = static_cast<uint32_t>(std::ceil(config.slow_settle_s * 1e6));
    m_motion.reset(new (std::nothrow) motion::MotionController(config.motor));
    m_dac.reset(new (std::nothrow) drivers::MCP4922(config.dac));
    m_adc.reset(new (std::nothrow) drivers::MCP3208(config.adc));
    m_configuration_status = m_motion && m_dac && m_adc
        ? Status::Completed : Status::AllocationFailed;
}

bool Scanner::valid_config() const {
    const auto& c = m_config;
    const auto& k = c.calibration;

    // Each driver configures its SPI peripheral once at construction. Sharing
    // would leave one using the other's frame width (DAC: 16 bits, ADC: 8 bits)
    // and clock rate. Only the two real Pico SPI instances are accepted.
    if ((c.dac.spi != spi0 && c.dac.spi != spi1) ||
        (c.adc.spi != spi0 && c.adc.spi != spi1) || c.dac.spi == c.adc.spi) {
        return false;
    }

    // Drivers clamp nonzero baud rates to their supported ranges. Zero cannot
    // define a transfer duration. Validate enums too: C++ permits casts from
    // arbitrary integers, which could otherwise set unintended command bits.
    if (c.dac.baudrate == 0 || c.adc.baudrate == 0 ||
        c.dac_channel != drivers::MCP4922::Channel::A ||
        static_cast<unsigned>(c.adc_channel) > 7 ||
        static_cast<unsigned>(c.dac.gain) > 1 ||
        static_cast<unsigned>(c.dac.buffering) > 1) {
        return false;
    }

    // Position conversion divides by these ranges/counts. Require a finite,
    // increasing DAC range and a real motor/microstep scale. The ADC slope may
    // be negative (inverted sensor response), but zero means uncalibrated here.
    // NaN/Inf are explicitly rejected because ordinary range comparisons alone
    // do not reliably reject NaN before converting floating values to integers.
    if (!std::isfinite(k.fast_min_um) || !std::isfinite(k.fast_max_um) ||
        !positive(k.fast_max_um - k.fast_min_um) ||
        !positive(k.slow_um_per_revolution) || k.motor_full_steps_per_revolution == 0 ||
        motion::Conversions::microstep_count(c.motor.microsteps) == 0 ||
        !std::isfinite(k.z_um_per_count) ||
        !std::isfinite(k.z_offset_um)) {
        return false;
    }

    // The selected Y origin is a physical DAC coordinate. It must itself be
    // reachable; run() then checks the entire origin-relative scan rectangle.
    uint16_t origin_code;
    if (!fast_code(c.fast_origin_um, origin_code)) { return false; }

    // Zero permits manual calibration commands; scan/move check their required
    // settling values before motion. Convert seconds
    // to whole microseconds only after checking they fit the uint32_t timers.
    // fast_settle_s must cover the full flyback as well as adjacent pixel moves.
    if ((!std::isfinite(c.fast_settle_s) || c.fast_settle_s < 0) || c.fast_settle_s > UINT32_MAX / 1e6 ||
        (!std::isfinite(c.slow_settle_s) || c.slow_settle_s < 0) || c.slow_settle_s > UINT32_MAX / 1e6) {
        return false;
    }

    // Travel is bounded relative to the current position at each scan start;
    // without homing/limit switches this cannot enforce absolute stage limits.
    // Zero travel permits fine-Z/ADC setup but disables Y moves and scans.
    // Even a one-point result needs one float each for X, Y, and Z. Larger grids
    // are checked against this budget in run(), before allocation or movement.
    if ((!std::isfinite(c.max_slow_travel_um) || c.max_slow_travel_um < 0) || c.max_result_bytes < 3 * sizeof(float)) {
        return false;
    }

    // Calibration math uses double, but returned arrays store float. Check both
    // ends of each linear range so conversion to float cannot produce infinity.
    // For Z, the endpoints are raw ADC counts 0 and 4095; a negative slope is OK.
    const double bound = std::numeric_limits<float>::max();
    if (std::abs(k.fast_min_um) > bound || std::abs(k.fast_max_um) > bound ||
        c.max_slow_travel_um > bound || std::abs(k.z_offset_um) > bound ||
        (m_units.adc_calibrated() && (!std::isfinite(z_um(drivers::MCP3208::kMaxCode)) ||
        std::abs(z_um(drivers::MCP3208::kMaxCode)) > bound))) {
        return false;
    }
    // All pins belong exclusively to one signal. Duplicating any pin could let
    // SPI initialization replace a motor output, or make an output drive DIAG.
    // Only LDAC and DIAG may be absent (-1). A signed wide type preserves both
    // that sentinel and invalid unsigned pin numbers without wrapping.
    // This checks GPIO range and collisions, not the board's physical wiring or
    // SPI pin-function mapping; those must match the selected peripheral.
    const int64_t pins[] = {
        c.dac.pin_sck, c.dac.pin_mosi, c.dac.pin_cs, c.dac.pin_ldac,
        c.adc.pin_sck, c.adc.pin_mosi, c.adc.pin_miso, c.adc.pin_cs,
        c.motor.pin_step, c.motor.pin_dir, c.motor.pin_en,
        c.motor.pin_ms1, c.motor.pin_ms2, c.motor.pin_diag
    };
    for (std::size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        if ((i == 3 || i == 13) && pins[i] == -1) { continue; }
        if (pins[i] < 0 || pins[i] >= NUM_BANK0_GPIOS) { return false; }
        for (std::size_t j = 0; j < i; ++j) {
            if (pins[i] == pins[j]) { return false; }
        }
    }
    return true;
}

bool Scanner::busy() {
    mutex_enter_blocking(&m_state_mutex);
    const bool value = m_busy;
    mutex_exit(&m_state_mutex);
    return value;
}

const char* Scanner::status_name(Status status) {
    switch (status) {
        case Status::Completed: return "completed";
        case Status::Busy: return "busy";
        case Status::InvalidConfiguration: return "invalid configuration";
        case Status::InvalidParameters: return "invalid parameters";
        case Status::ResolutionTooFine: return "resolution finer than hardware increment";
        case Status::MemoryLimit: return "result exceeds memory budget";
        case Status::AllocationFailed: return "allocation failed";
        case Status::TimingOverrun: return "acquisition timing overrun";
        case Status::Cancelled: return "cancelled";
        case Status::MotorDiagnostic: return "motor DIAG asserted";
        case Status::MotorRejected: return "motor rejected move";
    }
    return "unknown";
}

void Scanner::cancel() {
    mutex_enter_blocking(&m_state_mutex);
    if (m_busy) { m_cancel = true; }
    mutex_exit(&m_state_mutex);
}

bool Scanner::cancelled() {
    mutex_enter_blocking(&m_state_mutex);
    const bool value = m_cancel || (m_external_stop && m_external_stop->load());
    mutex_exit(&m_state_mutex);
    return value;
}

Scanner::Status Scanner::wait_until(absolute_time_t deadline) {
    do {
        if (cancelled()) { return Status::Cancelled; }
        if (m_motion->diag()) { return Status::MotorDiagnostic; }
        tight_loop_contents();
    } while (!time_reached(deadline));
    return Status::Completed;
}

bool Scanner::begin_operation(const std::atomic<bool>* stop) {
    mutex_enter_blocking(&m_state_mutex);
    if (m_busy) { mutex_exit(&m_state_mutex); return false; }
    m_busy = true;
    m_cancel = false;
    m_external_stop = stop;
    mutex_exit(&m_state_mutex);
    return true;
}
void Scanner::end_operation() {
    mutex_enter_blocking(&m_state_mutex);
    m_external_stop = nullptr;
    m_busy = false;
    mutex_exit(&m_state_mutex);
}
Scanner::Result Scanner::scan(const Parameters& parameters, const std::atomic<bool>* stop) {
    Result result;
    if (!begin_operation(stop)) { result.status = Status::Busy; return result; }
    if (m_configuration_status != Status::Completed) { result.status = m_configuration_status; }
    else { result = run(parameters); }
    end_operation();
    return result;
}

Scanner::Status Scanner::set_fine_z(double position, double& actual, const std::atomic<bool>* stop) {
    return set_dac(drivers::MCP4922::Channel::B, position, actual, stop);
}
Scanner::Status Scanner::set_fast_y(double position, double& actual, const std::atomic<bool>* stop) {
    return set_dac(drivers::MCP4922::Channel::A, position, actual, stop);
}
Scanner::Status Scanner::set_dac(drivers::MCP4922::Channel channel, double position,
                                double& actual, const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) { return Status::Busy; }
    Status status = m_configuration_status;
    uint16_t code = 0;
    if (status == Status::Completed && !m_units.dac_code(position, code)) {
        status = Status::InvalidParameters;
    }
    if (status == Status::Completed) { status = wait_until(get_absolute_time()); }
    if (status == Status::Completed) {
        m_dac->write(channel, code);
        actual = m_units.dac_um(code);
        // Completion acknowledges the DAC update, not mechanical settling.
        // The caller must allow the measured Z settling time before ADC reads.
    }
    end_operation();
    return status;
}
Scanner::Status Scanner::read_adc(uint16_t& raw, const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) { return Status::Busy; }
    Status status = m_configuration_status;
    if (status == Status::Completed) { status = wait_until(get_absolute_time()); }
    if (status == Status::Completed) { raw = m_adc->read(m_config.adc_channel); }
    end_operation();
    return status;
}
Scanner::Status Scanner::move_slow_to(int32_t target, uint32_t pps) {
    const auto cancelled_callback = [](void* self) { return static_cast<Scanner*>(self)->cancelled(); };
    using S = motion::MotionController::Status;
    switch (m_motion->move_to(target, pps, cancelled_callback, this)) {
        case S::Completed: return Status::Completed;
        case S::Cancelled: return Status::Cancelled;
        case S::Diagnostic: return Status::MotorDiagnostic;
        case S::Rejected: return Status::MotorRejected;
    }
    return Status::MotorRejected;
}
Scanner::Status Scanner::move_slow(double distance, double speed, double& actual,
                                  const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) { return Status::Busy; }
    actual = 0;
    Status status = m_configuration_status;
    int32_t pulses = 0;
    uint32_t pps = 0;
    if (status == Status::Completed &&
        (!positive(m_config.max_slow_travel_um) || !positive(m_config.slow_settle_s))) {
        status = Status::InvalidConfiguration;
    }
    if (status == Status::Completed &&
        (!m_units.slow_pulses(distance, pulses) || !m_units.slow_rate(speed, pps) ||
         std::abs(distance) > m_config.max_slow_travel_um ||
         std::abs(m_units.slow_um(pulses)) > m_config.max_slow_travel_um)) {
        status = Status::InvalidParameters;
    }
    if (status == Status::Completed) {
        const int32_t start = m_motion->position_pulses();
        const int64_t target = static_cast<int64_t>(start) + pulses;
        if (std::abs(target) > drivers::TMC2209::kMaxSteps) { status = Status::InvalidParameters; }
        else {
            status = move_slow_to(static_cast<int32_t>(target), pps);
            actual = m_units.slow_um(m_motion->position_pulses() - start);
            if (status == Status::Completed && pulses != 0) {
                status = wait_until(delayed_by_us(get_absolute_time(), m_slow_settle_us));
            }
        }
    }
    end_operation();
    return status;
}
Scanner::Status Scanner::move_xyz(double x, double y, double z, double speed,
                                 double (&actual)[3], const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) { return Status::Busy; }
    Status status = m_configuration_status;
    uint16_t y_code = 0, z_code = 0;
    int32_t target = 0;
    uint32_t pps = 0;
    if (status == Status::Completed &&
        (!positive(m_config.max_slow_travel_um) || !positive(m_config.slow_settle_s) ||
         !positive(m_config.fast_settle_s))) { status = Status::InvalidConfiguration; }
    if (status == Status::Completed &&
        (!m_units.dac_code(y, y_code) || !m_units.dac_code(z, z_code) ||
         !m_units.slow_pulses(x, target) || !m_units.slow_rate(speed, pps))) {
        status = Status::InvalidParameters;
    }
    if (status == Status::Completed) {
        const int64_t absolute = static_cast<int64_t>(m_motion->position_pulses()) + target;
        if (std::abs(absolute) > drivers::TMC2209::kMaxSteps ||
            std::abs(x) > m_config.max_slow_travel_um ||
            std::abs(m_units.slow_um(target)) > m_config.max_slow_travel_um) {
            status = Status::InvalidParameters;
        } else { target = static_cast<int32_t>(absolute); }
    }
    if (status == Status::Completed) { status = wait_until(get_absolute_time()); }
    if (status == Status::Completed) {
        // Validate every axis before changing any output. Y and Z share one
        // LDAC pulse; the motor follows at its requested independent speed.
        const int32_t start = m_motion->position_pulses();
        m_dac->write_dual(y_code, z_code);
        actual[1] = m_units.dac_um(y_code);
        actual[2] = m_units.dac_um(z_code);
        const auto dac_settled = delayed_by_us(get_absolute_time(), m_fast_settle_us);
        status = move_slow_to(target, pps);
        actual[0] = m_units.slow_um(m_motion->position_pulses() - start);
        if (status == Status::Completed) {
            const auto motor_settled = delayed_by_us(get_absolute_time(), m_slow_settle_us);
            status = wait_until(absolute_time_diff_us(dac_settled, motor_settled) >= 0
                ? motor_settled : dac_settled);
        }
    }
    end_operation();
    return status;
}

Scanner::Result Scanner::run(const Parameters& p) {
    Result r;
    // Raw ADC/manual fine-Z commands remain available before distance calibration.
    // Scanning requires measured ADC scale, mechanical settling, and travel bounds.
    if (!m_units.adc_calibrated() || !positive(m_config.fast_settle_s) ||
        !positive(m_config.slow_settle_s) || !positive(m_config.max_slow_travel_um)) {
        r.status = Status::InvalidConfiguration;
        return r;
    }
    // Reject invalid enum casts before allocating or touching the hardware.
    switch (p.origin) {
        case Origin::Center:
        case Origin::BottomLeft:
        case Origin::BottomRight:
        case Origin::TopLeft:
        case Origin::TopRight:
            break;
        default:
            return r;
    }
    if (!std::isfinite(p.y_extent_um) || p.y_extent_um < 0.0 ||
        !std::isfinite(p.x_extent_um) || !positive(p.y_resolution_um) ||
        !positive(p.x_resolution_um) || !positive(p.sweep_hz) ||
        !positive(p.slow_speed_um_s)) {
        return r;
    }
    // The selected point of the requested rectangle is the physical reference.
    // Corner names refer to min/max coordinates, not acquisition order. Thus a
    // negative X extent starts at the right and scans left for every origin mode.
    const double height = std::abs(p.x_extent_um);
    double y_min = 0.0;
    double x_min = 0.0;
    switch (p.origin) {
        case Origin::Center: y_min = -p.y_extent_um / 2; x_min = -height / 2; break;
        case Origin::BottomLeft: break;
        case Origin::BottomRight: x_min = -height; break;
        case Origin::TopLeft: y_min = -p.y_extent_um; break;
        case Origin::TopRight: y_min = -p.y_extent_um; x_min = -height; break;
    }
    const double y_start = m_config.fast_origin_um + y_min;
    const double y_end = m_config.fast_origin_um + (y_min + p.y_extent_um);
    const double x_start = p.x_extent_um < 0 ? x_min + height : x_min;
    const double x_end = p.x_extent_um < 0 ? x_min : x_min + height;
    uint16_t first_code, last_code;
    int32_t first_pulses, last_pulses;
    // Validate both ends, including the initial move from X=0. Limits refer to
    // physical displacement from the origin, not merely the distance between rows.
    if (!fast_code(y_start, first_code) || !fast_code(y_end, last_code) ||
        std::abs(x_start) > m_config.max_slow_travel_um ||
        std::abs(x_end) > m_config.max_slow_travel_um ||
        !slow_pulses(x_start, first_pulses) || !slow_pulses(x_end, last_pulses) ||
        std::abs(slow_um(first_pulses)) > m_config.max_slow_travel_um ||
        std::abs(slow_um(last_pulses)) > m_config.max_slow_travel_um) {
        return r;
    }
    uint32_t pps = 0;
    if (!m_units.slow_rate(p.slow_speed_um_s, pps)) { return r; }
    const double fast_lsb = (m_config.calibration.fast_max_um -
        m_config.calibration.fast_min_um) / drivers::MCP4922::kMaxCode;
    if ((p.y_extent_um > 0 && p.y_resolution_um < fast_lsb) ||
        (p.x_extent_um != 0 && p.x_resolution_um < m_units.um_per_pulse())) {
        r.status = Status::ResolutionTooFine;
        return r;
    }
    const std::size_t capacity = m_config.max_result_bytes / sizeof(float);
    if (!point_count(p.y_extent_um, p.y_resolution_um, capacity, r.columns) ||
        !point_count(std::abs(p.x_extent_um), p.x_resolution_um, capacity, r.rows) ||
        r.columns > capacity - r.rows ||
        r.rows > (capacity - r.columns - r.rows) / r.columns) {
        r.status = Status::MemoryLimit;
        return r;
    }
    const double slot_us = 1e6 / (p.sweep_hz * static_cast<double>(r.columns));
    // Leave time for acquisition + next DAC write + measured mechanical settling.
    // Wire time is only a lower bound. Runtime checks include actual SPI/software
    // overhead and reject an overrun instead of emitting a catch-up burst.
    const double adc_hz = std::clamp(m_config.adc.baudrate,
        drivers::MCP3208::kMinBaudrate, drivers::MCP3208::kMaxBaudrate);
    const double dac_hz = std::min(m_config.dac.baudrate, drivers::MCP4922::kMaxBaudrate);
    const double minimum_slot = m_fast_settle_us + 24e6 / adc_hz + 1 +
        16e6 / dac_hz + (m_config.dac.pin_ldac >= 0 ? 1 : 0);
    if (!std::isfinite(slot_us) || slot_us < minimum_slot ||
        1e6 / p.sweep_hz > UINT32_MAX) {
        r.status = Status::InvalidParameters;
        return r;
    }
    const std::size_t count = r.columns * r.rows;
    r.y_um.reset(new (std::nothrow) float[r.columns]);
    r.x_um.reset(new (std::nothrow) float[r.rows]);
    r.z_um.reset(new (std::nothrow) float[count]);
    if (!r.y_um || !r.x_um || !r.z_um) {
        r.status = Status::AllocationFailed;
        return r;
    }
    std::fill_n(r.z_um.get(), count, std::numeric_limits<float>::quiet_NaN());
    auto code_at = [&](std::size_t column) {
        uint16_t code = 0;
        // min only handles rounding at an exactly divisible endpoint.
        fast_code(std::min(y_end, y_start + column * p.y_resolution_um), code);
        return code;
    };
    auto pulses_at = [&](std::size_t row) {
        int32_t pulses = 0;
        slow_pulses(x_start + std::copysign(std::min(height,
            row * p.x_resolution_um), p.x_extent_um), pulses);
        return pulses;
    };
    for (std::size_t x = 0; x < r.columns; ++x) {
        r.y_um[x] = static_cast<float>(fast_um(code_at(x)) - m_config.fast_origin_um);
    }
    const int32_t scan_origin = m_motion->position_pulses();
    int32_t previous = 0;
    for (std::size_t y = 0; y < r.rows; ++y) {
        const int32_t target = pulses_at(y);
        if (std::abs(static_cast<int64_t>(scan_origin) + target) > drivers::TMC2209::kMaxSteps) {
            return r;
        }
        // A centered rectangle can cross zero, so the difference between two
        // individually valid positions need not fit a single driver move.
        const int64_t delta = static_cast<int64_t>(target) - previous;
        if (std::abs(delta) > drivers::TMC2209::kMaxSteps) { return r; }
        r.x_um[y] = static_cast<float>(slow_um(target));
        previous = target;
    }
    // All validation and allocation precede the first output command.
    r.status = wait_until(get_absolute_time());
    if (!r.completed()) { return r; }
    m_motion->clear_late();
    int32_t current_pulses = 0;
    // Shared by row positioning and the optional return. Targets are pulse
    // coordinates relative to scan entry, so returning to zero reverses the
    // emitted displacement exactly, without another micron-rounding operation.
    auto position_row = [&](int32_t target) -> Status {
        const auto absolute_target = static_cast<int32_t>(static_cast<int64_t>(scan_origin) + target);
        const Status status = move_slow_to(absolute_target, pps);
        current_pulses = m_motion->position_pulses() - scan_origin;
        r.final_x_um = slow_um(current_pulses);
        r.motor_was_late = m_motion->late();
        return status;
    };
    for (std::size_t row = 0; row < r.rows; ++row) {
        r.status = wait_until(get_absolute_time());
        if (!r.completed()) { return r; }
        // Initial positioning or unsampled flyback. The configured fast settling
        // time must include the full-span response; there is no position feedback.
        m_dac->write(m_config.dac_channel, code_at(0));
        const auto fast_settled = delayed_by_us(get_absolute_time(), m_fast_settle_us);
        const int32_t target = pulses_at(row);
        r.status = position_row(target);
        if (!r.completed()) { return r; }
        const auto slow_settled = delayed_by_us(get_absolute_time(), m_slow_settle_us);
        r.status = wait_until(absolute_time_diff_us(fast_settled, slow_settled) >= 0
            ? slow_settled : fast_settled);
        if (!r.completed()) { return r; }
        // First point is positioned and both axes have settled.
        const auto origin = get_absolute_time();
        for (std::size_t sample = 0; sample < r.columns; ++sample) {
            const std::size_t column = sample;
            const auto due = delayed_by_us(origin,
                static_cast<uint64_t>(std::llround((sample + 1) * slot_us)));
            r.status = wait_until(due);
            if (!r.completed()) { return r; }
            // Sample CURRENT position before commanding the NEXT position.
            const uint16_t raw = m_adc->read(m_config.adc_channel);
            r.z_um[row * r.columns + column] = static_cast<float>(z_um(raw));
            ++r.samples_acquired;
            if (absolute_time_diff_us(due, get_absolute_time()) >= slot_us) {
                r.status = Status::TimingOverrun;
                return r;
            }
            if (sample + 1 < r.columns) {
                r.status = wait_until(get_absolute_time());
                if (!r.completed()) { return r; }
                const std::size_t next_column = column + 1;
                m_dac->write(m_config.dac_channel, code_at(next_column));
                const auto settled = delayed_by_us(get_absolute_time(), m_fast_settle_us);
                const auto next_due = delayed_by_us(origin,
                    static_cast<uint64_t>(std::llround((sample + 2) * slot_us)));
                if (absolute_time_diff_us(settled, next_due) < 0) {
                    r.status = Status::TimingOverrun;
                    return r;
                }
            }
        }
    }
    // Check cancellation/DIAG again after the final ADC transaction before
    // starting any return. A failed acquisition never reaches this block.
    r.status = wait_until(get_absolute_time());
    if (!r.completed()) { return r; }
    if (p.return_to_origin && current_pulses != 0) {
        // Zero lies inside the validated travel bounds. Each endpoint is within
        // kMaxSteps of zero, so this return is also a valid single driver move.
        r.status = position_row(0);
        if (!r.completed()) { return r; }
        r.status = wait_until(delayed_by_us(get_absolute_time(), m_slow_settle_us));
    }
    return r;
}

} // namespace scan
