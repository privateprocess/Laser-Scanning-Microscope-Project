#include "scan.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <iterator>
#include <new>
#include "hardware/gpio.h"

namespace scan {

using DacAxis = motion::Conversions::DacAxis;

namespace {

bool positive(double value) { return std::isfinite(value) && value > 0.0; }

// A settling time in seconds that converts to whole microseconds in a uint32_t.
bool valid_seconds(double seconds) {
    return std::isfinite(seconds) && seconds >= 0.0 && seconds <= UINT32_MAX / 1e6;
}

uint32_t to_us(double seconds) { return static_cast<uint32_t>(std::ceil(seconds * 1e6)); }

// floor(extent / spacing) + 1 grid points, tolerant of round-off when the
// extent is an exact multiple. Fails (without overflow) if count >= limit.
bool point_count(double extent, double spacing, std::size_t limit, std::size_t& count) {
    const double intervals = extent / spacing;
    if (!std::isfinite(intervals) || intervals >= static_cast<double>(limit)) {
        return false;
    }
    const double nearest = std::round(intervals);
    const double tolerance = 8 * std::numeric_limits<double>::epsilon() * std::max(1.0, intervals);
    const double whole = std::abs(intervals - nearest) <= tolerance ? nearest : std::floor(intervals);
    if (whole >= static_cast<double>(limit)) {
        return false;
    }
    count = static_cast<std::size_t>(whole) + 1;
    return true;
}

absolute_time_t later(absolute_time_t a, absolute_time_t b) {
    return absolute_time_diff_us(a, b) >= 0 ? b : a;
}

}  // namespace

// ---------------------------------------------------------------------------
// Construction and configuration
// ---------------------------------------------------------------------------

Scanner::Scanner(const Config& config)
    : m_config(config), m_units(config.calibration, config.motor.microsteps) {
    mutex_init(&m_state_mutex);
    // Validate before touching any GPIO/SPI, so a bad config cannot drive pins.
    if (!valid_config()) {
        return;
    }
    m_fast_settle_us = to_us(config.fast_settle_s);
    m_fast_flyback_settle_us = to_us(config.fast_flyback_settle_s);
    m_fine_settle_us = to_us(config.fine_settle_s);
    m_slow_settle_us = to_us(config.slow_settle_s);
    m_io_margin_us = to_us(config.io_margin_s);
    m_motion.reset(new (std::nothrow) motion::MotionController(config.motor));
    m_dac.reset(new (std::nothrow) drivers::MCP4922(config.dac));
    m_adc.reset(new (std::nothrow) drivers::MCP3208(config.adc));
    m_configuration_status = m_motion && m_dac && m_adc ? Status::Completed : Status::AllocationFailed;
}

bool Scanner::valid_config() const {
    const auto& c = m_config;
    const auto& k = c.calibration;

    // Enums can hold arbitrary integers after a cast; reject those.
    if (c.sweep_pattern != SweepPattern::Flyback && c.sweep_pattern != SweepPattern::Zigzag) {
        return false;
    }
    if (static_cast<unsigned>(c.adc_channel) > 7 || static_cast<unsigned>(c.dac.gain) > 1 ||
        static_cast<unsigned>(c.dac.buffering) > 1) {
        return false;
    }

    // The DAC (16-bit frames) and ADC (8-bit frames) each configure their own
    // SPI peripheral once, so they cannot share one.
    if ((c.dac.spi != spi0 && c.dac.spi != spi1) || (c.adc.spi != spi0 && c.adc.spi != spi1) ||
        c.dac.spi == c.adc.spi) {
        return false;
    }
    if (c.dac.baudrate == 0 || c.adc.baudrate == 0) {
        return false;
    }

    // Y must be calibrated and increasing (the scan's resolution check relies
    // on it). Z may be left uncalibrated; Z/MOVE then report
    // InvalidConfiguration. A zero ADC slope means "uncalibrated" and only
    // disables scanning.
    if (!std::isfinite(k.dac_y.zero_scale_um) || !std::isfinite(k.dac_y.full_scale_um) ||
        !positive(k.dac_y.full_scale_um - k.dac_y.zero_scale_um)) {
        return false;
    }
    if (!positive(k.slow_um_per_revolution) || k.motor_full_steps_per_revolution == 0 ||
        motion::Conversions::microstep_count(c.motor.microsteps) == 0 ||
        !positive(std::abs(m_units.um_per_pulse()))) {
        return false;
    }
    if (!std::isfinite(k.z_um_per_count) || !std::isfinite(k.z_offset_um)) {
        return false;
    }

    // The Y origin must itself be reachable; run() checks each scan rectangle.
    uint16_t origin_code;
    if (!fast_code(c.fast_origin_um, origin_code)) {
        return false;
    }

    if (!valid_seconds(c.fast_settle_s) || !valid_seconds(c.fast_flyback_settle_s) ||
        !valid_seconds(c.fine_settle_s) || !valid_seconds(c.slow_settle_s) ||
        !valid_seconds(c.io_margin_s) || c.io_margin_s <= 0.0) {
        return false;
    }

    // Zero travel disables X moves and scans but still allows DAC/ADC setup.
    // Even a one-point image needs one float each for X, Y and Z.
    if (!std::isfinite(c.max_slow_travel_um) || c.max_slow_travel_um < 0 ||
        c.max_result_bytes < 3 * sizeof(float)) {
        return false;
    }

    // Image coordinates are stored as float; make sure none can overflow.
    const double bound = std::numeric_limits<float>::max();
    if (std::abs(k.dac_y.zero_scale_um) > bound || std::abs(k.dac_y.full_scale_um) > bound ||
        c.max_slow_travel_um > bound || std::abs(k.z_offset_um) > bound) {
        return false;
    }
    if (m_units.adc_calibrated()) {
        const double z_max = z_um(drivers::MCP3208::kMaxCode);
        if (!std::isfinite(z_max) || std::abs(z_max) > bound) {
            return false;
        }
    }

    // Every pin must be a real GPIO used by exactly one signal; only LDAC and
    // DIAG may be absent (-1). This does not check that the SPI pins match
    // the selected SPI instance's pin mux.
    const int64_t pins[] = {
        c.dac.pin_sck, c.dac.pin_mosi, c.dac.pin_cs, c.dac.pin_ldac,
        c.adc.pin_sck, c.adc.pin_mosi, c.adc.pin_miso, c.adc.pin_cs,
        c.motor.pin_step, c.motor.pin_dir, c.motor.pin_en,
        c.motor.pin_ms1, c.motor.pin_ms2, c.motor.pin_diag,
    };
    constexpr std::size_t kLdacIndex = 3, kDiagIndex = 13;
    for (std::size_t i = 0; i < std::size(pins); ++i) {
        if ((i == kLdacIndex || i == kDiagIndex) && pins[i] == -1) {
            continue;
        }
        if (pins[i] < 0 || pins[i] >= NUM_BANK0_GPIOS) {
            return false;
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (pins[i] == pins[j]) {
                return false;
            }
        }
    }
    return true;
}

const char* Scanner::timing_stage_name(TimingStage stage) {
    switch (stage) {
        case TimingStage::None: return "none";
        case TimingStage::PointStart: return "point_start";
        case TimingStage::DacUpdate: return "dac_update";
        case TimingStage::AdcStart: return "adc_start";
        case TimingStage::AdcRead: return "adc_read";
        case TimingStage::PointEnd: return "point_end";
    }
    return "unknown";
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

// ---------------------------------------------------------------------------
// Operation state and cancellation
// ---------------------------------------------------------------------------

bool Scanner::busy() {
    mutex_enter_blocking(&m_state_mutex);
    const bool value = m_busy;
    mutex_exit(&m_state_mutex);
    return value;
}

void Scanner::cancel() {
    mutex_enter_blocking(&m_state_mutex);
    if (m_busy) {
        m_cancel = true;
    }
    mutex_exit(&m_state_mutex);
}

bool Scanner::cancelled() {
    mutex_enter_blocking(&m_state_mutex);
    const bool value = m_cancel || (m_external_stop && m_external_stop->load());
    mutex_exit(&m_state_mutex);
    return value;
}

bool Scanner::begin_operation(const std::atomic<bool>* stop) {
    mutex_enter_blocking(&m_state_mutex);
    const bool was_busy = m_busy;
    if (!was_busy) {
        m_busy = true;
        m_cancel = false;
        m_external_stop = stop;
    }
    mutex_exit(&m_state_mutex);
    return !was_busy;
}

void Scanner::end_operation() {
    mutex_enter_blocking(&m_state_mutex);
    m_external_stop = nullptr;
    m_busy = false;
    mutex_exit(&m_state_mutex);
}

// Busy-wait until `deadline`, returning early on cancellation or motor DIAG.
// Always checks at least once, so a deadline in the past is a pure check.
Scanner::Status Scanner::wait_until(absolute_time_t deadline) {
    do {
        if (cancelled()) {
            return Status::Cancelled;
        }
        if (m_motion->diag()) {
            return Status::MotorDiagnostic;
        }
        tight_loop_contents();
    } while (!time_reached(deadline));
    return Status::Completed;
}

// ---------------------------------------------------------------------------
// Manual operations
// ---------------------------------------------------------------------------

Scanner::Status Scanner::set_fine_z(double position, double& actual, const std::atomic<bool>* stop) {
    return set_dac(kFineChannel, position, actual, stop);
}

Scanner::Status Scanner::set_fast_y(double position, double& actual, const std::atomic<bool>* stop) {
    return set_dac(kFastChannel, position, actual, stop);
}

Scanner::Status Scanner::set_dac(drivers::MCP4922::Channel channel, double position,
                                 double& actual, const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) {
        return Status::Busy;
    }
    const DacAxis axis = channel == kFastChannel ? DacAxis::Y : DacAxis::Z;
    uint16_t code = 0;
    Status status = m_configuration_status;
    if (status == Status::Completed && !m_units.dac_calibrated(axis)) {
        status = Status::InvalidConfiguration;
    }
    if (status == Status::Completed && !m_units.dac_code(axis, position, code)) {
        status = Status::InvalidParameters;
    }
    if (status == Status::Completed) {
        status = check_interrupts();
    }
    if (status == Status::Completed) {
        m_dac->write(channel, code);
        actual = m_units.dac_um(axis, code);
    }
    end_operation();
    return status;
}

Scanner::Status Scanner::read_adc(uint16_t& raw, const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) {
        return Status::Busy;
    }
    Status status = m_configuration_status;
    if (status == Status::Completed) {
        status = check_interrupts();
    }
    if (status == Status::Completed) {
        raw = m_adc->read(m_config.adc_channel);
    }
    end_operation();
    return status;
}

Scanner::Status Scanner::move_slow_to(int32_t target, uint32_t pps) {
    const auto is_cancelled = [](void* self) { return static_cast<Scanner*>(self)->cancelled(); };
    using S = motion::MotionController::Status;
    switch (m_motion->move_to(target, pps, is_cancelled, this)) {
        case S::Completed: return Status::Completed;
        case S::Cancelled: return Status::Cancelled;
        case S::Diagnostic: return Status::MotorDiagnostic;
        case S::Rejected: return Status::MotorRejected;
    }
    return Status::MotorRejected;
}

Scanner::Status Scanner::move_slow(double distance, double speed, double& actual,
                                   const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) {
        return Status::Busy;
    }
    actual = 0;
    int32_t pulses = 0;
    uint32_t pps = 0;
    Status status = m_configuration_status;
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
    const int32_t start = m_motion ? m_motion->position_pulses() : 0;
    const int64_t target = static_cast<int64_t>(start) + pulses;
    if (status == Status::Completed && std::abs(target) > drivers::TMC2209::kMaxSteps) {
        status = Status::InvalidParameters;
    }
    if (status == Status::Completed) {
        status = move_slow_to(static_cast<int32_t>(target), pps);
        actual = m_units.slow_um(m_motion->position_pulses() - start);
        if (status == Status::Completed && pulses != 0) {
            status = wait_until(delayed_by_us(get_absolute_time(), m_slow_settle_us));
        }
    }
    end_operation();
    return status;
}

Scanner::Status Scanner::move_xyz(double x, double y, double z, double speed,
                                  double (&actual)[3], const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) {
        return Status::Busy;
    }
    uint16_t y_code = 0, z_code = 0;
    int32_t pulses = 0;
    uint32_t pps = 0;
    Status status = m_configuration_status;
    if (status == Status::Completed &&
        (!positive(m_config.max_slow_travel_um) || !positive(m_config.slow_settle_s) ||
         !positive(m_config.fast_flyback_settle_s) || !positive(m_config.fine_settle_s) ||
         !m_units.dac_calibrated(DacAxis::Z))) {
        status = Status::InvalidConfiguration;
    }
    if (status == Status::Completed &&
        (!m_units.dac_code(DacAxis::Y, y, y_code) || !m_units.dac_code(DacAxis::Z, z, z_code) ||
         !m_units.slow_pulses(x, pulses) || !m_units.slow_rate(speed, pps) ||
         std::abs(x) > m_config.max_slow_travel_um ||
         std::abs(m_units.slow_um(pulses)) > m_config.max_slow_travel_um)) {
        status = Status::InvalidParameters;
    }
    const int32_t start = m_motion ? m_motion->position_pulses() : 0;
    const int64_t target = static_cast<int64_t>(start) + pulses;
    if (status == Status::Completed && std::abs(target) > drivers::TMC2209::kMaxSteps) {
        status = Status::InvalidParameters;
    }
    if (status == Status::Completed) {
        status = check_interrupts();
    }
    // Everything is validated before any output changes.
    if (status == Status::Completed) {
        m_dac->write_dual(y_code, z_code);  // channel A = Y, B = Z
        actual[1] = m_units.dac_um(DacAxis::Y, y_code);
        actual[2] = m_units.dac_um(DacAxis::Z, z_code);
        const auto dac_settled =
            delayed_by_us(get_absolute_time(), std::max(m_fast_flyback_settle_us, m_fine_settle_us));
        status = move_slow_to(static_cast<int32_t>(target), pps);
        actual[0] = m_units.slow_um(m_motion->position_pulses() - start);
        if (status == Status::Completed) {
            const auto motor_settled = delayed_by_us(get_absolute_time(), m_slow_settle_us);
            status = wait_until(later(dac_settled, motor_settled));
        }
    }
    end_operation();
    return status;
}

// ---------------------------------------------------------------------------
// Raster scan
// ---------------------------------------------------------------------------

Scanner::Result Scanner::scan(const Parameters& parameters, const std::atomic<bool>* stop) {
    Result result;
    if (!begin_operation(stop)) {
        result.status = Status::Busy;
        return result;
    }
    if (m_configuration_status != Status::Completed) {
        result.status = m_configuration_status;
    } else {
        result = run(parameters);
    }
    end_operation();
    return result;
}

Scanner::Result Scanner::run(const Parameters& p) {
    Result r;  // status defaults to InvalidParameters for the early returns

    // --- Configuration needed for scanning (beyond the base config) --------
    if (!m_units.adc_calibrated() || !positive(m_config.fast_settle_s) ||
        !positive(m_config.fast_flyback_settle_s) || !positive(m_config.slow_settle_s) ||
        !positive(m_config.max_slow_travel_um)) {
        r.status = Status::InvalidConfiguration;
        return r;
    }

    // --- Parameter validation ----------------------------------------------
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
    if (!std::isfinite(p.y_extent_um) || p.y_extent_um < 0.0 || !std::isfinite(p.x_extent_um) ||
        !positive(p.y_resolution_um) || !positive(p.x_resolution_um) || !positive(p.sweep_hz) ||
        !positive(p.slow_speed_um_s) || (p.samples_per_point != -1 && p.samples_per_point < 1)) {
        return r;
    }

    // --- Geometry ------------------------------------------------------------
    // The origin selects which point of the requested rectangle sits at the
    // reference position (X at scan entry, Y at fast_origin_um). A negative X
    // extent scans right to left whatever the origin.
    const double width = std::abs(p.x_extent_um);
    double x_min = 0.0;
    double y_min = 0.0;
    switch (p.origin) {
        case Origin::Center: x_min = -width / 2; y_min = -p.y_extent_um / 2; break;
        case Origin::BottomLeft: break;
        case Origin::BottomRight: x_min = -width; break;
        case Origin::TopLeft: y_min = -p.y_extent_um; break;
        case Origin::TopRight: x_min = -width; y_min = -p.y_extent_um; break;
    }
    const double y_start = m_config.fast_origin_um + y_min;
    const double y_end = y_start + p.y_extent_um;
    const double x_start = p.x_extent_um < 0 ? x_min + width : x_min;
    const double x_end = p.x_extent_um < 0 ? x_min : x_min + width;

    const double travel = m_config.max_slow_travel_um;
    uint16_t first_code, last_code;
    int32_t first_pulses, last_pulses;
    if (!fast_code(y_start, first_code) || !fast_code(y_end, last_code) ||
        std::abs(x_start) > travel || std::abs(x_end) > travel ||
        !slow_pulses(x_start, first_pulses) || !slow_pulses(x_end, last_pulses) ||
        std::abs(slow_um(first_pulses)) > travel || std::abs(slow_um(last_pulses)) > travel) {
        return r;
    }
    uint32_t pps = 0;
    if (!m_units.slow_rate(p.slow_speed_um_s, pps)) {
        return r;
    }
    const double fast_lsb = (m_config.calibration.dac_y.full_scale_um -
                             m_config.calibration.dac_y.zero_scale_um) / drivers::MCP4922::kMaxCode;
    if ((p.y_extent_um > 0 && p.y_resolution_um < fast_lsb) ||
        (p.x_extent_um != 0 && p.x_resolution_um < std::abs(m_units.um_per_pulse()))) {
        r.status = Status::ResolutionTooFine;
        return r;
    }

    // Memory: rows + columns + rows * columns floats must fit the budget.
    const std::size_t capacity = m_config.max_result_bytes / sizeof(float);
    if (!point_count(p.y_extent_um, p.y_resolution_um, capacity, r.columns) ||
        !point_count(width, p.x_resolution_um, capacity, r.rows) ||
        r.columns > capacity - r.rows ||
        r.rows > (capacity - r.columns - r.rows) / r.columns) {
        r.status = Status::MemoryLimit;
        return r;
    }

    // --- Timing plan (all integer microseconds, fixed before acquisition) ----
    // Each point's dwell is: DAC write | small-step settling | ADC window |
    // bookkeeping margin. Budgets use the SPI rates the SDK actually chose.
    const double adc_hz = spi_get_baudrate(m_config.adc.spi);
    const double dac_hz = spi_get_baudrate(m_config.dac.spi);
    if (adc_hz <= 0 || dac_hz <= 0) {
        r.status = Status::InvalidConfiguration;
        return r;
    }
    // 24 clocks + 1 us CS-high per ADC read; 16 clocks (+1 us LDAC pulse) per DAC write.
    const uint64_t adc_budget = static_cast<uint64_t>(std::ceil(24e6 / adc_hz)) + 1 + m_io_margin_us;
    const uint64_t dac_budget = static_cast<uint64_t>(std::ceil(16e6 / dac_hz)) +
                                (m_config.dac.pin_ldac >= 0 ? 1 : 0) + m_io_margin_us;
    const uint64_t sampling_offset = dac_budget + m_fast_settle_us;
    const uint64_t reserved = sampling_offset + m_io_margin_us;

    const double row_period_us = 1e6 / p.sweep_hz;
    const double slot_us = row_period_us / static_cast<double>(r.columns);
    if (!std::isfinite(slot_us) || slot_us < 1 || !std::isfinite(row_period_us) ||
        row_period_us > UINT32_MAX) {
        return r;
    }
    const uint64_t point_us = static_cast<uint64_t>(std::floor(slot_us));
    if (point_us < reserved + adc_budget) {
        return r;  // sweep too fast to fit even one reading per point
    }
    const uint64_t window_us = point_us - reserved;
    const uint64_t max_samples = window_us / adc_budget;
    const uint64_t readings =
        p.samples_per_point == -1 ? max_samples : static_cast<uint64_t>(p.samples_per_point);
    if (readings > max_samples) {
        return r;  // an explicit count is never silently reduced
    }
    r.timing.readings_per_point = static_cast<uint32_t>(readings);

    // Row period split into per-point durations; the remainder is spread with
    // an error accumulator so rows keep exactly the requested period.
    const uint64_t row_us = static_cast<uint64_t>(std::llround(row_period_us));
    const uint64_t point_base_us = row_us / r.columns;
    const uint64_t point_remainder = row_us % r.columns;
    // ADC start times are spread evenly over the window, leaving one full read
    // budget at the end. A single reading is centred.
    const uint64_t start_span = window_us - adc_budget;
    const uint64_t sample_gap = readings > 1 ? start_span / (readings - 1) : 0;
    const uint64_t sample_remainder = readings > 1 ? start_span % (readings - 1) : 0;

    // --- Allocation and coordinates -------------------------------------------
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
        // min() only guards round-off at an exactly divisible endpoint.
        fast_code(std::min(y_end, y_start + column * p.y_resolution_um), code);
        return code;
    };
    auto pulses_at = [&](std::size_t row) {
        int32_t pulses = 0;
        slow_pulses(x_start + std::copysign(std::min(width, row * p.x_resolution_um), p.x_extent_um),
                    pulses);
        return pulses;  // relative to scan entry
    };
    for (std::size_t column = 0; column < r.columns; ++column) {
        r.y_um[column] = static_cast<float>(fast_um(code_at(column)) - m_config.fast_origin_um);
    }
    const int32_t scan_origin = m_motion->position_pulses();
    int32_t previous = 0;
    for (std::size_t row = 0; row < r.rows; ++row) {
        const int32_t target = pulses_at(row);
        // Each absolute target and each row-to-row move must fit the driver.
        if (std::abs(static_cast<int64_t>(scan_origin) + target) > drivers::TMC2209::kMaxSteps ||
            std::abs(static_cast<int64_t>(target) - previous) > drivers::TMC2209::kMaxSteps) {
            return r;
        }
        r.x_um[row] = static_cast<float>(slow_um(target));
        previous = target;
    }

    // --- Acquisition ------------------------------------------------------------
    // Nothing has been output yet; everything above was validation.
    r.status = check_interrupts();
    if (!r.completed()) {
        return r;
    }
    m_motion->clear_late();
    int32_t current_pulses = 0;

    // Move X to a pulse position relative to scan entry (also used to return).
    auto position_row = [&](int32_t target) -> Status {
        const auto absolute = static_cast<int32_t>(static_cast<int64_t>(scan_origin) + target);
        const Status status = move_slow_to(absolute, pps);
        current_pulses = m_motion->position_pulses() - scan_origin;
        r.final_x_um = slow_um(current_pulses);
        r.motor_was_late = m_motion->late();
        return status;
    };
    // Record and report a missed deadline.
    auto timing_failed = [&](TimingStage stage, absolute_time_t start, uint64_t budget) {
        const auto elapsed = static_cast<uint64_t>(absolute_time_diff_us(start, get_absolute_time()));
        if (elapsed <= budget) {
            return false;
        }
        r.status = Status::TimingOverrun;
        r.timing.stage = stage;
        r.timing.budget_us = budget;
        r.timing.elapsed_us = elapsed;
        return true;
    };

    for (std::size_t row = 0; row < r.rows; ++row) {
        r.status = check_interrupts();
        if (!r.completed()) {
            return r;
        }
        const bool zigzag = m_config.sweep_pattern == SweepPattern::Zigzag;
        const bool reverse = zigzag && row % 2 != 0;

        // Put Y at the row start (full-span settling, overlapping the X move).
        // Zigzag rows after the first already sit at their starting endpoint.
        auto fast_settled = get_absolute_time();
        if (row == 0 || !zigzag) {
            m_dac->write(kFastChannel, code_at(0));
            fast_settled = delayed_by_us(get_absolute_time(), m_fast_flyback_settle_us);
        }
        r.status = position_row(pulses_at(row));
        if (!r.completed()) {
            return r;
        }
        const auto slow_settled = delayed_by_us(get_absolute_time(), m_slow_settle_us);
        r.status = wait_until(later(fast_settled, slow_settled));
        if (!r.completed()) {
            return r;
        }

        uint64_t point_error = r.columns / 2;  // rounds row boundaries to nearest us
        absolute_time_t point_start = nil_time;
        for (std::size_t column = 0; column < r.columns; ++column) {
            const std::size_t data_column = reverse ? r.columns - 1 - column : column;
            uint64_t duration = point_base_us;
            point_error += point_remainder;
            if (point_error >= r.columns) {
                ++duration;
                point_error -= r.columns;
            }
            // Prepare everything before this point's deadline. The first point
            // of a row is already positioned and settled, so its clock starts now.
            const uint16_t next_code = column != 0 ? code_at(data_column) : 0;
            uint64_t sum = 0;
            uint64_t offset = readings == 1 ? start_span / 2 : 0;
            uint64_t sample_error = 0;
            r.timing.readings_completed = 0;
            if (column == 0) {
                point_start = get_absolute_time();
            }
            const auto point_end = delayed_by_us(point_start, duration);
            const auto sampling_start = delayed_by_us(point_start, sampling_offset);

            if (column != 0) {
                r.status = wait_until(point_start);
                if (!r.completed()) {
                    return r;
                }
                if (timing_failed(TimingStage::PointStart, point_start, m_io_margin_us)) {
                    return r;
                }
                m_dac->write(kFastChannel, next_code);
                if (timing_failed(TimingStage::DacUpdate, point_start, dac_budget)) {
                    return r;
                }
            }

            for (uint64_t i = 0; i < readings; ++i) {
                const auto due = delayed_by_us(sampling_start, offset);
                r.status = wait_until(due);
                if (!r.completed()) {
                    return r;
                }
                if (timing_failed(TimingStage::AdcStart, due, m_io_margin_us)) {
                    return r;
                }
                sum += m_adc->read(m_config.adc_channel);
                ++r.timing.readings_completed;
                if (timing_failed(TimingStage::AdcRead, due, adc_budget)) {
                    return r;
                }
                offset += sample_gap;
                sample_error += sample_remainder;
                if (readings > 1 && sample_error >= readings - 1) {
                    ++offset;
                    sample_error -= readings - 1;
                }
            }

            // Store only complete, on-time averages; anything else stays NaN.
            const float z = static_cast<float>(
                m_units.adc_um(static_cast<double>(sum) / static_cast<double>(readings)));
            if (timing_failed(TimingStage::PointEnd, point_start, duration)) {
                return r;
            }
            r.z_um[row * r.columns + data_column] = z;
            ++r.samples_acquired;

            // Only the last point of a row waits out its dwell here; others
            // go straight on to prepare the next point before this deadline.
            if (column + 1 == r.columns) {
                r.status = wait_until(point_end);
                if (!r.completed()) {
                    return r;
                }
                if (timing_failed(TimingStage::PointEnd, point_end, m_io_margin_us)) {
                    return r;
                }
            }
            point_start = point_end;
        }
    }

    // --- Optional return ------------------------------------------------------
    r.status = check_interrupts();
    if (!r.completed()) {
        return r;
    }
    if (p.return_to_origin && current_pulses != 0) {
        r.status = position_row(0);
        if (!r.completed()) {
            return r;
        }
        r.status = wait_until(delayed_by_us(get_absolute_time(), m_slow_settle_us));
    }
    return r;
}

}  // namespace scan
