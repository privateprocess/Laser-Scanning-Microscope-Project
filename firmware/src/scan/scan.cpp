#include "scan.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <new>
#include "hardware/gpio.h"

namespace scan {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool positive(double value) { return std::isfinite(value) && value > 0.0; }

// Seconds that convert to whole microseconds in a uint32_t.
bool valid_seconds(double seconds) {
    return std::isfinite(seconds) && seconds >= 0.0 && seconds <= UINT32_MAX / 1e6;
}

uint32_t to_us(double seconds) { return static_cast<uint32_t>(std::ceil(seconds * 1e6)); }

// floor(extent / step) + 1 grid points, tolerant of round-off when the extent
// is an exact multiple. Fails (without overflow) if count >= limit.
bool point_count(double extent, double step, std::size_t limit, std::size_t& count) {
    const double intervals = extent / step;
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
    : m_config(config), m_units(config.calibration, config.stage_x_motor.microsteps) {
    // Validate before touching any GPIO/SPI, so a bad config cannot drive pins.
    if (!valid_config()) {
        return;
    }
    m_tracking_step_settle_us = to_us(config.tracking_step_settle_s);
    m_tracking_flyback_settle_us = to_us(config.tracking_flyback_settle_s);
    m_focus_settle_us = to_us(config.focus_settle_s);
    m_stage_x_settle_us = to_us(config.stage_x_settle_s);
    m_io_margin_us = to_us(config.io_margin_s);
    m_stage_x.reset(new (std::nothrow) motion::MotionController(config.stage_x_motor));
    m_dac.reset(new (std::nothrow) drivers::MCP4922(config.dac));
    m_adc.reset(new (std::nothrow) drivers::MCP3208(config.adc));
    m_configuration_status =
        m_stage_x && m_dac && m_adc ? Status::Completed : Status::AllocationFailed;
    if (m_configuration_status == Status::Completed) {
        // Start both coils at zero current. Left in its power-on shutdown
        // state, the DAC's 500 kOhm output load unbalances the driver board's
        // current pump and the coils draw an uncontrolled current.
        m_dac->write_dual(kCoilZeroCurrentCode, kCoilZeroCurrentCode);
        m_tracking_code = kCoilZeroCurrentCode;
        m_focus_code = kCoilZeroCurrentCode;
    }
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

    // Tracking must be calibrated and increase with code (the scan grid relies
    // on it). An uncalibrated focus only disables focus moves; a zero signal
    // slope only disables scanning.
    if (!positive(k.tracking.full_scale_um - k.tracking.zero_scale_um)) {
        return false;
    }
    if (motion::Conversions::microstep_count(c.stage_x_motor.microsteps) == 0 ||
        !positive(std::abs(m_units.um_per_pulse()))) {
        return false;
    }
    if (!std::isfinite(k.signal_per_count) || !std::isfinite(k.signal_offset)) {
        return false;
    }
    uint16_t origin_code;
    if (!m_units.dac_code(DacAxis::Tracking, c.tracking_origin_um, origin_code)) {
        return false;
    }

    if (!valid_seconds(c.tracking_step_settle_s) || !valid_seconds(c.tracking_flyback_settle_s) ||
        !valid_seconds(c.focus_settle_s) || !valid_seconds(c.stage_x_settle_s) ||
        !valid_seconds(c.io_margin_s) || c.io_margin_s <= 0.0) {
        return false;
    }

    // Power-on position (0) must lie inside the stage range.
    if (!std::isfinite(c.stage_x_min_um) || !std::isfinite(c.stage_x_max_um) ||
        c.stage_x_min_um > 0.0 || c.stage_x_max_um < 0.0) {
        return false;
    }

    // Even a one-point image needs one float each for X, tracking and signal.
    if (c.max_result_bytes < 3 * sizeof(float)) {
        return false;
    }

    // Image values are stored as float; make sure none can overflow.
    const double bound = std::numeric_limits<float>::max();
    if (std::abs(k.tracking.zero_scale_um) > bound || std::abs(k.tracking.full_scale_um) > bound ||
        std::abs(c.stage_x_min_um) > bound || std::abs(c.stage_x_max_um) > bound) {
        return false;
    }
    if (m_units.signal_calibrated()) {
        const double top = m_units.signal(drivers::MCP3208::kMaxCode);
        if (!std::isfinite(top) || std::abs(top) > bound || std::abs(k.signal_offset) > bound) {
            return false;
        }
    }

    // Every pin must be a real GPIO used by exactly one signal; only LDAC and
    // DIAG may be absent (-1). Whether the SPI pins match the chosen SPI
    // instance's pin mux is not checked.
    const auto& m = c.stage_x_motor;
    const int64_t pins[] = {
        c.dac.pin_sck, c.dac.pin_mosi, c.dac.pin_cs, c.dac.pin_ldac,
        c.adc.pin_sck, c.adc.pin_mosi, c.adc.pin_miso, c.adc.pin_cs,
        m.pin_step, m.pin_dir, m.pin_en, m.pin_ms1, m.pin_ms2, m.pin_diag,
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
        case Status::PositionUnknown: return "position unknown";
    }
    return "unknown";
}

// ---------------------------------------------------------------------------
// Operation state and cancellation
// ---------------------------------------------------------------------------

bool Scanner::busy() {
    return m_busy.load();
}

void Scanner::cancel() {
    // A cancel that races with the end of an operation is harmless: the next
    // operation clears m_cancel when it begins.
    if (m_busy.load()) {
        m_cancel.store(true);
    }
}

bool Scanner::cancelled() {
    const std::atomic<bool>* stop = m_external_stop.load();
    return m_cancel.load() || (stop && stop->load());
}

bool Scanner::begin_operation(const std::atomic<bool>* stop) {
    bool was_busy = false;
    if (!m_busy.compare_exchange_strong(was_busy, true)) {
        return false;
    }
    m_cancel.store(false);
    m_external_stop.store(stop);
    return true;
}

void Scanner::end_operation() {
    m_external_stop.store(nullptr);
    m_busy.store(false);
}

// Busy-wait until `deadline`, returning early on cancellation or motor DIAG.
// Always checks at least once, so a past deadline is a pure check.
Scanner::Status Scanner::wait_until(absolute_time_t deadline) {
    do {
        if (cancelled()) {
            return Status::Cancelled;
        }
        if (m_stage_x->diag()) {
            return Status::MotorDiagnostic;
        }
        tight_loop_contents();
    } while (!time_reached(deadline));
    return Status::Completed;
}

// ---------------------------------------------------------------------------
// Moves and readings
// ---------------------------------------------------------------------------

bool Scanner::stage_x_in_range(int64_t pulses) const {
    if (std::abs(pulses) > drivers::TMC2209::kMaxSteps) {
        return false;
    }
    const double um = m_units.stage_x_um(static_cast<int32_t>(pulses));
    return um >= m_config.stage_x_min_um && um <= m_config.stage_x_max_um;
}

void Scanner::write_tracking(uint16_t code) {
    m_dac->write(kTrackingChannel, code);
    m_tracking_code = code;
}

void Scanner::refresh_coils() {
    if (m_configuration_status == Status::Completed && m_tracking_code && m_focus_code) {
        m_dac->write_dual(*m_tracking_code, *m_focus_code);
    }
}

Scanner::Position Scanner::position() {
    Position p{kNaN, kNaN, kNaN};
    if (m_configuration_status != Status::Completed) {
        return p;
    }
    p.stage_x_um = m_units.stage_x_um(m_stage_x->position_pulses());
    if (m_tracking_code) {
        p.tracking_um = m_units.dac_um(DacAxis::Tracking, *m_tracking_code);
    }
    if (m_focus_code) {
        p.focus_um = m_units.dac_um(DacAxis::Focus, *m_focus_code);
    }
    return p;
}

Scanner::Status Scanner::move_stage_x_to(int32_t target, uint32_t pps) {
    const auto is_cancelled = [](void* self) { return static_cast<Scanner*>(self)->cancelled(); };
    using S = motion::MotionController::Status;
    switch (m_stage_x->move_to(target, pps, is_cancelled, this)) {
        case S::Completed: return Status::Completed;
        case S::Cancelled: return Status::Cancelled;
        case S::Diagnostic: return Status::MotorDiagnostic;
        case S::Rejected: return Status::MotorRejected;
    }
    return Status::MotorRejected;
}

Scanner::Status Scanner::move(const Move& request, Position& actual, const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) {
        actual = {kNaN, kNaN, kNaN};
        return Status::Busy;
    }
    Status status = m_configuration_status;

    // Resolve each requested axis to a hardware target, without moving anything.
    auto dac_target = [&](DacAxis axis, std::optional<double> value,
                          const std::optional<uint16_t>& current, std::optional<uint16_t>& code) {
        if (!value || status != Status::Completed) {
            return;
        }
        if (!m_units.dac_calibrated(axis)) {
            status = Status::InvalidConfiguration;
            return;
        }
        double target = *value;
        if (request.relative) {
            if (!current) {
                status = Status::PositionUnknown;
                return;
            }
            target += m_units.dac_um(axis, *current);
        }
        uint16_t result;
        if (!m_units.dac_code(axis, target, result)) {
            status = Status::InvalidParameters;
            return;
        }
        code = result;
    };
    std::optional<uint16_t> tracking_code, focus_code;
    dac_target(DacAxis::Tracking, request.tracking_um, m_tracking_code, tracking_code);
    dac_target(DacAxis::Focus, request.focus_um, m_focus_code, focus_code);

    int32_t stage_target = 0;
    uint32_t pps = 0;
    if (request.stage_x_um && status == Status::Completed) {
        if (!stage_x_enabled()) {
            status = Status::InvalidConfiguration;
        } else {
            const int32_t current = m_stage_x->position_pulses();
            int32_t pulses = 0;
            const bool converted = m_units.stage_x_pulses(*request.stage_x_um, pulses);
            const int64_t target = request.relative ? static_cast<int64_t>(current) + pulses : pulses;
            if (!converted || !stage_x_in_range(target) ||
                !m_units.stage_x_rate(request.stage_x_speed_um_s, pps)) {
                status = Status::InvalidParameters;
            } else {
                stage_target = static_cast<int32_t>(target);
            }
        }
    }
    if (status == Status::Completed) {
        status = check_interrupts();
    }

    if (status == Status::Completed) {
        // Coils first (latched together when both move), then the stage.
        auto settled = get_absolute_time();
        if (tracking_code && focus_code) {
            m_dac->write_dual(*tracking_code, *focus_code);  // A = tracking, B = focus
        } else if (tracking_code) {
            m_dac->write(kTrackingChannel, *tracking_code);
        } else if (focus_code) {
            m_dac->write(kFocusChannel, *focus_code);
        }
        if (tracking_code) {
            m_tracking_code = tracking_code;
            settled = later(settled, delayed_by_us(get_absolute_time(), m_tracking_flyback_settle_us));
        }
        if (focus_code) {
            m_focus_code = focus_code;
            settled = later(settled, delayed_by_us(get_absolute_time(), m_focus_settle_us));
        }
        if (request.stage_x_um && stage_target != m_stage_x->position_pulses()) {
            status = move_stage_x_to(stage_target, pps);
            settled = later(settled, delayed_by_us(get_absolute_time(), m_stage_x_settle_us));
        }
        if (status == Status::Completed) {
            status = wait_until(settled);
        }
    }
    actual = position();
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

    // --- Configuration needed for scanning ----------------------------------
    if (!m_units.signal_calibrated() || !positive(m_config.tracking_step_settle_s) ||
        !positive(m_config.tracking_flyback_settle_s) || !positive(m_config.stage_x_settle_s) ||
        !stage_x_enabled()) {
        r.status = Status::InvalidConfiguration;
        return r;
    }

    // --- Parameter validation -------------------------------------------------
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
    if (!std::isfinite(p.tracking_extent_um) || p.tracking_extent_um < 0.0 ||
        !std::isfinite(p.stage_x_extent_um) || !positive(p.tracking_step_um) ||
        !positive(p.stage_x_step_um) || !positive(p.sweep_hz) || !positive(p.stage_x_speed_um_s) ||
        (p.samples_per_point != -1 && p.samples_per_point < 1)) {
        return r;
    }
    uint32_t pps = 0;
    if (!m_units.stage_x_rate(p.stage_x_speed_um_s, pps)) {
        return r;
    }

    // --- Geometry ---------------------------------------------------------------
    // The origin selects which point of the requested rectangle sits at the
    // reference: stage X where the scan starts, tracking at tracking_origin_um.
    // A negative stage X extent scans right to left whatever the origin.
    const double width = std::abs(p.stage_x_extent_um);
    const double height = p.tracking_extent_um;
    double x_min = 0.0;
    double t_min = 0.0;
    switch (p.origin) {
        case Origin::Center: x_min = -width / 2; t_min = -height / 2; break;
        case Origin::BottomLeft: break;
        case Origin::BottomRight: x_min = -width; break;
        case Origin::TopLeft: t_min = -height; break;
        case Origin::TopRight: x_min = -width; t_min = -height; break;
    }
    const double t_start = m_config.tracking_origin_um + t_min;
    const double t_end = t_start + height;
    const double x_start = p.stage_x_extent_um < 0 ? x_min + width : x_min;

    uint16_t first_code, last_code;
    if (!m_units.dac_code(DacAxis::Tracking, t_start, first_code) ||
        !m_units.dac_code(DacAxis::Tracking, t_end, last_code)) {
        return r;
    }
    const auto& tracking = m_config.calibration.tracking;
    const double tracking_lsb =
        (tracking.full_scale_um - tracking.zero_scale_um) / drivers::MCP4922::kMaxCode;
    if ((height > 0 && p.tracking_step_um < tracking_lsb) ||
        (width > 0 && p.stage_x_step_um < std::abs(m_units.um_per_pulse()))) {
        r.status = Status::ResolutionTooFine;
        return r;
    }

    // Memory: rows + columns + rows * columns floats must fit the budget.
    const std::size_t capacity = m_config.max_result_bytes / sizeof(float);
    if (!point_count(height, p.tracking_step_um, capacity, r.columns) ||
        !point_count(width, p.stage_x_step_um, capacity, r.rows) ||
        r.columns > capacity - r.rows ||
        r.rows > (capacity - r.columns - r.rows) / r.columns) {
        r.status = Status::MemoryLimit;
        return r;
    }

    // --- Timing plan (integer microseconds, fixed before acquisition) ---------
    // Each point's dwell: DAC write | step settling | ADC window | margin.
    // Budgets use the SPI rates the SDK actually chose.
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
    const uint64_t sampling_offset = dac_budget + m_tracking_step_settle_us;
    const uint64_t reserved = sampling_offset + m_io_margin_us;

    const double row_period_us = 1e6 / p.sweep_hz;
    const double slot_us = row_period_us / static_cast<double>(r.columns);
    if (!std::isfinite(slot_us) || slot_us < 1 || !std::isfinite(row_period_us) ||
        row_period_us > UINT32_MAX) {
        return r;
    }
    const uint64_t point_us = static_cast<uint64_t>(std::floor(slot_us));
    if (point_us < reserved + adc_budget) {
        return r;  // sweep too fast for even one reading per point
    }
    const uint64_t window_us = point_us - reserved;
    const uint64_t max_samples = window_us / adc_budget;
    const uint64_t readings =
        p.samples_per_point == -1 ? max_samples : static_cast<uint64_t>(p.samples_per_point);
    if (readings > max_samples) {
        return r;  // an explicit count is never silently reduced
    }
    r.timing.readings_per_point = static_cast<uint32_t>(readings);

    // Row period split into per-point durations; error accumulators spread
    // the remainders so rows and sample spacing stay exact on average.
    const uint64_t row_us = static_cast<uint64_t>(std::llround(row_period_us));
    const uint64_t point_base_us = row_us / r.columns;
    const uint64_t point_remainder = row_us % r.columns;
    // Readings start evenly over the window, leaving one read budget at the
    // end; a single reading is centred.
    const uint64_t start_span = window_us - adc_budget;
    const uint64_t sample_gap = readings > 1 ? start_span / (readings - 1) : 0;
    const uint64_t sample_remainder = readings > 1 ? start_span % (readings - 1) : 0;

    // --- Allocation and coordinates ---------------------------------------------
    const std::size_t count = r.columns * r.rows;
    r.tracking_um.reset(new (std::nothrow) float[r.columns]);
    r.stage_x_um.reset(new (std::nothrow) float[r.rows]);
    r.signal.reset(new (std::nothrow) float[count]);
    if (!r.tracking_um || !r.stage_x_um || !r.signal) {
        r.status = Status::AllocationFailed;
        return r;
    }
    std::fill_n(r.signal.get(), count, std::numeric_limits<float>::quiet_NaN());

    auto code_at = [&](std::size_t column) {
        uint16_t code = 0;
        // min() only guards round-off at an exactly divisible endpoint.
        m_units.dac_code(DacAxis::Tracking, std::min(t_end, t_start + column * p.tracking_step_um), code);
        return code;
    };
    auto pulses_at = [&](std::size_t row) {  // relative to scan start
        int32_t pulses = 0;
        m_units.stage_x_pulses(
            x_start + std::copysign(std::min(width, row * p.stage_x_step_um), p.stage_x_extent_um),
            pulses);
        return pulses;
    };
    for (std::size_t column = 0; column < r.columns; ++column) {
        r.tracking_um[column] = static_cast<float>(
            m_units.dac_um(DacAxis::Tracking, code_at(column)) - m_config.tracking_origin_um);
    }
    const int32_t scan_origin = m_stage_x->position_pulses();
    for (std::size_t row = 0; row < r.rows; ++row) {
        const int32_t target = pulses_at(row);
        if (!stage_x_in_range(static_cast<int64_t>(scan_origin) + target)) {
            return r;  // rectangle leaves the stage range
        }
        r.stage_x_um[row] = static_cast<float>(m_units.stage_x_um(target));
    }

    // --- Acquisition --------------------------------------------------------------
    // Nothing has been output yet; everything above was validation.
    r.status = check_interrupts();
    if (!r.completed()) {
        return r;
    }
    m_stage_x->clear_late();
    int32_t current_pulses = 0;

    // Move stage X to a pulse position relative to the scan start.
    auto position_row = [&](int32_t target) -> Status {
        const auto absolute = static_cast<int32_t>(static_cast<int64_t>(scan_origin) + target);
        const Status status = move_stage_x_to(absolute, pps);
        current_pulses = m_stage_x->position_pulses() - scan_origin;
        r.final_stage_x_um = m_units.stage_x_um(current_pulses);
        r.motor_was_late = m_stage_x->late();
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

    const bool zigzag = m_config.sweep_pattern == SweepPattern::Zigzag;
    for (std::size_t row = 0; row < r.rows; ++row) {
        r.status = check_interrupts();
        if (!r.completed()) {
            return r;
        }
        const bool reverse = zigzag && row % 2 != 0;

        // Put tracking at the row start (full-span settling, overlapping the
        // stage move). Zigzag rows after the first already sit there.
        auto tracking_settled = get_absolute_time();
        if (row == 0 || !zigzag) {
            write_tracking(code_at(0));
            tracking_settled = delayed_by_us(get_absolute_time(), m_tracking_flyback_settle_us);
        }
        r.status = position_row(pulses_at(row));
        if (!r.completed()) {
            return r;
        }
        const auto stage_settled = delayed_by_us(get_absolute_time(), m_stage_x_settle_us);
        r.status = wait_until(later(tracking_settled, stage_settled));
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
            // of a row is already positioned and settled; its clock starts now.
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
                write_tracking(next_code);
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
            const float value = static_cast<float>(
                m_units.signal(static_cast<double>(sum) / static_cast<double>(readings)));
            if (timing_failed(TimingStage::PointEnd, point_start, duration)) {
                return r;
            }
            r.signal[row * r.columns + data_column] = value;
            ++r.samples_acquired;

            // Only the row's last point waits out its dwell here; the others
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

    // --- Optional return ------------------------------------------------------------
    r.status = check_interrupts();
    if (!r.completed()) {
        return r;
    }
    if (p.return_to_origin && current_pulses != 0) {
        r.status = position_row(0);
        if (!r.completed()) {
            return r;
        }
        r.status = wait_until(delayed_by_us(get_absolute_time(), m_stage_x_settle_us));
    }
    return r;
}

}  // namespace scan
