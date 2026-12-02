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
constexpr float kFloatNaN = std::numeric_limits<float>::quiet_NaN();
constexpr double kMinSamplerHz = 100.0;
constexpr double kMaxSamplerHz = 20000.0;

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

bool finite_gains(const servo::FocusServo::Gains& g) {
    return std::isfinite(g.kp) && std::isfinite(g.ki) && std::isfinite(g.kd) &&
           std::isfinite(g.setpoint) && std::isfinite(g.lost) && g.lost >= 0.0f;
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
    if (!m_stage_x || !m_dac || !m_adc) {
        m_configuration_status = Status::AllocationFailed;
        return;
    }

    servo::FocusServo::Config servo_config;
    servo_config.channel = config.adc_channel;
    servo_config.period_us = static_cast<uint32_t>(std::lround(1e6 / config.sampler_hz));
    servo_config.min_code = 0;
    servo_config.max_code = drivers::MCP4922::kMaxCode;
    uint16_t a = 0;
    uint16_t b = 0;
    if (m_units.dac_code(DacAxis::Focus, config.focus_servo_min_um, a) &&
        m_units.dac_code(DacAxis::Focus, config.focus_servo_max_um, b)) {
        servo_config.min_code = std::min(a, b);
        servo_config.max_code = std::max(a, b);
    }
    servo_config.lost_ticks = config.focus_lost_ticks;
    servo_config.gains = config.focus_gains;
    m_servo.reset(new (std::nothrow)
                      servo::FocusServo(*m_adc, *m_dac, servo_config, kCoilZeroCurrentCode));
    if (!m_servo) {
        m_configuration_status = Status::AllocationFailed;
        return;
    }
    m_configuration_status = Status::Completed;

    // Start both coils at zero current. Left in its power-on shutdown state,
    // the DAC's 500 kOhm output load unbalances the driver board's current
    // pump and the coils draw an uncontrolled current.
    m_servo->set_coils(kCoilZeroCurrentCode, kCoilZeroCurrentCode);
    m_tracking_code.store(kCoilZeroCurrentCode);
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
    // on it). An uncalibrated focus only disables focus moves and the lock; a
    // zero signal slope only disables scanning.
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

    // Sampler and servo.
    if (!std::isfinite(c.sampler_hz) || c.sampler_hz < kMinSamplerHz ||
        c.sampler_hz > kMaxSamplerHz || c.focus_lost_ticks == 0 || !finite_gains(c.focus_gains)) {
        return false;
    }
    if (m_units.dac_calibrated(DacAxis::Focus)) {
        uint16_t code;
        if (!(c.focus_servo_min_um < c.focus_servo_max_um) ||
            !m_units.dac_code(DacAxis::Focus, c.focus_servo_min_um, code) ||
            !m_units.dac_code(DacAxis::Focus, c.focus_servo_max_um, code)) {
            return false;
        }
    }

    // Power-on position (0) must lie inside the stage range.
    if (!std::isfinite(c.stage_x_min_um) || !std::isfinite(c.stage_x_max_um) ||
        c.stage_x_min_um > 0.0 || c.stage_x_max_um < 0.0) {
        return false;
    }

    // Even a one-point image needs one float each for X, tracking, signal and focus.
    if (c.max_result_bytes < 4 * sizeof(float)) {
        return false;
    }

    // Image values are stored as float; make sure none can overflow.
    const double bound = std::numeric_limits<float>::max();
    if (std::abs(k.tracking.zero_scale_um) > bound || std::abs(k.tracking.full_scale_um) > bound ||
        std::abs(k.focus.zero_scale_um) > bound || std::abs(k.focus.full_scale_um) > bound ||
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

bool Scanner::start_sampler() {
    return m_servo && m_servo->start();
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
        case Status::FocusLost: return "focus lock lost";
        case Status::FocusLocked: return "focus is locked";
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
// Coils, lock and readings
// ---------------------------------------------------------------------------

bool Scanner::stage_x_in_range(int64_t pulses) const {
    if (std::abs(pulses) > drivers::TMC2209::kMaxSteps) {
        return false;
    }
    const double um = m_units.stage_x_um(static_cast<int32_t>(pulses));
    return um >= m_config.stage_x_min_um && um <= m_config.stage_x_max_um;
}

void Scanner::write_tracking(uint16_t code) {
    servo::Critical critical;
    m_dac->write(kTrackingChannel, code);
    m_tracking_code.store(code);
}

void Scanner::refresh_coils() {
    if (m_configuration_status != Status::Completed || m_tracking_code.load() < 0) {
        return;
    }
    servo::Critical critical;
    const auto tracking = static_cast<uint16_t>(m_tracking_code.load());
    if (m_servo->locked()) {
        m_dac->write(kTrackingChannel, tracking);  // the servo keeps writing focus
    } else {
        m_dac->write_dual(tracking, m_servo->focus_code());
    }
}

Scanner::Status Scanner::lock_focus() {
    if (m_configuration_status != Status::Completed) {
        return m_configuration_status;
    }
    if (!m_units.dac_calibrated(DacAxis::Focus) || !m_servo->running()) {
        return Status::InvalidConfiguration;
    }
    m_servo->lock();
    return Status::Completed;
}

void Scanner::unlock_focus() {
    if (m_servo) {
        m_servo->unlock();
    }
}

Scanner::Position Scanner::position() {
    Position p{kNaN, kNaN, kNaN};
    if (m_configuration_status != Status::Completed) {
        return p;
    }
    p.stage_x_um = m_units.stage_x_um(m_stage_x->position_pulses());
    const int32_t tracking = m_tracking_code.load();
    if (tracking >= 0) {
        p.tracking_um = m_units.dac_um(DacAxis::Tracking, tracking);
    }
    p.focus_um = m_units.dac_um(DacAxis::Focus, m_servo->focus_code());
    return p;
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
        if (m_servo->running()) {
            // Wait for a fresh reading rather than returning a stale one.
            const uint32_t seen = m_servo->ticks();
            while (m_servo->ticks() == seen && status == Status::Completed) {
                status = check_interrupts();
            }
            raw = m_servo->last_fes();
        } else {
            servo::Critical critical;
            raw = m_adc->read(m_config.adc_channel);
        }
    }
    end_operation();
    return status;
}

// ---------------------------------------------------------------------------
// Moves
// ---------------------------------------------------------------------------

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
    auto dac_target = [&](DacAxis axis, std::optional<double> value, int32_t current,
                          std::optional<uint16_t>& code) {
        if (!value || status != Status::Completed) {
            return;
        }
        if (!m_units.dac_calibrated(axis)) {
            status = Status::InvalidConfiguration;
            return;
        }
        double target = *value;
        if (request.relative) {
            if (current < 0) {
                status = Status::PositionUnknown;
                return;
            }
            target += m_units.dac_um(axis, current);
        }
        uint16_t result;
        if (!m_units.dac_code(axis, target, result)) {
            status = Status::InvalidParameters;
            return;
        }
        code = result;
    };
    std::optional<uint16_t> tracking_code, focus_code;
    if (status == Status::Completed) {
        dac_target(DacAxis::Tracking, request.tracking_um, m_tracking_code.load(), tracking_code);
        dac_target(DacAxis::Focus, request.focus_um, m_servo->focus_code(), focus_code);
        if (focus_code && m_servo->locked()) {
            status = Status::FocusLocked;
        }
    }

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
        if (focus_code) {
            const auto tracking = tracking_code.value_or(
                static_cast<uint16_t>(std::max<int32_t>(m_tracking_code.load(), 0)));
            if (!m_servo->set_coils(tracking, *focus_code)) {
                status = Status::FocusLocked;  // locked since the check above
            } else {
                m_tracking_code.store(tracking);
            }
        } else if (tracking_code) {
            write_tracking(*tracking_code);
        }
        if (status == Status::Completed && tracking_code) {
            settled = later(settled, delayed_by_us(get_absolute_time(), m_tracking_flyback_settle_us));
        }
        if (status == Status::Completed && focus_code) {
            settled = later(settled, delayed_by_us(get_absolute_time(), m_focus_settle_us));
        }
        if (status == Status::Completed && request.stage_x_um &&
            stage_target != m_stage_x->position_pulses()) {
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

uint64_t Scanner::dac_budget_us() const {
    // 16 clocks (+1 us LDAC pulse) per DAC write, at the rate the SDK chose.
    const double dac_hz = spi_get_baudrate(m_config.dac.spi);
    return static_cast<uint64_t>(std::ceil(16e6 / dac_hz)) + (m_config.dac.pin_ldac >= 0 ? 1 : 0) +
           m_io_margin_us;
}

// ---------------------------------------------------------------------------
// Raster scan
// ---------------------------------------------------------------------------

Scanner::Result Scanner::scan(const Parameters& parameters, const std::atomic<bool>* stop) {
    Result result;
    scan(parameters, result, nullptr, stop);
    return result;
}

void Scanner::scan(const Parameters& parameters, Result& out, std::atomic<std::size_t>* progress,
                   const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) {
        out = {};
        out.status = Status::Busy;
        return;
    }
    out = {};  // free the previous image first: two don't fit in RAM
    if (progress) {
        progress->store(0);
    }
    if (m_configuration_status != Status::Completed) {
        out.status = m_configuration_status;
    } else {
        run(parameters, out, progress);
    }
    end_operation();
}

std::size_t Scanner::pixel_index(const Result& result, std::size_t acquired) {
    if (result.columns == 0) {
        return 0;
    }
    const std::size_t row = acquired / result.columns;
    std::size_t column = acquired % result.columns;
    if (result.zigzag && row % 2 != 0) {
        column = result.columns - 1 - column;
    }
    return row * result.columns + column;
}

void Scanner::run(const Parameters& p, Result& r, std::atomic<std::size_t>* progress) {
    r.status = Status::InvalidParameters;  // for the early returns

    // --- Configuration needed for scanning ----------------------------------
    if (!m_units.signal_calibrated() || !positive(m_config.tracking_step_settle_s) ||
        !positive(m_config.tracking_flyback_settle_s) || !positive(m_config.stage_x_settle_s) ||
        !stage_x_enabled() || !m_servo->running()) {
        r.status = Status::InvalidConfiguration;
        return;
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
            return;
    }
    if (!std::isfinite(p.tracking_extent_um) || p.tracking_extent_um < 0.0 ||
        !std::isfinite(p.stage_x_extent_um) || !positive(p.tracking_step_um) ||
        !positive(p.stage_x_step_um) || !positive(p.sweep_hz) || !positive(p.stage_x_speed_um_s)) {
        return;
    }
    uint32_t pps = 0;
    if (!m_units.stage_x_rate(p.stage_x_speed_um_s, pps)) {
        return;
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
        return;
    }
    const auto& tracking = m_config.calibration.tracking;
    const double tracking_lsb =
        (tracking.full_scale_um - tracking.zero_scale_um) / drivers::MCP4922::kMaxCode;
    if ((height > 0 && p.tracking_step_um < tracking_lsb) ||
        (width > 0 && p.stage_x_step_um < std::abs(m_units.um_per_pulse()))) {
        r.status = Status::ResolutionTooFine;
        return;
    }

    // Memory: rows + columns + 2 * rows * columns floats must fit the budget.
    const std::size_t capacity = m_config.max_result_bytes / sizeof(float);
    if (!point_count(height, p.tracking_step_um, capacity, r.columns) ||
        !point_count(width, p.stage_x_step_um, capacity, r.rows) ||
        r.columns > capacity - r.rows ||
        r.rows > (capacity - r.columns - r.rows) / (2 * r.columns)) {
        r.status = Status::MemoryLimit;
        return;
    }

    // --- Timing plan (integer microseconds, fixed before acquisition) ---------
    // Each point: DAC write | step settling | sampling window (to the point end).
    const uint64_t dac_budget = dac_budget_us();
    const uint64_t sampling_offset = dac_budget + m_tracking_step_settle_us;
    const uint64_t period = m_servo->period_us();

    const double row_period_us = 1e6 / p.sweep_hz;
    const double slot_us = row_period_us / static_cast<double>(r.columns);
    if (!std::isfinite(slot_us) || slot_us < 1 || !std::isfinite(row_period_us) ||
        row_period_us > UINT32_MAX) {
        return;
    }
    const uint64_t point_us = static_cast<uint64_t>(std::floor(slot_us));
    // At least two sampler periods per window, so every pixel gets a sample.
    if (point_us < sampling_offset + 2 * period) {
        return;  // sweep too fast
    }
    r.timing.readings_per_point = static_cast<uint32_t>((point_us - sampling_offset) / period);

    // Row period split into per-point durations; an error accumulator spreads
    // the remainder so rows stay exact on average.
    const uint64_t row_us = static_cast<uint64_t>(std::llround(row_period_us));
    const uint64_t point_base_us = row_us / r.columns;
    const uint64_t point_remainder = row_us % r.columns;

    // --- Allocation and coordinates ---------------------------------------------
    const std::size_t count = r.columns * r.rows;
    r.zigzag = m_config.sweep_pattern == SweepPattern::Zigzag;
    r.tracking_um.reset(new (std::nothrow) float[r.columns]);
    r.stage_x_um.reset(new (std::nothrow) float[r.rows]);
    r.signal.reset(new (std::nothrow) float[count]);
    r.focus_um.reset(new (std::nothrow) float[count]);
    if (!r.tracking_um || !r.stage_x_um || !r.signal || !r.focus_um) {
        r.status = Status::AllocationFailed;
        return;
    }
    std::fill_n(r.signal.get(), count, kFloatNaN);
    std::fill_n(r.focus_um.get(), count, kFloatNaN);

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
            return;  // rectangle leaves the stage range
        }
        r.stage_x_um[row] = static_cast<float>(m_units.stage_x_um(target));
    }

    // --- Acquisition --------------------------------------------------------------
    // Nothing has been output yet; everything above was validation.
    r.status = check_interrupts();
    if (!r.completed()) {
        return;
    }
    // A scan that starts locked must stay locked; LOCK 0 mid-scan is allowed.
    const bool locked_scan = m_servo->locked();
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

    for (std::size_t row = 0; row < r.rows; ++row) {
        r.status = check_interrupts();
        if (!r.completed()) {
            return;
        }
        const bool reverse = r.zigzag && row % 2 != 0;

        // Put tracking at the row start (full-span settling, overlapping the
        // stage move). Zigzag rows after the first already sit there.
        auto tracking_settled = get_absolute_time();
        if (row == 0 || !r.zigzag) {
            write_tracking(code_at(0));
            tracking_settled = delayed_by_us(get_absolute_time(), m_tracking_flyback_settle_us);
        }
        r.status = position_row(pulses_at(row));
        if (!r.completed()) {
            return;
        }
        const auto stage_settled = delayed_by_us(get_absolute_time(), m_stage_x_settle_us);
        r.status = wait_until(later(tracking_settled, stage_settled));
        if (!r.completed()) {
            return;
        }

        uint64_t point_error = r.columns / 2;  // rounds row boundaries to nearest us
        absolute_time_t point_start = get_absolute_time();
        for (std::size_t column = 0; column < r.columns; ++column) {
            const std::size_t data_column = reverse ? r.columns - 1 - column : column;
            uint64_t duration = point_base_us;
            point_error += point_remainder;
            if (point_error >= r.columns) {
                ++duration;
                point_error -= r.columns;
            }
            const auto point_end = delayed_by_us(point_start, duration);
            const auto sampling_start = delayed_by_us(point_start, sampling_offset);
            r.timing.readings_completed = 0;

            // The first point of a row is already positioned and settled.
            if (column != 0) {
                if (timing_failed(TimingStage::PointStart, point_start, m_io_margin_us)) {
                    return;
                }
                write_tracking(code_at(data_column));
                if (timing_failed(TimingStage::DacUpdate, point_start, dac_budget)) {
                    return;
                }
            }
            r.status = wait_until(sampling_start);
            if (!r.completed()) {
                return;
            }
            if (timing_failed(TimingStage::AdcStart, sampling_start, m_io_margin_us)) {
                return;
            }
            m_servo->begin_window();
            r.status = wait_until(point_end);
            const auto window = m_servo->end_window();
            r.timing.readings_completed = window.count;
            if (!r.completed()) {
                return;
            }
            if (timing_failed(TimingStage::PointEnd, point_end, m_io_margin_us)) {
                return;
            }
            if (window.count == 0) {
                r.status = Status::TimingOverrun;
                r.timing.stage = TimingStage::AdcRead;
                r.timing.budget_us = duration - sampling_offset;
                r.timing.elapsed_us = duration - sampling_offset;
                return;
            }
            // A pixel taken while the lock was being lost is not committed.
            if (locked_scan && m_servo->lost()) {
                r.status = Status::FocusLost;
                return;
            }

            const std::size_t index = row * r.columns + data_column;
            r.signal[index] = static_cast<float>(m_units.signal(window.fes_sum / window.count));
            r.focus_um[index] = static_cast<float>(
                m_units.dac_um(DacAxis::Focus, window.code_sum / window.count));
            ++r.samples_acquired;
            if (progress) {
                progress->store(r.samples_acquired);  // publishes the pixel
            }
            point_start = point_end;
        }
    }

    // --- Optional return ------------------------------------------------------------
    r.status = check_interrupts();
    if (!r.completed()) {
        return;
    }
    if (p.return_to_origin && current_pulses != 0) {
        r.status = position_row(0);
        if (!r.completed()) {
            return;
        }
        r.status = wait_until(delayed_by_us(get_absolute_time(), m_stage_x_settle_us));
    }
}

// ---------------------------------------------------------------------------
// Focus sweep
// ---------------------------------------------------------------------------

void Scanner::focus_sweep(const SweepParameters& parameters, Sweep& out,
                          std::atomic<std::size_t>* progress, const std::atomic<bool>* stop) {
    if (!begin_operation(stop)) {
        out = {};
        out.status = Status::Busy;
        return;
    }
    out = {};
    if (progress) {
        progress->store(0);
    }
    if (m_configuration_status != Status::Completed) {
        out.status = m_configuration_status;
    } else {
        run_sweep(parameters, out, progress);
    }
    end_operation();
}

void Scanner::run_sweep(const SweepParameters& p, Sweep& s, std::atomic<std::size_t>* progress) {
    s.status = Status::InvalidParameters;
    if (!m_units.dac_calibrated(DacAxis::Focus) || !m_servo->running()) {
        s.status = Status::InvalidConfiguration;
        return;
    }
    if (m_servo->locked()) {
        s.status = Status::FocusLocked;
        return;
    }
    uint16_t start_code, end_code;
    if (!positive(p.speed_um_s) || !m_units.dac_code(DacAxis::Focus, p.start_um, start_code) ||
        !m_units.dac_code(DacAxis::Focus, p.end_um, end_code)) {
        return;
    }
    const int step = end_code >= start_code ? 1 : -1;
    s.start_code = start_code;
    s.step = step;
    s.points = static_cast<std::size_t>(std::abs(end_code - start_code)) + 1;
    if (s.points > kMaxSweepPoints) {
        return;
    }
    const auto& focus = m_config.calibration.focus;
    const double lsb_um = std::abs(focus.full_scale_um - focus.zero_scale_um) /
                          drivers::MCP4922::kMaxCode;
    const double dwell = lsb_um / p.speed_um_s * 1e6;
    const uint64_t dac_budget = dac_budget_us();
    const uint64_t period = m_servo->period_us();
    if (!std::isfinite(dwell) || dwell > UINT32_MAX || dwell < dac_budget + 2 * period) {
        return;  // too fast for two samples per code
    }
    const auto dwell_us = static_cast<uint64_t>(dwell);

    s.focus_um.reset(new (std::nothrow) float[s.points]);
    s.fes.reset(new (std::nothrow) float[s.points]);
    if (!s.focus_um || !s.fes) {
        s.points = 0;
        s.status = Status::AllocationFailed;
        return;
    }
    std::fill_n(s.fes.get(), s.points, kFloatNaN);
    for (std::size_t i = 0; i < s.points; ++i) {
        const auto code = static_cast<uint16_t>(start_code + step * static_cast<int>(i));
        s.focus_um[i] = static_cast<float>(m_units.dac_um(DacAxis::Focus, code));
    }

    s.status = check_interrupts();
    if (!s.completed_ok()) {
        return;
    }

    // Ramp to the start at the same speed (no jump to ring the actuator).
    absolute_time_t next = get_absolute_time();
    uint16_t code = m_servo->focus_code();
    while (code != start_code) {
        code = static_cast<uint16_t>(code < start_code ? code + 1 : code - 1);
        s.status = wait_until(next);
        if (!s.completed_ok()) {
            return;
        }
        m_servo->set_focus(code);
        next = delayed_by_us(next, dwell_us);
    }

    for (std::size_t i = 0; i < s.points; ++i) {
        const absolute_time_t point_start = next;
        s.status = wait_until(point_start);
        if (!s.completed_ok()) {
            return;
        }
        m_servo->set_focus(static_cast<uint16_t>(start_code + step * static_cast<int>(i)));
        s.status = wait_until(delayed_by_us(point_start, dac_budget));
        if (!s.completed_ok()) {
            return;
        }
        m_servo->begin_window();
        next = delayed_by_us(point_start, dwell_us);
        s.status = wait_until(next);
        const auto window = m_servo->end_window();
        if (!s.completed_ok()) {
            return;
        }
        if (window.count > 0) {
            s.fes[i] = static_cast<float>(window.fes_sum / window.count);
        }
        ++s.completed;
        if (progress) {
            progress->store(s.completed);
        }
    }
}

}  // namespace scan
