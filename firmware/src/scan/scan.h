#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include "motion/conversions.h"
#include "motion/motion_controller.h"
#include "drivers/MCP3208.h"
#include "drivers/MCP4922.h"
#include "drivers/TMC2209.h"
#include "servo/focus_servo.h"

namespace scan {

// Owns all microscope hardware: the stage X stepper, the tracking and focus
// coils (MCP4922 channels A and B), the FES ADC (MCP3208) and the focus servo,
// which samples the FES at a fixed rate (see servo/focus_servo.h).
//
// Operations block and are exclusive: a concurrent call returns Busy. Construct
// once on core 0, then call start_sampler() and every operation on core 1.
// position(), busy(), cancel() and the lock/servo calls are safe from any core.
class Scanner {
public:
    // Scan origin within the requested rectangle. Left/right = min/max stage X,
    // bottom/top = min/max tracking, independent of acquisition direction.
    enum class Origin { Center, BottomLeft, BottomRight, TopLeft, TopRight };
    // Flyback sweeps every row toward increasing tracking; Zigzag alternates.
    enum class SweepPattern { Flyback, Zigzag };

    static constexpr auto kTrackingChannel = drivers::MCP4922::Channel::A;
    static constexpr auto kFocusChannel = drivers::MCP4922::Channel::B;
    // Written to both coils at startup: VREF/2 = 2.048 V, the driver board's
    // mid reference, which is zero coil current (with gain x1).
    static constexpr uint16_t kCoilZeroCurrentCode = 2048;
    static constexpr std::size_t kMaxSweepPoints = 4096;

    using Calibration = motion::Calibration;

    // Set in microscope_config.h. The zero defaults describe no device and
    // make the constructor report InvalidConfiguration.
    struct Config {
        drivers::MCP4922::Config dac{};
        drivers::MCP3208::Config adc{};
        drivers::TMC2209::Config stage_x_motor{};
        drivers::MCP3208::Channel adc_channel = drivers::MCP3208::Channel::CH0;  // FES
        Calibration calibration{};

        // Absolute stage X travel. Power-on position is 0 (no homing), so the
        // range must contain 0. Equal limits disable stage X motion.
        double stage_x_min_um = 0.0;
        double stage_x_max_um = 0.0;

        double tracking_origin_um = 0.0;  // tracking position scan origins refer to
        SweepPattern sweep_pattern = SweepPattern::Flyback;

        // Settling times (s). Moves wait for the ones they need (0 = no wait);
        // scans require tracking_step, tracking_flyback and stage_x to be > 0.
        double tracking_step_settle_s = 0.0;     // between neighbouring scan points
        double tracking_flyback_settle_s = 0.0;  // full-span moves: scan start, flyback, MOVE
        double focus_settle_s = 0.0;
        double stage_x_settle_s = 0.0;

        // Lateness allowed at each scan deadline (> 0). Must exceed one
        // sampler tick, which can preempt the scan. See scan/README.md.
        double io_margin_s = 0.0;
        std::size_t max_result_bytes = 0;  // memory budget for one scan image

        // FES sampler and focus servo.
        double sampler_hz = 0.0;            // 100..20000
        double focus_servo_min_um = 0.0;    // servo output limits (focus positions)
        double focus_servo_max_um = 0.0;
        uint32_t focus_lost_ticks = 0;      // >= 1
        servo::FocusServo::Gains focus_gains{};
    };

    // Positions in microns; NaN = unknown or uncalibrated. Coils start at
    // kCoilZeroCurrentCode.
    struct Position {
        double stage_x_um;
        double tracking_um;
        double focus_um;
    };

    // Axes to move; unset axes are left alone. stage_x_speed_um_s is required
    // when stage_x is set. relative = values are offsets from the current position.
    struct Move {
        bool relative = false;
        std::optional<double> stage_x_um;
        std::optional<double> tracking_um;
        std::optional<double> focus_um;
        double stage_x_speed_um_s = 0.0;
    };

    struct Parameters {
        double stage_x_extent_um;  // rows; the sign selects the row direction
        double stage_x_step_um;    // > 0
        double tracking_extent_um; // columns; >= 0 (0 = one column)
        double tracking_step_um;   // > 0
        double sweep_hz;           // rows/s while sampling (excludes moves and settling)
        double stage_x_speed_um_s; // constant speed, no acceleration ramp
        Origin origin = Origin::Center;
        // After a successful scan, move stage X back to where it started.
        bool return_to_origin = false;
    };

    enum class Status {
        // Part of the serial protocol; do not renumber.
        Completed = 0, Busy = 1, InvalidConfiguration = 2, InvalidParameters = 3,
        ResolutionTooFine = 4, MemoryLimit = 5, AllocationFailed = 6, TimingOverrun = 7,
        Cancelled = 8, MotorDiagnostic = 9, MotorRejected = 10, PositionUnknown = 11,
        FocusLost = 12, FocusLocked = 13
    };

    // Stages a scan deadline can be missed at. AdcStart = the sampling window
    // opened late; AdcRead = a window got no samples.
    enum class TimingStage { None, PointStart, DacUpdate, AdcStart, AdcRead, PointEnd };
    struct TimingDiagnostic {
        TimingStage stage = TimingStage::None;
        uint64_t budget_us = 0;
        uint64_t elapsed_us = 0;
        uint32_t readings_per_point = 0;  // expected samples per pixel
        uint32_t readings_completed = 0;  // samples in the pixel where the scan stopped
    };

    struct Result {
        Status status = Status::InvalidParameters;
        std::size_t rows = 0;              // stage X positions
        std::size_t columns = 0;           // tracking positions
        std::size_t samples_acquired = 0;  // completed pixels
        bool zigzag = false;               // acquisition order (see pixel_index)
        // Commanded positions relative to the scan origin (quantized, not
        // measured). Null if the scan failed before allocation.
        std::unique_ptr<float[]> stage_x_um;   // [row]
        std::unique_ptr<float[]> tracking_um;  // [column], always increasing
        // Per pixel [row * columns + column]; NaN = not acquired.
        std::unique_ptr<float[]> signal;    // mean FES, calibrated
        std::unique_ptr<float[]> focus_um;  // mean commanded focus (moves when locked)
        double final_stage_x_um = 0.0;  // stage X offset from scan start at the end
        bool motor_was_late = false;
        TimingDiagnostic timing{};

        bool completed() const { return status == Status::Completed; }
    };

    struct SweepParameters {
        double start_um;
        double end_um;
        double speed_um_s;
    };

    // Focus sweep: one point per focus DAC code from start to end.
    struct Sweep {
        Status status = Status::InvalidParameters;
        std::size_t points = 0;
        std::size_t completed = 0;
        uint16_t start_code = 0;  // focus DAC code of point 0
        int step = 1;             // code change per point (+1 or -1)
        std::unique_ptr<float[]> focus_um;  // [point]
        std::unique_ptr<float[]> fes;       // [point], mean raw FES count; NaN = not acquired

        bool completed_ok() const { return status == Status::Completed; }
    };

    explicit Scanner(const Config& config);
    Scanner(const Scanner&) = delete;
    Scanner& operator=(const Scanner&) = delete;

    // Core 1: start the FES sampler (timer interrupt on the calling core).
    bool start_sampler();

    // Raster scan into `out` (previous contents are freed first); keeps the
    // acquired pixels on failure. `progress` (optional) is set to the number
    // of completed pixels as they finish, in acquisition order, so another
    // core can stream them (pixel_index maps the order to an index). Tracking
    // holds its last position afterwards and the stage motor stays energized.
    void scan(const Parameters& parameters, Result& out,
              std::atomic<std::size_t>* progress = nullptr,
              const std::atomic<bool>* stop = nullptr);
    Result scan(const Parameters& parameters, const std::atomic<bool>* stop = nullptr);
    static std::size_t pixel_index(const Result& result, std::size_t acquired);

    // Ramp focus to start_um, then step one DAC code at a time to end_um at
    // speed_um_s, recording the mean FES at each code. Requires the lock off.
    // Focus is left at end_um. `progress` as for scan().
    void focus_sweep(const SweepParameters& parameters, Sweep& out,
                     std::atomic<std::size_t>* progress = nullptr,
                     const std::atomic<bool>* stop = nullptr);

    // Validates every axis, then moves the coils (together, via LDAC), then
    // the stage, then waits for the moved axes to settle. Reports the
    // resulting position even on failure. Focus can't move while locked.
    Status move(const Move& move, Position& actual, const std::atomic<bool>* stop = nullptr);
    // The latest FES reading.
    Status read_adc(uint16_t& raw, const std::atomic<bool>* stop = nullptr);
    Position position();  // commanded position; any core
    // Re-sends the coil codes (focus only when unlocked). The DAC is powered
    // by the driver board, so if the board comes on after the Pico, the DAC
    // starts in shutdown; calling this regularly restores the currents. Core 1.
    void refresh_coils();

    // Focus lock (any core). InvalidConfiguration if focus is uncalibrated.
    Status lock_focus();
    void unlock_focus();
    servo::FocusServo* focus_servo() { return m_servo.get(); }  // null if unconfigured

    const motion::Conversions& conversions() const { return m_units; }
    bool busy();
    void cancel();  // cooperative; checked while waiting or stepping
    Status configuration_status() const { return m_configuration_status; }
    static const char* status_name(Status status);
    static const char* timing_stage_name(TimingStage stage);

private:
    using DacAxis = motion::Conversions::DacAxis;

    bool valid_config() const;
    bool stage_x_enabled() const { return m_config.stage_x_min_um < m_config.stage_x_max_um; }
    bool stage_x_in_range(int64_t pulses) const;
    void write_tracking(uint16_t code);
    Status move_stage_x_to(int32_t target, uint32_t pps);
    bool begin_operation(const std::atomic<bool>* stop);
    void end_operation();
    bool cancelled();
    Status wait_until(absolute_time_t deadline);
    Status check_interrupts() { return wait_until(get_absolute_time()); }
    uint64_t dac_budget_us() const;
    void run(const Parameters& parameters, Result& r, std::atomic<std::size_t>* progress);
    void run_sweep(const SweepParameters& parameters, Sweep& s, std::atomic<std::size_t>* progress);

    const Config m_config;
    Status m_configuration_status = Status::InvalidConfiguration;
    const motion::Conversions m_units;
    uint32_t m_tracking_step_settle_us = 0;
    uint32_t m_tracking_flyback_settle_us = 0;
    uint32_t m_focus_settle_us = 0;
    uint32_t m_stage_x_settle_us = 0;
    uint32_t m_io_margin_us = 0;
    std::unique_ptr<motion::MotionController> m_stage_x;
    std::unique_ptr<drivers::MCP4922> m_dac;
    std::unique_ptr<drivers::MCP3208> m_adc;
    std::unique_ptr<servo::FocusServo> m_servo;  // owns the focus code
    // Last tracking code written (the DAC cannot be read back); -1 = unknown.
    std::atomic<int32_t> m_tracking_code{-1};

    // Operation state, which other cores may query/cancel. Atomics rather than
    // a mutex: cancelled() runs in every busy-wait, and constant locking there
    // can starve the other core of the USB stack's lock (see io/commands.h).
    std::atomic<bool> m_busy{false};
    std::atomic<bool> m_cancel{false};
    std::atomic<const std::atomic<bool>*> m_external_stop{nullptr};
};

}  // namespace scan
