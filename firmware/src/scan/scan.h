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

namespace scan {

// Owns all microscope hardware: the stage X stepper, the tracking and focus
// coils (MCP4922 channels A and B) and the signal ADC (MCP3208).
//
// Every public operation blocks and is exclusive: a concurrent call returns
// Busy. Construct once, before launching the second core; call operations
// from either core but never from an interrupt.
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

    using Calibration = motion::Calibration;

    // Set in microscope_config.h. The zero defaults describe no device and
    // make the constructor report InvalidConfiguration.
    struct Config {
        drivers::MCP4922::Config dac{};
        drivers::MCP3208::Config adc{};
        drivers::TMC2209::Config stage_x_motor{};
        drivers::MCP3208::Channel adc_channel = drivers::MCP3208::Channel::CH0;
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

        // Scan scheduling allowance per SPI transfer (> 0). See scan/README.md.
        double io_margin_s = 0.0;
        std::size_t max_result_bytes = 0;  // memory budget for one scan image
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
        int32_t samples_per_point = 1;  // ADC readings averaged; -1 = as many as fit
    };

    enum class Status {
        // Part of the serial protocol; do not renumber.
        Completed = 0, Busy = 1, InvalidConfiguration = 2, InvalidParameters = 3,
        ResolutionTooFine = 4, MemoryLimit = 5, AllocationFailed = 6, TimingOverrun = 7,
        Cancelled = 8, MotorDiagnostic = 9, MotorRejected = 10, PositionUnknown = 11
    };

    enum class TimingStage { None, PointStart, DacUpdate, AdcStart, AdcRead, PointEnd };
    struct TimingDiagnostic {
        TimingStage stage = TimingStage::None;
        uint64_t budget_us = 0;
        uint64_t elapsed_us = 0;
        uint32_t readings_per_point = 0;
        uint32_t readings_completed = 0;  // within the point where the scan stopped
    };

    struct Result {
        Status status = Status::InvalidParameters;
        std::size_t rows = 0;              // stage X positions
        std::size_t columns = 0;           // tracking positions
        std::size_t samples_acquired = 0;  // completed (averaged) pixels
        // Commanded positions relative to the scan origin (quantized, not
        // measured). Null if the scan failed before allocation.
        std::unique_ptr<float[]> stage_x_um;   // [row]
        std::unique_ptr<float[]> tracking_um;  // [column], always increasing
        std::unique_ptr<float[]> signal;       // [row * columns + column]; NaN = not acquired
        double final_stage_x_um = 0.0;  // stage X offset from scan start at the end
        bool motor_was_late = false;
        TimingDiagnostic timing{};

        bool completed() const { return status == Status::Completed; }
    };

    explicit Scanner(const Config& config);
    Scanner(const Scanner&) = delete;
    Scanner& operator=(const Scanner&) = delete;

    // Raster scan; keeps the acquired pixels on failure. Tracking holds its
    // last position afterwards and the stage motor stays energized.
    Result scan(const Parameters& parameters, const std::atomic<bool>* stop = nullptr);
    // Validates every axis, then moves the coils (together, via LDAC), then
    // the stage, then waits for the moved axes to settle. Reports the
    // resulting position even on failure.
    Status move(const Move& move, Position& actual, const std::atomic<bool>* stop = nullptr);
    Status read_adc(uint16_t& raw, const std::atomic<bool>* stop = nullptr);
    Position position();  // last commanded position; call only while idle
    // Re-sends the last coil codes. The DAC is powered by the driver board,
    // so if the board comes on after the Pico, the DAC starts in shutdown;
    // calling this regularly restores the commanded currents. Call only from
    // the core that runs jobs, between jobs.
    void refresh_coils();

    const motion::Conversions& conversions() const { return m_units; }
    bool busy();
    void cancel();  // cooperative; checked between SPI transfers and while waiting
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
    Result run(const Parameters& parameters);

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
    // Last DAC codes written (the DAC cannot be read back).
    std::optional<uint16_t> m_tracking_code;
    std::optional<uint16_t> m_focus_code;

    // Operation state, which other cores may query/cancel. Atomics rather than
    // a mutex: cancelled() runs in every busy-wait, and constant locking there
    // can starve the other core of the USB stack's lock (see io/commands.h).
    std::atomic<bool> m_busy{false};
    std::atomic<bool> m_cancel{false};
    std::atomic<const std::atomic<bool>*> m_external_stop{nullptr};
};

}  // namespace scan
