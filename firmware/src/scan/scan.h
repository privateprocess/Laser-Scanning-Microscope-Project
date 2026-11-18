#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include "pico/mutex.h"
#include "motion/conversions.h"
#include "motion/motion_controller.h"
#include "drivers/MCP3208.h"
#include "drivers/MCP4922.h"
#include "drivers/TMC2209.h"

namespace scan {

// Axis convention:
//   X = slow axis, TMC2209 stepper (relative pulse accounting, no homing)
//   Y = fast axis, MCP4922 channel A (OPU tracking coil)
//   Z = fine axis, MCP4922 channel B (OPU focus coil)
// The measured signal (MCP3208) is also reported in "Z microns" once its
// calibration is set; that value is independent of the commanded focus Z.
//
// Scanner owns all three drivers, their GPIOs and both SPI peripherals. Every
// public operation is blocking and exclusive: a second concurrent call returns
// Busy. Construct it once, before launching the second core. Operations may be
// called from either core, but never from an interrupt.
class Scanner {
public:
    // Corner names are Cartesian: left/right = min/max X, bottom/top = min/max
    // Y, independent of acquisition direction.
    enum class Origin { Center, BottomLeft, BottomRight, TopLeft, TopRight };
    // Flyback sweeps every row toward increasing Y; Zigzag alternates.
    enum class SweepPattern { Flyback, Zigzag };

    static constexpr auto kFastChannel = drivers::MCP4922::Channel::A; // Y
    static constexpr auto kFineChannel = drivers::MCP4922::Channel::B; // Z

    using Calibration = motion::Calibration;

    // All values are set in microscope_config.h. The zero defaults here mean
    // "not configured" and make the constructor report InvalidConfiguration.
    struct Config {
        drivers::MCP4922::Config dac{};
        drivers::MCP3208::Config adc{};
        drivers::TMC2209::Config motor{};
        drivers::MCP3208::Channel adc_channel = drivers::MCP3208::Channel::CH0;
        Calibration calibration{};
        // Absolute Y (calibrated DAC microns) that scan origins refer to.
        // The X origin is wherever the motor is when a scan starts.
        double fast_origin_um = 0.0;
        SweepPattern sweep_pattern = SweepPattern::Flyback;

        // Settling times in seconds. Zero leaves the single-axis DAC and ADC
        // commands usable, but disables the operations that need the value.
        double fast_settle_s = 0.0;          // Y step between scan points (inside each dwell)
        double fast_flyback_settle_s = 0.0;  // Y full-span move: scan start, flyback, MOVE
        double fine_settle_s = 0.0;          // Z focus, used by MOVE
        double slow_settle_s = 0.0;          // X stage after each move

        // Software allowance per SPI transfer/scheduling step during a scan.
        // Overruns fail the scan with TimingOverrun rather than distort it.
        double io_margin_s = 0.0;

        // Maximum X displacement from the start of each operation. Not an
        // absolute travel limit: there is no homing, so repeated jogs add up.
        double max_slow_travel_um = 0.0;
        std::size_t max_result_bytes = 0;  // memory budget for one scan image
    };

    struct Parameters {
        double x_extent_um;      // signed; the sign selects the row direction
        double x_resolution_um;  // > 0
        double y_extent_um;      // >= 0; zero = one column
        double y_resolution_um;  // > 0
        double sweep_hz;         // active rows/s (excludes X moves, flyback, settling)
        double slow_speed_um_s;  // constant X speed, no acceleration ramp
        Origin origin = Origin::Center;
        // After a *successful* acquisition, move X back to where it was at
        // scan entry and settle. Never attempted after an error or cancel.
        bool return_to_origin = false;
        // ADC readings averaged per point: >= 1, or -1 for as many as fit.
        int32_t samples_per_point = 1;
    };

    enum class Status {
        // Part of serial protocol v1; do not renumber.
        Completed = 0, Busy = 1, InvalidConfiguration = 2, InvalidParameters = 3,
        ResolutionTooFine = 4, MemoryLimit = 5, AllocationFailed = 6, TimingOverrun = 7,
        Cancelled = 8, MotorDiagnostic = 9, MotorRejected = 10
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
        std::size_t columns = 0;           // Y positions
        std::size_t rows = 0;              // X positions
        std::size_t samples_acquired = 0;  // completed (averaged) pixels
        // Quantized commanded coordinates relative to the scan origin, not
        // measured positions. Arrays are null if the scan failed validation.
        std::unique_ptr<float[]> x_um;  // [row]
        std::unique_ptr<float[]> y_um;  // [column], always increasing
        std::unique_ptr<float[]> z_um;  // [row * columns + column]; NaN = not acquired
        double final_x_um = 0.0;        // X offset from scan entry at the end
        bool motor_was_late = false;
        TimingDiagnostic timing{};

        bool completed() const { return status == Status::Completed; }
    };

    explicit Scanner(const Config& config);
    Scanner(const Scanner&) = delete;
    Scanner& operator=(const Scanner&) = delete;

    // Raster scan. Returns the whole image; on failure/cancellation it keeps
    // the acquired pixels (others NaN). Afterwards the DAC holds its last code
    // and the motor stays energized. See scan/README.md for timing details.
    Result scan(const Parameters& parameters, const std::atomic<bool>* stop = nullptr);

    // Manual operations. `stop`, if given, must outlive the call.
    // move_slow: relative X move, then waits slow_settle_s.
    Status move_slow(double distance_um, double speed_um_s, double& actual_um,
                     const std::atomic<bool>* stop = nullptr);
    // set_fine_z / set_fast_y: absolute DAC position. Does NOT wait for the
    // actuator to settle.
    Status set_fine_z(double position_um, double& actual_um,
                      const std::atomic<bool>* stop = nullptr);
    Status set_fast_y(double position_um, double& actual_um,
                      const std::atomic<bool>* stop = nullptr);
    // Relative X plus absolute Y/Z. Y and Z latch together (LDAC), then X
    // moves; returns after every axis has settled. Not a coordinated path.
    Status move_xyz(double x_um, double y_um, double z_um, double speed_um_s,
                    double (&actual)[3], const std::atomic<bool>* stop = nullptr);
    Status read_adc(uint16_t& raw, const std::atomic<bool>* stop = nullptr);

    const motion::Conversions& conversions() const { return m_units; }
    bool busy();
    void cancel();  // cooperative; checked between SPI transfers and while waiting
    Status configuration_status() const { return m_configuration_status; }
    static const char* status_name(Status status);
    static const char* timing_stage_name(TimingStage stage);

    // Unit conversions; they return false/NaN for out-of-range input (no clamping).
    bool fast_code(double um, uint16_t& code) const {
        return m_units.dac_code(motion::Conversions::DacAxis::Y, um, code);
    }
    double fast_um(uint16_t code) const {
        return m_units.dac_um(motion::Conversions::DacAxis::Y, code);
    }
    bool slow_pulses(double um, int32_t& pulses) const { return m_units.slow_pulses(um, pulses); }
    double slow_um(int32_t pulses) const { return m_units.slow_um(pulses); }
    double z_um(uint16_t code) const { return m_units.adc_um(code); }

private:
    bool valid_config() const;
    Status set_dac(drivers::MCP4922::Channel channel, double position,
                   double& actual, const std::atomic<bool>* stop);
    Status move_slow_to(int32_t target, uint32_t pps);
    bool begin_operation(const std::atomic<bool>* stop);
    void end_operation();
    bool cancelled();
    Status wait_until(absolute_time_t deadline);
    Status check_interrupts() { return wait_until(get_absolute_time()); }
    Result run(const Parameters& parameters);

    const Config m_config;
    Status m_configuration_status = Status::InvalidConfiguration;
    const motion::Conversions m_units;
    uint32_t m_fast_settle_us = 0;
    uint32_t m_fast_flyback_settle_us = 0;
    uint32_t m_fine_settle_us = 0;
    uint32_t m_slow_settle_us = 0;
    uint32_t m_io_margin_us = 0;
    std::unique_ptr<motion::MotionController> m_motion;
    std::unique_ptr<drivers::MCP4922> m_dac;
    std::unique_ptr<drivers::MCP3208> m_adc;

    // Guards the operation state below, which other cores may query/cancel.
    mutex_t m_state_mutex;
    bool m_busy = false;
    bool m_cancel = false;
    const std::atomic<bool>* m_external_stop = nullptr;
};

}  // namespace scan
