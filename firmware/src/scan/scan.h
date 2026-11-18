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

// Blocking, stepped raster acquisition. This object exclusively owns its GPIOs
// and both SPI peripherals: do not construct other drivers using those resources.
// Construct once, before launching other cores. scan(), busy(), and cancel() may
// be called from foreground code on either core; never from an interrupt.
class Scanner {
public:
    // Corner names use Cartesian coordinates: left/right = min/max X (slow),
    // bottom/top = min/max Y (fast), regardless of acquisition direction.
    enum class Origin { Center, BottomLeft, BottomRight, TopLeft, TopRight };
    // Flyback repeats increasing-Y sweeps; Zigzag reverses Y on alternate rows.
    enum class SweepPattern { Flyback, Zigzag };

    using Calibration = motion::Calibration;

    // Hardware settings are supplied by microscope_config.h. These defaults
    // keep the object initialized, but intentionally do not describe a device.
    struct Config {
        drivers::MCP4922::Config dac{};
        drivers::MCP3208::Config adc{};
        drivers::TMC2209::Config motor{};
        drivers::MCP4922::Channel dac_channel = drivers::MCP4922::Channel::A;
        drivers::MCP3208::Channel adc_channel = drivers::MCP3208::Channel::CH0;
        Calibration calibration{};
        // Physical Y location of the selected origin in calibrated DAC microns.
        // X origin is the motor position when scan() begins (no homing/encoder).
        double fast_origin_um = 0.0;
        SweepPattern sweep_pattern = SweepPattern::Flyback;
        // Measured settling times in seconds (> 0 for operations using them).
        // Zero permits single-channel DAC updates and raw ADC calibration reads.
        double fast_settle_s = 0.0; // Y steps between scan points; part of each dwell
        // Y initial positioning, row flyback and arbitrary MOVE targets. Outside
        // the active sweep; may overlap X motion/settling. Required by scan/MOVE.
        double fast_flyback_settle_s = 0.0;
        double fine_settle_s = 0.0; // Z focus; required by MOVE, not by Y/X scans
        double slow_settle_s = 0.0;
        // Scheduling allowance for software/interrupt overhead per SPI operation
        // and per-point averaging. Not a measured hardware guarantee: overruns
        // fail the scan. Increase if hardware timing needs more headroom.
        double io_margin_s = 0.0; // required positive scheduling allowance
        // Required for X motion: allowed displacement from each operation start. This is
        // not an absolute travel limit; no homing or limit switches exist yet.
        double max_slow_travel_um = 0.0;
        std::size_t max_result_bytes = 0; // required image memory budget
    };

    struct Parameters {
        double x_extent_um;        // signed slow-axis extent; sign = row direction
        double x_resolution_um;    // positive slow-axis grid spacing
        double y_extent_um;        // nonnegative fast-axis extent; zero = one column
        double y_resolution_um;    // positive fast-axis grid spacing
        double sweep_hz;           // active rows/sec, excluding flyback/inter-row motion
        double slow_speed_um_s;    // constant speed; no acceleration ramp
        Origin origin = Origin::Center; // location of physical reference in rectangle
        // After successful acquisition, return X to its position at scan entry
        // using the same slow speed, then settle. Never return after an error or
        // cancellation. The return itself can also be cancelled or faulted.
        bool return_to_origin = false;
        // ADC readings per point: positive exact count, or -1 for the largest
        // count fitting the settled window and IO budgets. Zero is invalid.
        int32_t samples_per_point = 1;
    };

    enum class Status {
        // These values are part of serial protocol v1; do not renumber.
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
        uint32_t readings_completed = 0; // in the point where acquisition stopped
    };

    struct Result {
        Status status = Status::InvalidParameters;
        std::size_t columns = 0;
        std::size_t rows = 0;
        std::size_t samples_acquired = 0; // completed averaged pixels, not ADC reads
        // Coordinates reflect quantized commands, not measured position.
        // X/Y are relative to the selected physical origin; X may decrease by row.
        std::unique_ptr<float[]> x_um; // one per row (slow stepper)
        std::unique_ptr<float[]> y_um; // increasing Y, even on reverse sweeps
        std::unique_ptr<float[]> z_um; // z_um[row * columns + column]; NaN if unread
        double final_x_um = 0.0;      // includes return motion; zero after successful return
        bool motor_was_late = false;
        TimingDiagnostic timing{};

        bool completed() const { return status == Status::Completed; }
    };

    explicit Scanner(const Config& config);
    Scanner(const Scanner&) = delete;
    Scanner& operator=(const Scanner&) = delete;

    // Returns the whole owned image. Completed is the end-of-scan signal;
    // failures/cancellation retain any acquired samples with unread cells NaN.
    // The selected origin anchors the requested rectangle physically. Initial
    // positioning may move X in either direction before acquisition.
    // Every row sweeps toward increasing Y. Between rows, fly back to Y start
    // and step X, then settle both axes before the next acquisition.
    // Endpoints not divisible by resolution are omitted (never overshot in the
    // ideal grid). Hardware quantization can shift each position by half a LSB.
    // Completed includes return motion and settling when return_to_origin is set.
    // DAC holds its final code; motor remains energized at its final position.
    Result scan(const Parameters& parameters, const std::atomic<bool>* stop = nullptr);
    // Exclusive manual operations use the same driver ownership as scanning.
    // A supplied stop flag must remain alive until the operation returns.
    Status move_slow(double distance_um, double speed_um_s, double& actual_um,
                     const std::atomic<bool>* stop = nullptr);
    Status set_fine_z(double position_um, double& actual_um,
                      const std::atomic<bool>* stop = nullptr);
    Status set_fast_y(double position_um, double& actual_um,
                      const std::atomic<bool>* stop = nullptr);
    // One exclusive operation: X relative stepper displacement; Y/Z absolute
    // DAC positions. DAC A/B latch together when LDAC is wired;
    // stepper then moves independently (not a coordinated three-axis trajectory).
    Status move_xyz(double x_um, double y_um, double z_um, double speed_um_s,
                    double (&actual)[3], const std::atomic<bool>* stop = nullptr);
    Status read_adc(uint16_t& raw, const std::atomic<bool>* stop = nullptr);
    const motion::Conversions& conversions() const { return m_units; }
    bool busy();
    void cancel(); // cooperative; observed between blocking SPI transfers
    Status configuration_status() const { return m_configuration_status; }
    static const char* status_name(Status status);
    static const char* timing_stage_name(TimingStage stage);

    // Conversion helpers return false for invalid/out-of-range inputs; no clamp.
    bool fast_code(double um, uint16_t& code) const { return m_units.dac_code(motion::Conversions::DacAxis::Y, um, code); }
    double fast_um(uint16_t code) const { return m_units.dac_um(motion::Conversions::DacAxis::Y, code); }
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
    Result run(const Parameters& parameters);

    const Config m_config;
    Status m_configuration_status = Status::InvalidConfiguration;
    const motion::Conversions m_units;
    const std::atomic<bool>* m_external_stop = nullptr;
    uint32_t m_fast_settle_us = 0;
    uint32_t m_fast_flyback_settle_us = 0;
    uint32_t m_fine_settle_us = 0;
    uint32_t m_slow_settle_us = 0;
    uint32_t m_io_margin_us = 0;
    std::unique_ptr<motion::MotionController> m_motion;
    std::unique_ptr<drivers::MCP4922> m_dac;
    std::unique_ptr<drivers::MCP3208> m_adc;
    mutex_t m_state_mutex;
    bool m_busy = false;
    bool m_cancel = false;
};

} // namespace scan
