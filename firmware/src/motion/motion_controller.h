#pragma once
#include <atomic>
#include "drivers/TMC2209.h"

namespace motion {

// Owns the slow-axis (X) stepper driver and its commanded position, in
// microstep pulses. Power-on position is zero: this is pulse accounting, not
// homing. Not thread-safe, except position_pulses(), which any core may read
// (it follows the steps of a move as they are emitted).
class MotionController {
public:
    enum class Status { Completed, Cancelled, Diagnostic, Rejected };
    using Cancel = bool (*)(void* context);

    explicit MotionController(const drivers::TMC2209::Config& config) : m_motor(config) {}

    int32_t position_pulses() const { return m_live_position.load(); }
    bool diag() const { return m_motor.diag(); }
    bool late() const { return m_motor.late(); }
    void clear_late() { m_motor.clear_late(); }

    // Blocking move to an absolute pulse position at a constant rate. Enables
    // the driver (it then stays energized). If cancelled or DIAG rises, stops
    // and keeps the position of every step already emitted.
    Status move_to(int32_t target, uint32_t pps, Cancel cancel, void* context);

private:
    drivers::TMC2209 m_motor;
    int32_t m_position = 0;
    std::atomic<int32_t> m_live_position{0};
};

}  // namespace motion
