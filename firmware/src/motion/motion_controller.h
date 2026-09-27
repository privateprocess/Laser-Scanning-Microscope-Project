#pragma once
#include "drivers/TMC2209.h"

namespace motion {
// Owns the one slow-axis driver and its commanded position. Power-on position
// is defined as zero; this is pulse accounting, not physical homing. The higher
// layer serializes access. No methods may run concurrently on this object.
class MotionController {
public:
    enum class Status { Completed, Cancelled, Diagnostic, Rejected };
    using Cancel = bool (*)(void*);
    explicit MotionController(const drivers::TMC2209::Config& config) : m_motor(config) {}
    int32_t position_pulses() const { return m_position; }
    bool diag() const { return m_motor.diag(); }
    bool late() const { return m_motor.late(); }
    void clear_late() { m_motor.clear_late(); }
    // Target is absolute in the power-on pulse coordinate system. On abort,
    // position includes every emitted rising edge, including a partial pulse.
    Status move_to(int32_t target, uint32_t pps, Cancel cancel, void* context);
private:
    drivers::TMC2209 m_motor;
    int32_t m_position = 0;
};
} // namespace motion
