#include "motion_controller.h"
#include <cstdlib>

namespace motion {

MotionController::Status MotionController::move_to(int32_t target, uint32_t pps, Cancel cancel,
                                                   void* context) {
    if (cancel && cancel(context)) {
        return Status::Cancelled;
    }
    if (m_motor.diag()) {
        return Status::Diagnostic;
    }
    const int64_t delta = static_cast<int64_t>(target) - m_position;
    if (std::abs(delta) > drivers::TMC2209::kMaxSteps || pps == 0 ||
        pps > drivers::TMC2209::kMaxPps) {
        return Status::Rejected;
    }
    if (delta == 0) {
        return Status::Completed;
    }
    m_motor.enable(true);
    if (!m_motor.start_move(static_cast<int32_t>(delta), pps)) {
        return Status::Rejected;
    }
    while (m_motor.busy()) {
        const bool stopped = cancel && cancel(context);
        if (stopped || m_motor.diag()) {
            m_motor.abort();
            m_position += m_motor.completed_steps();
            m_live_position.store(m_position);
            return stopped ? Status::Cancelled : Status::Diagnostic;
        }
        m_motor.poll();
        m_live_position.store(m_position + m_motor.completed_steps());
        tight_loop_contents();
    }
    m_position = target;
    m_live_position.store(m_position);
    return Status::Completed;
}

}  // namespace motion
