#include "focus_servo.h"

#include <algorithm>
#include <cmath>

namespace servo {

FocusServo::FocusServo(drivers::MCP3208& adc, drivers::MCP4922& dac, const Config& config,
                       uint16_t initial_code)
    : m_adc(adc),
      m_dac(dac),
      m_config(config),
      m_dt(static_cast<float>(config.period_us) * 1e-6f),
      m_kp(config.gains.kp),
      m_ki(config.gains.ki),
      m_kd(config.gains.kd),
      m_setpoint(config.gains.setpoint),
      m_lost_threshold(config.gains.lost),
      m_sign(config.gains.sign < 0 ? -1 : 1),
      m_code(initial_code) {}

// ---------------------------------------------------------------------------
// Interrupt
// ---------------------------------------------------------------------------

bool FocusServo::start() {
    if (m_started || m_config.period_us == 0) {
        return false;
    }
    m_pool = alarm_pool_create_with_unused_hardware_alarm(1);
    if (!m_pool) {
        return false;
    }
    // A negative delay keeps a fixed period, measured between scheduled starts.
    const auto delay = -static_cast<int64_t>(m_config.period_us);
    m_started = alarm_pool_add_repeating_timer_us(m_pool, delay, on_timer, this, &m_timer);
    return m_started;
}

bool FocusServo::on_timer(repeating_timer_t* timer) {
    static_cast<FocusServo*>(timer->user_data)->tick();
    return true;
}

void FocusServo::tick() {
    const absolute_time_t now = get_absolute_time();
    if (m_last_tick != nil_time) {
        const int64_t gap = absolute_time_diff_us(m_last_tick, now);
        if (gap > static_cast<int64_t>(m_config.period_us + m_config.period_us / 2)) {
            m_overruns.fetch_add(1);
        }
    }
    m_last_tick = now;
    m_ticks.fetch_add(1);

    const uint16_t fes = m_adc.read(m_config.channel);
    m_last_fes.store(fes);

    if (m_lock_requested.load()) {
        servo_step(fes);
    } else {
        m_running = false;
    }

    if (m_window_open) {
        ++m_window.count;
        m_window.fes_sum += fes;
        m_window.code_sum += m_code.load();
    }

    if (m_stat_count == 0) {
        m_stat_min = fes;
        m_stat_max = fes;
    }
    ++m_stat_count;
    m_stat_sum += fes;
    m_stat_min = std::min(m_stat_min, fes);
    m_stat_max = std::max(m_stat_max, fes);
    if (m_stats_requested.load()) {
        // The flag is cleared last: it tells core 0 the values are complete.
        m_published_count.store(m_stat_count);
        m_published_mean.store(static_cast<float>(m_stat_sum / m_stat_count));
        m_published_min.store(m_stat_min);
        m_published_max.store(m_stat_max);
        m_stat_count = 0;
        m_stat_sum = 0.0;
        m_stats_requested.store(false);
    }
}

void FocusServo::servo_step(uint16_t fes) {
    const float sign = static_cast<float>(m_sign.load());
    const float setpoint = m_setpoint.load();
    const float min_code = m_config.min_code;
    const float max_code = m_config.max_code;
    const float measured = static_cast<float>(fes);

    if (!m_running) {
        // Bumpless start: the integrator holds the current code.
        m_running = true;
        m_integral = m_code.load();
        m_previous_fes = measured;
        m_streak = 0;
    }

    const float error = sign * (measured - setpoint);
    m_integral += m_ki.load() * error * m_dt;
    m_integral = std::clamp(m_integral, min_code, max_code);
    // Derivative on the measurement, so setpoint changes don't kick.
    const float derivative = -m_kd.load() * sign * (measured - m_previous_fes) / m_dt;
    m_previous_fes = measured;
    const float output = m_integral + m_kp.load() * error + derivative;
    const float clamped = std::clamp(output, min_code, max_code);

    const float lost = m_lost_threshold.load();
    const bool off_curve = lost > 0.0f && std::fabs(measured - setpoint) > lost;
    const bool saturated = output <= min_code || output >= max_code;
    if (off_curve || saturated) {
        if (m_streak == 0) {
            m_hold_code = m_code.load();
        }
        ++m_streak;
        if (m_streak >= m_config.lost_ticks) {
            write_code(m_hold_code);
            m_running = false;
            m_lock_requested.store(false);
            m_lost.store(true);
            return;
        }
    } else {
        m_streak = 0;
    }
    write_code(static_cast<uint16_t>(std::lround(clamped)));
}

void FocusServo::write_code(uint16_t code) {
    if (code != m_code.load()) {
        m_dac.write(drivers::MCP4922::Channel::B, code);
        m_code.store(code);
    }
}

// ---------------------------------------------------------------------------
// Core 1 outside the interrupt
// ---------------------------------------------------------------------------

void FocusServo::set_focus(uint16_t code) {
    Critical critical;
    if (m_lock_requested.load() || m_running) {
        return;
    }
    m_dac.write(drivers::MCP4922::Channel::B, code);
    m_code.store(code);
}

bool FocusServo::set_coils(uint16_t tracking, uint16_t focus) {
    Critical critical;
    if (m_lock_requested.load() || m_running) {
        return false;
    }
    m_dac.write_dual(tracking, focus);  // A = tracking, B = focus
    m_code.store(focus);
    return true;
}

void FocusServo::begin_window() {
    Critical critical;
    m_window = {};
    m_window_open = true;
}

FocusServo::Window FocusServo::end_window() {
    Critical critical;
    m_window_open = false;
    return m_window;
}

// ---------------------------------------------------------------------------
// Any core
// ---------------------------------------------------------------------------

void FocusServo::lock() {
    m_lost.store(false);
    m_lock_requested.store(true);
}

void FocusServo::unlock() {
    m_lock_requested.store(false);
}

void FocusServo::set_gains(const Gains& gains) {
    m_kp.store(gains.kp);
    m_ki.store(gains.ki);
    m_kd.store(gains.kd);
    m_setpoint.store(gains.setpoint);
    m_lost_threshold.store(gains.lost);
    m_sign.store(gains.sign < 0 ? -1 : 1);
}

FocusServo::Gains FocusServo::gains() const {
    Gains gains;
    gains.kp = m_kp.load();
    gains.ki = m_ki.load();
    gains.kd = m_kd.load();
    gains.setpoint = m_setpoint.load();
    gains.lost = m_lost_threshold.load();
    gains.sign = m_sign.load();
    return gains;
}

FocusServo::Stats FocusServo::published_stats() const {
    Stats stats;
    stats.count = m_published_count.load();
    stats.fes_mean = m_published_mean.load();
    stats.fes_min = m_published_min.load();
    stats.fes_max = m_published_max.load();
    return stats;
}

}  // namespace servo
