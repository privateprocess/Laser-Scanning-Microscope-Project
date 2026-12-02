#pragma once

#include <atomic>
#include <cstdint>
#include "drivers/MCP3208.h"
#include "drivers/MCP4922.h"
#include "hardware/sync.h"
#include "pico/time.h"

namespace servo {

// Masks interrupts on this core while in scope. Core 1 code that uses the ADC
// or DAC outside FocusServo::tick() must hold one, so a tick can't interleave
// with its SPI transfer. It takes no spin lock, so it can't starve core 0's
// USB stack (see io/commands.h).
class Critical {
public:
    Critical() : m_status(save_and_disable_interrupts()) {}
    ~Critical() { restore_interrupts(m_status); }
    Critical(const Critical&) = delete;
    Critical& operator=(const Critical&) = delete;

private:
    uint32_t m_status;
};

// Fixed-rate sampler of the focus error signal (FES) and focus servo.
//
// start() runs tick() from a timer interrupt on the calling core (core 1).
// Every tick reads the FES. While locked, it also runs one PID step and
// writes the focus coil. Scans and sweeps collect the readings through
// begin_window()/end_window().
//
// Lock loss: |FES - setpoint| above `lost`, or the output stuck at a clamp,
// for `lost_ticks` ticks in a row. The servo then unlocks, puts focus back
// where it was when the trouble started, and latches lost().
//
// Core 0 only uses the atomics (gains, lock requests, telemetry).
class FocusServo {
public:
    struct Gains {
        float kp = 0.0f;        // DAC codes per FES count
        float ki = 0.0f;        // DAC codes per (FES count * s)
        float kd = 0.0f;        // DAC codes * s per FES count
        float setpoint = 0.0f;  // FES count to hold (the S-curve zero crossing)
        float lost = 0.0f;      // |FES - setpoint| that means off the S-curve; 0 = never
        int sign = 1;           // +1: a higher FES needs a higher focus code
    };

    struct Config {
        drivers::MCP3208::Channel channel = drivers::MCP3208::Channel::CH0;
        uint32_t period_us = 0;  // tick period
        uint16_t min_code = 0;   // servo output limits
        uint16_t max_code = 0;
        uint32_t lost_ticks = 1;
        Gains gains{};
    };

    // Readings over a window (one pixel or one sweep step).
    struct Window {
        uint32_t count = 0;
        double fes_sum = 0.0;
        double code_sum = 0.0;
    };

    // Readings between two published statistics, for telemetry.
    struct Stats {
        uint32_t count = 0;
        float fes_mean = 0.0f;
        uint16_t fes_min = 0;
        uint16_t fes_max = 0;
    };

    FocusServo(drivers::MCP3208& adc, drivers::MCP4922& dac, const Config& config,
               uint16_t initial_code);
    FocusServo(const FocusServo&) = delete;
    FocusServo& operator=(const FocusServo&) = delete;

    // Core 1: start ticking from a timer interrupt on this core. Once only.
    bool start();
    bool running() const { return m_started; }
    // One sample (and servo step); the interrupt handler. Public for tests.
    void tick();

    // ---- Core 1, outside the interrupt ----
    // Write the focus coil. Ignored while locked (the servo owns focus then).
    void set_focus(uint16_t code);
    // Write tracking and focus with one LDAC latch. Returns false (writing
    // nothing) while locked.
    bool set_coils(uint16_t tracking, uint16_t focus);
    void begin_window();
    Window end_window();

    // ---- Any core ----
    // Lock from the current focus code (bumpless). Clears lost().
    void lock();
    void unlock();
    bool locked() const { return m_lock_requested.load(); }
    bool lost() const { return m_lost.load(); }
    uint16_t focus_code() const { return m_code.load(); }
    uint16_t last_fes() const { return m_last_fes.load(); }
    uint32_t overruns() const { return m_overruns.load(); }
    uint32_t ticks() const { return m_ticks.load(); }
    uint32_t period_us() const { return m_config.period_us; }
    void set_gains(const Gains& gains);
    Gains gains() const;
    // Telemetry: request_stats() asks the next tick to publish the readings
    // since the previous publication; stats_ready() turns true once it has.
    void request_stats() { m_stats_requested.store(true); }
    bool stats_ready() const { return !m_stats_requested.load(); }
    Stats published_stats() const;

private:
    static bool on_timer(repeating_timer_t* timer);
    void write_code(uint16_t code);
    void servo_step(uint16_t fes);

    drivers::MCP3208& m_adc;
    drivers::MCP4922& m_dac;
    const Config m_config;
    const float m_dt;

    // Gains: written by any core, read by the tick.
    std::atomic<float> m_kp, m_ki, m_kd, m_setpoint, m_lost_threshold;
    std::atomic<int> m_sign;

    std::atomic<bool> m_lock_requested{false};
    std::atomic<bool> m_lost{false};
    std::atomic<uint16_t> m_code;
    std::atomic<uint16_t> m_last_fes{0};
    std::atomic<uint32_t> m_overruns{0};
    std::atomic<uint32_t> m_ticks{0};

    // Tick-only state (and core 1 inside a Critical section).
    bool m_started = false;
    bool m_running = false;  // the PID is active (lags m_lock_requested by one tick)
    float m_integral = 0.0f;
    float m_previous_fes = 0.0f;
    uint32_t m_streak = 0;
    uint16_t m_hold_code = 0;
    absolute_time_t m_last_tick = nil_time;
    bool m_window_open = false;
    Window m_window{};
    uint32_t m_stat_count = 0;
    double m_stat_sum = 0.0;
    uint16_t m_stat_min = 0;
    uint16_t m_stat_max = 0;

    // Telemetry handoff to core 0.
    std::atomic<bool> m_stats_requested{false};
    std::atomic<uint32_t> m_published_count{0};
    std::atomic<float> m_published_mean{0.0f};
    std::atomic<uint16_t> m_published_min{0};
    std::atomic<uint16_t> m_published_max{0};

    alarm_pool_t* m_pool = nullptr;
    repeating_timer_t m_timer{};
};

}  // namespace servo
