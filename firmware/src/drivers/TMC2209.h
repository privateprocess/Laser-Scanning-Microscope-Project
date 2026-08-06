#pragma once

#include <cstdint>
#include "pico/stdlib.h"

// Driver for the TMC2209 stepper driver in step/dir mode.
//
// Owns the STEP/DIR/EN/MS1/MS2 pins and generates step pulses without
// blocking: start_move() arms a move, poll() emits the edges that have
// come due.  poll() must be called often from the main loop -- the pulse
// rate it can sustain is bounded by how often it runs, hence kMaxPps.
//
// Microstepping is set by MS1/MS2 pin strapping only; the TMC2209 UART
// interface is not used.
//
// Direction convention: positive step counts turn counter-clockwise,
// negative turn clockwise.  Config::dir_level_positive is the DIR pin
// level that produces CCW rotation -- if the motor turns the wrong way,
// flip that one value; nothing else encodes a direction.

namespace drivers {

class TMC2209 {
public:
    // MS2:MS1 encoding per the TMC2209 datasheet.
    enum class Microsteps : uint8_t {
        x8  = 0,   // MS2=0 MS1=0
        x32 = 1,   // MS2=0 MS1=1
        x64 = 2,   // MS2=1 MS1=0
        x16 = 3,   // MS2=1 MS1=1
    };

    struct Config {
        uint pin_step;
        uint pin_dir;
        uint pin_en;             // active low
        uint pin_ms1;
        uint pin_ms2;
        int  pin_diag;           // -1 if not wired
        bool dir_level_positive; // DIR level that produces CCW rotation
        Microsteps microsteps;   // applied at construction
    };

    // Fastest rate main-loop polling can hold timing for, in pulses/sec.
    static constexpr uint32_t kMaxPps = 30000;

    // start_move() stores |steps| * 2 in a uint32_t, so the magnitude has
    // to stay inside INT32_MAX or the half-pulse count wraps.
    static constexpr int32_t kMaxSteps = INT32_MAX;

    explicit TMC2209(const Config& cfg);

    TMC2209(const TMC2209&) = delete;
    TMC2209& operator=(const TMC2209&) = delete;

    // --- Configuration ---
    void enable(bool on);                  // EN is active low; on = driving
    void set_microsteps(Microsteps ms);
    Microsteps microsteps() const;

    // Map a microstep count (8/16/32/64) onto the pin encoding.
    static bool microsteps_from_count(long count, Microsteps* out);

    // --- Motion ---
    // steps is signed (+ = CCW) and must be nonzero with |steps| <=
    // kMaxSteps; pps must be 1..kMaxPps.  Returns false (and does nothing)
    // when a move is already running or an argument is out of range.
    bool start_move(int32_t steps, uint32_t pps);

    // Cancel the running move; returns the signed steps completed so far.
    int32_t abort();

    // Emit every step edge whose deadline has passed.  Returns true on the
    // call that retires the move, after which commanded_steps() holds what
    // was asked for.  Call as often as possible from the main loop.
    bool poll();

    // --- Status ---
    bool     busy() const;
    int32_t  remaining_steps() const;  // signed, 0 when idle
    int32_t  completed_steps() const;  // signed, 0 when idle
    int32_t  commanded_steps() const;  // signed steps of the last move
    uint32_t pps() const;              // 0 when idle
    bool     diag() const;             // DIAG level, false if not wired

private:
    void     apply_microsteps();
    int32_t  signed_of(uint32_t magnitude) const;
    uint32_t remaining_mag() const;

    Config          m_cfg;
    bool            m_active;
    bool            m_level;            // current STEP pin level
    bool            m_positive;         // true = CCW
    uint32_t        m_magnitude;        // commanded |steps|
    uint32_t        m_half_pulses_left; // two per full step pulse
    uint32_t        m_pps;
    uint32_t        m_half_period_us;
    absolute_time_t m_next_edge;
};

}  // namespace drivers
