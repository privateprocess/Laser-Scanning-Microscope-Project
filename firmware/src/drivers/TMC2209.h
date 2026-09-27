#pragma once

#include <cstdint>
#include "pico/stdlib.h"
#include "pico/time.h"

// Driver for the TMC2209 stepper driver in step/dir mode.
//
// Owns the STEP/DIR/EN/MS1/MS2 pins and generates step pulses without
// blocking: start_move() arms a move, poll() emits the edges that have
// come due.  poll() must be called often from the main loop -- the pulse
// rate it can sustain is bounded by how often it runs, hence kMaxPps.
// Each poll emits at most one edge. Half-periods round up to microseconds;
// delays stretch the move, never compress pulses to catch up. late() latches
// when polling falls more than four half-periods behind.
//
// There is no acceleration ramp.  Every move starts at its full rate, so
// any pps above the motor's pull-in rate stalls on the first step; that
// looks like a mechanical fault but is a commanding error.
//
// Microstepping is set by MS1/MS2 pin strapping only; the TMC2209 UART
// interface is not used.  Note that enabling UART would take MS1/MS2 over
// as the slave address pins, so microstepping would have to move to
// CHOPCONF.MRES and set_microsteps() would collide with addressing.
//
// The driver comes up disabled (EN high): call enable(true) before the
// first move.
//
// Direction convention: positive step counts turn counter-clockwise,
// negative turn clockwise.  Config::dir_level_positive is the DIR pin
// level that produces CCW rotation -- if the motor turns the wrong way,
// flip that one value; nothing else encodes a direction.

namespace drivers {

class TMC2209 {
public:
    // MS2:MS1 encoding per the TMC2209 datasheet.  The table is not
    // monotonic in step count; these values are the pin strapping, not an
    // ordering anyone chose.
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
    // EN is active low; on = coils energized.  enable(false) cancels any
    // running move: counting pulses into a de-energized motor would make
    // the step counters lie.
    void enable(bool on);

    // Rejected (returns false) while a move is running: MS1/MS2 are
    // sampled continuously and changing them mid-move jumps the position.
    bool set_microsteps(Microsteps ms);
    Microsteps microsteps() const;

    // Map a microstep count (8/16/32/64) onto the pin encoding.
    static bool microsteps_from_count(long count, Microsteps* out);

    // --- Motion ---
    // steps is signed (+ = CCW) and must be nonzero with |steps| <=
    // kMaxSteps; pps must be 1..kMaxPps.  Returns false (and does nothing)
    // when disabled, a move is already running, or an argument is out of range.
    bool start_move(int32_t steps, uint32_t pps);

    // Cancel the running move; returns the signed steps it had completed,
    // or 0 when nothing was running.  Use completed_steps() to ask how far
    // an already-finished move got.
    int32_t abort();

    // Emit at most one due edge. Returns true on the
    // call that retires the move, after which commanded_steps() and
    // completed_steps() both hold what was asked for.  Call as often as
    // possible from the main loop.
    bool poll();

    // --- Status ---
    bool     busy() const;
    int32_t  remaining_steps() const;  // signed, 0 when idle
    int32_t  completed_steps() const;  // signed, holds after abort/finish
    int32_t  commanded_steps() const;  // signed steps of the last move
    uint32_t pps() const;              // 0 when idle

    // Sticky: poll() fell more than four half-periods behind.
    // No pulses were dropped, but the move ran long.
    bool late() const;
    void clear_late();

    // DIAG level now, and sticky since the last clear_diag().  The latched
    // form remembers highs observed by poll(); pulses entirely between
    // calls can still be missed. Both read false when
    // pin_diag is -1.
    bool diag() const;
    bool diag_latched() const;
    void clear_diag();

private:
    void            apply_microsteps();
    int32_t         signed_of(uint32_t magnitude) const;
    uint32_t        remaining_mag() const;

    Config          m_cfg;
    bool            m_enabled;
    bool            m_active;
    bool            m_level;            // current STEP pin level
    bool            m_positive;         // true = CCW
    uint32_t        m_magnitude;        // commanded |steps|
    uint32_t        m_half_pulses_left; // two per full step pulse
    uint32_t        m_pps;
    uint32_t        m_half_period_us;  // rounded up; actual spacing may be longer
    absolute_time_t m_next_edge;
    uint32_t        m_late_limit_us;    // lateness that sets late()
    bool            m_late;
    bool            m_diag_latched;
};

}  // namespace drivers
