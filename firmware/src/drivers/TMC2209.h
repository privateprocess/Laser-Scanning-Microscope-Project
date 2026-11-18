#pragma once

#include <cstdint>
#include "pico/stdlib.h"
#include "pico/time.h"

// TMC2209 stepper driver in STEP/DIR mode (no UART).
//
// Pulses are generated without blocking: start_move() arms a move and poll()
// emits at most one STEP edge when it is due, so poll() must be called
// continuously (rates up to kMaxPps). If polling falls behind, pulses are
// delayed rather than bunched up, and late() is set.
//
// No acceleration ramp: every move starts at full rate, so a rate above the
// motor's pull-in speed stalls on the first step.
//
// Microstepping comes from the MS1/MS2 pins. (Enabling the UART would turn
// those pins into address pins, so microstepping would have to move to the
// CHOPCONF register.)
//
// Comes up disabled (EN high); call enable(true) before moving. Positive step
// counts turn counter-clockwise; dir_level_positive is the DIR level for that.

namespace drivers {

class TMC2209 {
public:
    // MS2:MS1 pin levels (datasheet table; not in step-count order).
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

    static constexpr uint32_t kMaxPps = 30000;       // pulses/s that polling can keep up with
    static constexpr int32_t kMaxSteps = INT32_MAX;  // |steps| limit for one move

    explicit TMC2209(const Config& cfg);

    TMC2209(const TMC2209&) = delete;
    TMC2209& operator=(const TMC2209&) = delete;

    // on = coils energized. enable(false) also cancels a running move.
    void enable(bool on);

    // Refused (false) while moving: changing MS1/MS2 mid-move shifts the position.
    bool set_microsteps(Microsteps ms);
    Microsteps microsteps() const;

    // Map a microstep count (8/16/32/64) onto the pin encoding.
    static bool microsteps_from_count(long count, Microsteps* out);

    // steps: signed (+ = CCW), nonzero, |steps| <= kMaxSteps; pps: 1..kMaxPps.
    // Returns false (doing nothing) if disabled, busy or out of range.
    bool start_move(int32_t steps, uint32_t pps);

    // Stop the running move; returns the signed steps completed (0 if idle).
    int32_t abort();

    // Emit the next edge if it is due. Returns true on the call that finishes the move.
    bool poll();

    bool     busy() const;
    int32_t  remaining_steps() const;  // signed, 0 when idle
    int32_t  completed_steps() const;  // signed, holds after abort/finish
    int32_t  commanded_steps() const;  // signed steps of the last move
    uint32_t pps() const;              // 0 when idle

    // Sticky: poll() fell more than four half-periods behind (the move ran long).
    bool late() const;
    void clear_late();

    // DIAG now, and latched (high seen by poll() since clear_diag()).
    // Both false when pin_diag is -1.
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
