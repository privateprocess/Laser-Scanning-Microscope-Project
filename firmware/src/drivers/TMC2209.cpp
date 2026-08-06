#include "TMC2209.h"

#include <cstdint>
#include "hardware/gpio.h"

namespace drivers {

namespace {

void gpio_out(uint pin, bool initial) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, initial);
}

}  // namespace

TMC2209::TMC2209(const Config& cfg)
    : m_cfg(cfg)
    , m_active(false)
    , m_level(false)
    , m_positive(true)
    , m_magnitude(0)
    , m_half_pulses_left(0)
    , m_pps(0)
    , m_half_period_us(1)
    , m_next_edge(nil_time)
{
    gpio_out(m_cfg.pin_step, 0);
    gpio_out(m_cfg.pin_dir,  m_cfg.dir_level_positive);
    gpio_out(m_cfg.pin_en,   0);   // active low: 0 = enabled
    gpio_out(m_cfg.pin_ms1,  0);
    gpio_out(m_cfg.pin_ms2,  0);

    if (m_cfg.pin_diag >= 0) {
        gpio_init((uint)m_cfg.pin_diag);
        gpio_set_dir((uint)m_cfg.pin_diag, GPIO_IN);
    }

    apply_microsteps();
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

void TMC2209::enable(bool on) {
    gpio_put(m_cfg.pin_en, on ? 0 : 1);   // TMC2209 EN is active low
}

void TMC2209::apply_microsteps() {
    uint8_t bits = static_cast<uint8_t>(m_cfg.microsteps);
    gpio_put(m_cfg.pin_ms1, (bits >> 0) & 0x1);
    gpio_put(m_cfg.pin_ms2, (bits >> 1) & 0x1);
}

void TMC2209::set_microsteps(Microsteps ms) {
    m_cfg.microsteps = ms;
    apply_microsteps();
}

TMC2209::Microsteps TMC2209::microsteps() const { return m_cfg.microsteps; }

bool TMC2209::microsteps_from_count(long count, Microsteps* out) {
    switch (count) {
        case 8:  *out = Microsteps::x8;  return true;
        case 16: *out = Microsteps::x16; return true;
        case 32: *out = Microsteps::x32; return true;
        case 64: *out = Microsteps::x64; return true;
        default: return false;
    }
}

// ---------------------------------------------------------------------------
// Motion
// ---------------------------------------------------------------------------

bool TMC2209::start_move(int32_t steps, uint32_t pps) {
    if (m_active || steps == 0 || pps == 0 || pps > kMaxPps) {
        return false;
    }

    bool     positive  = (steps > 0);
    uint32_t magnitude = positive ? (uint32_t)steps
                                  : (uint32_t)(-(int64_t)steps);

    gpio_put(m_cfg.pin_dir,
             positive ? m_cfg.dir_level_positive : !m_cfg.dir_level_positive);
    sleep_us(2);                      // DIR setup time before the first edge

    m_active           = true;
    m_level            = false;
    m_positive         = positive;
    m_magnitude        = magnitude;
    m_half_pulses_left = magnitude * 2u;
    m_pps              = pps;
    // Rounded, computed in 64-bit so a large pps cannot wrap.
    m_half_period_us   = (uint32_t)((500000ULL + pps / 2u) / pps);
    if (m_half_period_us == 0) {
        m_half_period_us = 1;
    }
    m_next_edge = make_timeout_time_us(m_half_period_us);
    return true;
}

int32_t TMC2209::abort() {
    int32_t done = completed_steps();
    m_active = false;
    m_level  = false;
    gpio_put(m_cfg.pin_step, 0);
    return done;
}

bool TMC2209::poll() {
    if (!m_active) {
        return false;
    }
    // Emit every edge whose deadline has passed, in case we were delayed.
    while (m_active && time_reached(m_next_edge)) {
        m_level = !m_level;
        gpio_put(m_cfg.pin_step, m_level);

        // Advance from the previous deadline, not from "now", so per-edge
        // overhead does not accumulate into a rate error.
        m_next_edge = delayed_by_us(m_next_edge, m_half_period_us);

        if (--m_half_pulses_left == 0) {
            m_active = false;
            gpio_put(m_cfg.pin_step, 0);
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// Status
// ---------------------------------------------------------------------------

int32_t TMC2209::signed_of(uint32_t magnitude) const {
    return m_positive ? (int32_t)magnitude : -(int32_t)magnitude;
}

uint32_t TMC2209::remaining_mag() const {
    return m_active ? (m_half_pulses_left + 1u) / 2u : 0u;
}

bool TMC2209::busy() const { return m_active; }

int32_t TMC2209::remaining_steps() const { return signed_of(remaining_mag()); }

int32_t TMC2209::completed_steps() const {
    return m_active ? signed_of(m_magnitude - remaining_mag()) : 0;
}

int32_t TMC2209::commanded_steps() const { return signed_of(m_magnitude); }

uint32_t TMC2209::pps() const { return m_active ? m_pps : 0u; }

bool TMC2209::diag() const {
    return m_cfg.pin_diag >= 0 && gpio_get((uint)m_cfg.pin_diag);
}

}  // namespace drivers
