#include "TMC2209.h"

#include <cstdint>
#include "hardware/gpio.h"

namespace drivers {

namespace {

void gpio_out(uint pin, bool initial) {
    gpio_init(pin);
    gpio_put(pin, initial);
    gpio_set_dir(pin, GPIO_OUT);
}

// Lateness threshold for the diagnostic flag, in half-periods.
constexpr uint32_t kLateHalfPeriods = 4;

}  // namespace

TMC2209::TMC2209(const Config& cfg)
    : m_cfg(cfg)
    , m_enabled(false)
    , m_active(false)
    , m_level(false)
    , m_positive(true)
    , m_magnitude(0)
    , m_half_pulses_left(0)
    , m_pps(0)
    , m_half_period_us(0)
    , m_next_edge(nil_time)
    , m_late_limit_us(0)
    , m_late(false)
    , m_diag_latched(false)
{
    gpio_out(m_cfg.pin_en,   1);   // disable before configuring motion pins
    gpio_out(m_cfg.pin_step, 0);
    gpio_out(m_cfg.pin_dir,  m_cfg.dir_level_positive);
    gpio_out(m_cfg.pin_ms1,  0);
    gpio_out(m_cfg.pin_ms2,  0);

    if (m_cfg.pin_diag >= 0) {
        gpio_init((uint)m_cfg.pin_diag);
        gpio_set_dir((uint)m_cfg.pin_diag, GPIO_IN);
        // DIAG is driven high on a fault, so park it low when the TMC2209
        // is unpowered rather than relying on the pad's reset default.
        gpio_pull_down((uint)m_cfg.pin_diag);
    }

    apply_microsteps();
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

void TMC2209::enable(bool on) {
    if (!on) {
        abort();   // a de-energized motor does not follow the pulse train
    }
    m_enabled = on;
    gpio_put(m_cfg.pin_en, on ? 0 : 1);   // TMC2209 EN is active low
}

void TMC2209::apply_microsteps() {
    uint8_t bits = static_cast<uint8_t>(m_cfg.microsteps);
    gpio_put(m_cfg.pin_ms1, (bits >> 0) & 0x1);
    gpio_put(m_cfg.pin_ms2, (bits >> 1) & 0x1);
}

bool TMC2209::set_microsteps(Microsteps ms) {
    if (m_active) {
        return false;
    }
    m_cfg.microsteps = ms;
    apply_microsteps();
    return true;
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
    // (steps < -kMaxSteps, i.e. INT32_MIN, would overflow the half-pulse count.)
    if (!m_enabled || m_active || steps == 0 || steps < -kMaxSteps
        || pps == 0 || pps > kMaxPps) {
        return false;
    }

    bool     positive  = (steps > 0);
    uint32_t magnitude = positive ? (uint32_t)steps : (uint32_t)(-steps);

    gpio_put(m_cfg.pin_dir,
             positive ? m_cfg.dir_level_positive : !m_cfg.dir_level_positive);

    m_active           = true;
    m_level            = false;
    m_positive         = positive;
    m_magnitude        = magnitude;
    m_half_pulses_left = magnitude * 2u;
    m_pps              = pps;
    // Round up: software must never shorten a pulse to catch up.
    m_half_period_us   = (500000u + pps - 1u) / pps;
    m_late_limit_us    = kLateHalfPeriods * m_half_period_us;

    // First edge one half-period out: ample DIR setup time (20 ns needed).
    m_next_edge = delayed_by_us(get_absolute_time(), m_half_period_us);
    return true;
}

int32_t TMC2209::abort() {
    if (!m_active) {
        return 0;   // nothing was running, so this call stopped nothing
    }
    int32_t done = completed_steps();
    m_active = false;
    m_level  = false;
    gpio_put(m_cfg.pin_step, 0);
    return done;
}

bool TMC2209::poll() {
    if (m_cfg.pin_diag >= 0 && gpio_get((uint)m_cfg.pin_diag)) {
        m_diag_latched = true;
    }
    if (!m_active) {
        return false;
    }

    if (!time_reached(m_next_edge)) {
        return false;
    }
    if (absolute_time_diff_us(m_next_edge, get_absolute_time())
            > (int64_t)m_late_limit_us) {
        m_late = true;
    }

    // Even when late, emit one edge and give it a full half-period.
    m_level = !m_level;
    gpio_put(m_cfg.pin_step, m_level);
    m_next_edge = delayed_by_us(get_absolute_time(), m_half_period_us);
    if (--m_half_pulses_left == 0) {
        m_active = false;
        return true;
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
    // Kept after a move ends, for completed_steps(). Rounding down counts a
    // step as done once its rising edge has been sent.
    return m_half_pulses_left / 2u;
}

bool TMC2209::busy() const { return m_active; }

int32_t TMC2209::remaining_steps() const {
    return m_active ? signed_of(remaining_mag()) : 0;
}

int32_t TMC2209::completed_steps() const {
    return signed_of(m_magnitude - remaining_mag());
}

int32_t TMC2209::commanded_steps() const { return signed_of(m_magnitude); }

uint32_t TMC2209::pps() const { return m_active ? m_pps : 0u; }

bool TMC2209::late() const  { return m_late; }
void TMC2209::clear_late()  { m_late = false; }

bool TMC2209::diag() const {
    return m_cfg.pin_diag >= 0 && gpio_get((uint)m_cfg.pin_diag);
}

bool TMC2209::diag_latched() const { return m_diag_latched; }
void TMC2209::clear_diag()         { m_diag_latched = false; }

}  // namespace drivers
