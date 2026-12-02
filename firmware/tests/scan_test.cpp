// Host tests: the real drivers, servo, scanner and command layer, run against
// the fake Pico SDK in fakes/. The fakes below log every DAC write ('D'), ADC
// read ('A') and STEP edge ('S') with simulated time, track the physical stage
// position from STEP/DIR/EN (GPIO 16/17/18; DIAG is 19), and fire the sampler's
// repeating timer whenever the simulated clock passes its due time with
// interrupts enabled. The ADC returns adc_value(): by default the tracking
// code, or a simulated focus error S-curve in the servo tests.
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <string>
#include <vector>
#include "io/commands.h"
#include "scan/scan.h"
#include "microscope_config.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

using scan::Scanner;
using Status = Scanner::Status;
using Axis = motion::Conversions::DacAxis;
using Position = Scanner::Position;
spi_inst_t fake_spi[2]{};

namespace {

uint64_t clock_us = 0;
bool pins[30]{};
unsigned initialized = 0;
uint16_t dac_codes[2]{};
int32_t physical_x_pulses = 0;
unsigned adc_reads = 0;
std::function<uint16_t()> adc_value;
std::function<void()> adc_hook;   // runs inside each ADC read (inside the sampler tick)
std::function<void()> loop_hook;  // runs in every busy-wait iteration

struct Event {
    char kind;
    uint16_t value;
    uint64_t time;
    int32_t x_pulses = 0;
    uint8_t channel = 0;
};
std::vector<Event> events;

// Fake repeating timer and interrupt mask.
repeating_timer_t* timer = nullptr;
uint64_t timer_due = 0;
bool irq_masked = false;
bool in_irq = false;

void fire_due() {
    while (timer && !irq_masked && !in_irq && clock_us >= timer_due) {
        in_irq = true;
        timer_due += static_cast<uint64_t>(-timer->delay_us);
        timer->callback(timer);
        in_irq = false;
    }
}

void reset() {
    clock_us = 0;
    initialized = 0;
    adc_reads = 0;
    physical_x_pulses = 0;
    dac_codes[0] = dac_codes[1] = 0;
    adc_hook = {};
    loop_hook = {};
    adc_value = {};
    events.clear();
    timer = nullptr;
    irq_masked = false;
    in_irq = false;
    fake_spi[0] = {};
    fake_spi[1] = {};
    for (bool& pin : pins) {
        pin = false;
    }
}

Scanner::Config config() {
    // Explicit simulation fixture, independent of real microscope tuning.
    Scanner::Config c;
    c.dac = {spi0, 2, 3, 5, 6, 20000000,
             drivers::MCP4922::Gain::x1, drivers::MCP4922::Buffering::Buffered};
    c.adc = {spi1, 10, 11, 12, 13, 1000000};
    c.stage_x_motor = {16, 17, 18, 20, 21, 19, false, drivers::TMC2209::Microsteps::x8};
    c.calibration.tracking = {-500.0, 500.0};
    c.calibration.focus = {0.0, -1000.0};
    c.calibration.stage_x_um_per_revolution = 500.0;
    c.calibration.stage_x_steps_per_revolution = 200;
    c.calibration.signal_per_count = 0.5;
    c.calibration.signal_offset = -100.0;
    c.tracking_step_settle_s = 0.0001;
    c.tracking_flyback_settle_s = 0.0001;
    c.sweep_pattern = Scanner::SweepPattern::Flyback;
    c.focus_settle_s = 0.0001;
    c.stage_x_settle_s = 0.001;
    c.io_margin_s = 0.000050;  // a fake tick takes 25 us
    c.stage_x_min_um = -100.0;
    c.stage_x_max_um = 100.0;
    c.max_result_bytes = 256 * 1024;
    c.sampler_hz = 10000.0;  // 100 us ticks
    c.focus_servo_min_um = -1000.0;
    c.focus_servo_max_um = 0.0;
    c.focus_lost_ticks = 5;
    // Tuned for s_curve() below: 10 counts per code at the zero crossing.
    c.focus_gains = {.kp = 0.03f, .ki = 100.0f, .kd = 0.0f,
                     .setpoint = 2048.0f, .lost = 150.0f, .sign = 1};
    return c;
}

// FES of a sample whose in-focus focus code is `surface`: 2048 in focus,
// -10 counts per code within +/-20 codes, peaks of +/-200 counts, back to
// 2048 beyond +/-60 codes (FES alone can't tell that from being in focus).
uint16_t s_curve(double focus_code, double surface) {
    const double d = focus_code - surface;
    double fes = 0.0;
    if (std::abs(d) <= 20) {
        fes = -10.0 * d;
    } else if (std::abs(d) <= 60) {
        fes = -std::copysign(200.0, d) * (60.0 - std::abs(d)) / 40.0;
    }
    return static_cast<uint16_t>(2048 + std::lround(fes));
}

void start(Scanner& scanner) {
    assert(scanner.start_sampler());
    events.clear();
}

// Let simulated time pass, as core 1's idle loop does.
void idle(uint64_t us) {
    const uint64_t end = clock_us + us;
    while (clock_us < end) {
        tight_loop_contents();
    }
}

unsigned count(char kind, int channel = -1) {
    unsigned n = 0;
    for (const auto& e : events) {
        if (e.kind == kind && (channel < 0 || e.channel == channel)) {
            ++n;
        }
    }
    return n;
}

bool tracking_code_of(Scanner& s, double um, uint16_t& code) {
    return s.conversions().dac_code(Axis::Tracking, um, code);
}
double tracking_um_of(Scanner& s, double code) { return s.conversions().dac_um(Axis::Tracking, code); }
double focus_um_of(Scanner& s, double code) { return s.conversions().dac_um(Axis::Focus, code); }
double signal_of(Scanner& s, double count) { return s.conversions().signal(count); }

Status set_focus(Scanner& s, double um) {
    Scanner::Move m;
    m.focus_um = um;
    Position p;
    return s.move(m, p);
}

Status set_tracking(Scanner& s, double um) {
    Scanner::Move m;
    m.tracking_um = um;
    Position p;
    return s.move(m, p);
}

// Relative stage X move; `moved` is the displacement actually made.
Status jog(Scanner& s, double dx, double speed, double& moved) {
    const double before = s.position().stage_x_um;
    Scanner::Move m;
    m.relative = true;
    m.stage_x_um = dx;
    m.stage_x_speed_um_s = speed;
    Position p;
    const Status status = s.move(m, p);
    moved = p.stage_x_um - before;
    return status;
}

Scanner::Parameters parameters() {
    return {1.25, 0.625, 20, 10, 5, 100, Scanner::Origin::BottomLeft};
}

void close(double actual, double expected, double tolerance = 0.0001) {
    if (!(std::abs(actual - expected) < tolerance)) {
        std::fprintf(stderr, "actual %.9g, expected %.9g\n", actual, expected);
    }
    assert(std::abs(actual - expected) < tolerance);
}

}  // namespace

// ---------------------------------------------------------------------------
// Fake Pico SDK
// ---------------------------------------------------------------------------

absolute_time_t get_absolute_time() { return clock_us; }
absolute_time_t delayed_by_us(absolute_time_t t, uint64_t us) { return t + us; }
int64_t absolute_time_diff_us(absolute_time_t a, absolute_time_t b) {
    return static_cast<int64_t>(b) - static_cast<int64_t>(a);
}
bool time_reached(absolute_time_t t) { return clock_us >= t; }
void sleep_us(uint64_t us) {
    clock_us += us;
    fire_due();
}
void busy_wait_us_32(uint32_t us) { clock_us += us; }
void tight_loop_contents() {
    ++clock_us;
    fire_due();
    if (loop_hook && !in_irq) {
        loop_hook();
    }
}

alarm_pool_t* alarm_pool_create_with_unused_hardware_alarm(uint) {
    static char pool;
    return reinterpret_cast<alarm_pool_t*>(&pool);
}
bool alarm_pool_add_repeating_timer_us(alarm_pool_t*, int64_t delay_us,
                                       repeating_timer_callback_t callback, void* user_data,
                                       repeating_timer_t* out) {
    out->delay_us = delay_us;
    out->callback = callback;
    out->user_data = user_data;
    timer = out;
    timer_due = clock_us + static_cast<uint64_t>(-delay_us);
    return true;
}
uint32_t save_and_disable_interrupts() {
    const uint32_t previous = irq_masked ? 1 : 0;
    irq_masked = true;
    return previous;
}
void restore_interrupts(uint32_t status) {
    irq_masked = status != 0;
    fire_due();
}

void gpio_init(uint p) {
    pins[p] = false;
    ++initialized;
}
void gpio_set_dir(uint, bool) {}
void gpio_put(uint p, bool level) {
    if (p == 16 && pins[p] != level) {
        if (level && !pins[18]) {
            physical_x_pulses += pins[17] ? -1 : 1;
        }
        events.push_back({'S', level, clock_us, physical_x_pulses});
    }
    pins[p] = level;
}
bool gpio_get(uint p) { return pins[p]; }
void gpio_pull_down(uint) {}
void gpio_set_function(uint, int) {}
uint32_t spi_init(spi_inst_t* spi, uint32_t baud) {
    spi->baud = baud;
    return baud;
}
uint spi_get_baudrate(const spi_inst_t* spi) { return spi->baud; }
void spi_set_format(spi_inst_t* spi, unsigned bits, int, int, int) { spi->bits = bits; }
int spi_write16_blocking(spi_inst_t* spi, const uint16_t* data, std::size_t n) {
    assert(spi->bits == 16 && n == 1);
    assert(irq_masked || in_irq);  // foreground DAC writes must not race a tick
    const uint8_t channel = (*data >> 15) & 1;
    dac_codes[channel] = *data & 4095;
    events.push_back({'D', dac_codes[channel], clock_us, physical_x_pulses, channel});
    clock_us += (16000000u + spi->baud - 1) / spi->baud;
    return 1;
}
int spi_write_read_blocking(spi_inst_t* spi, const uint8_t*, uint8_t* rx, std::size_t n) {
    assert(spi->bits == 8 && n == 3);
    assert(irq_masked || in_irq);
    ++adc_reads;
    const uint16_t value = adc_value ? adc_value() : dac_codes[0];
    events.push_back({'A', value, clock_us, physical_x_pulses});
    rx[0] = 0;
    rx[1] = value >> 8;
    rx[2] = value & 255;
    clock_us += (24000000u + spi->baud - 1) / spi->baud;
    if (adc_hook) {
        adc_hook();
    }
    return 3;
}
bool spi_is_busy(spi_inst_t*) { return false; }

// ---------------------------------------------------------------------------
// Configuration and conversions
// ---------------------------------------------------------------------------

static void configuration_entry_point() {
    reset();
    const auto c = microscope::scanner_config();
    assert(initialized == 0 && events.empty());  // making settings performs no IO
    Scanner configured(c);
    assert(configured.configuration_status() == Status::Completed);
    // Startup zeroes both coil currents together, so T and F start known.
    assert(count('D') == 2 && dac_codes[0] == 2048 && dac_codes[1] == 2048);
    assert(std::isfinite(configured.position().tracking_um));
    assert(std::isfinite(configured.position().focus_um));
    start(configured);

    // A refresh re-sends the commanded codes (restores a DAC that powered up late).
    dac_codes[0] = dac_codes[1] = 0;
    configured.refresh_coils();
    assert(count('D') == 2 && dac_codes[0] == 2048 && dac_codes[1] == 2048);

    // The real stage range is +/-6 mm around the power-on position.
    events.clear();
    Scanner::Move beyond;
    beyond.stage_x_um = 6000.5;
    beyond.stage_x_speed_um_s = 1000;
    Position where{};
    assert(configured.move(beyond, where) == Status::InvalidParameters && count('S') == 0);

    reset();
    Scanner unconfigured(Scanner::Config{});
    assert(unconfigured.configuration_status() == Status::InvalidConfiguration);
    assert(!unconfigured.start_sampler() && initialized == 0 && events.empty());
}

static void invalid_configurations() {
    auto expect_invalid = [](const Scanner::Config& c) {
        reset();
        Scanner scanner(c);
        assert(scanner.configuration_status() == Status::InvalidConfiguration);
        assert(initialized == 0 && events.empty());
    };
    auto c = config();
    c.adc.spi = spi0;
    expect_invalid(c);
    c = config();
    c.stage_x_motor.pin_en = c.dac.pin_cs;
    expect_invalid(c);
    c = config();
    c.sweep_pattern = static_cast<Scanner::SweepPattern>(99);
    expect_invalid(c);
    for (double rate : {0.0, 50.0, 30000.0, std::numeric_limits<double>::quiet_NaN()}) {
        c = config();
        c.sampler_hz = rate;
        expect_invalid(c);
    }
    c = config();
    c.focus_lost_ticks = 0;
    expect_invalid(c);
    c = config();
    c.focus_gains.kp = std::numeric_limits<float>::infinity();
    expect_invalid(c);
    c = config();
    c.focus_gains.lost = -1.0f;
    expect_invalid(c);
    c = config();
    c.focus_servo_max_um = 1.0;  // outside the focus calibration
    expect_invalid(c);
    c = config();
    c.focus_servo_min_um = c.focus_servo_max_um;
    expect_invalid(c);
    for (double margin : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        c = config();
        c.io_margin_s = margin;
        expect_invalid(c);
    }
    for (double travel : {-500.0, 0.0, std::numeric_limits<double>::infinity()}) {
        c = config();
        c.calibration.stage_x_um_per_revolution = travel;
        expect_invalid(c);
    }

    // An uncalibrated focus only disables focus moves, the lock and sweeps.
    reset();
    c = config();
    c.calibration.focus.full_scale_um = 0.0;
    Scanner unfocused(c);
    assert(unfocused.configuration_status() == Status::Completed);
    start(unfocused);
    assert(set_focus(unfocused, 0) == Status::InvalidConfiguration);
    assert(unfocused.lock_focus() == Status::InvalidConfiguration);
    assert(set_tracking(unfocused, 100) == Status::Completed);
    assert(unfocused.scan(parameters()).completed());
}

static void conversions() {
    reset();
    Scanner scanner(config());
    uint16_t code;
    int32_t pulses;
    const auto& units = scanner.conversions();
    assert(tracking_code_of(scanner, -500, code) && code == 0);
    assert(tracking_code_of(scanner, 500, code) && code == 4095);
    assert(!tracking_code_of(scanner, 501, code));
    assert(units.stage_x_pulses(500, pulses) && pulses == 1600);
    assert(units.stage_x_pulses(-0.625, pulses) && pulses == -2);
    close(units.stage_x_um(1), 0.3125);
    close(signal_of(scanner, 200), 0);
    assert(units.dac_code(Axis::Focus, 0, code) && code == 0);
    assert(units.dac_code(Axis::Focus, -1000, code) && code == 4095);
    assert(!units.dac_code(Axis::Focus, 0.1, code));
    close(focus_um_of(scanner, 2047.5), -1000.0 * 2047.5 / 4095);  // fractional codes
    assert(std::isnan(focus_um_of(scanner, -0.5)) && std::isnan(focus_um_of(scanner, 4095.5)));
    assert(std::isnan(units.signal(4095.1)));
}

// ---------------------------------------------------------------------------
// Scans (unlocked)
// ---------------------------------------------------------------------------

static void raster_scan() {
    reset();
    Scanner scanner(config());
    start(scanner);
    std::atomic<std::size_t> progress{0};
    Scanner::Result r;
    scanner.scan(parameters(), r, &progress);
    assert(r.completed() && r.rows == 3 && r.columns == 3 && r.samples_acquired == 9);
    assert(progress.load() == 9 && !scanner.busy());
    close(r.final_stage_x_um, 1.25);
    // 1 point every 66.7 ms; the window opens 152 us in: ~660 samples per pixel.
    assert(r.timing.readings_per_point == 665);
    // Each pixel is the mean FES over its window; here the ADC echoes the
    // tracking code, so every pixel matches its own column.
    for (unsigned row = 0; row < 3; ++row) {
        close(r.stage_x_um[row], row * 0.625);
        for (unsigned column = 0; column < 3; ++column) {
            uint16_t code;
            assert(tracking_code_of(scanner, r.tracking_um[column], code));
            close(r.signal[row * 3 + column], signal_of(scanner, code));
            close(r.focus_um[row * 3 + column], focus_um_of(scanner, 2048));  // unlocked
        }
    }
    assert(r.tracking_um[0] < r.tracking_um[1] && r.tracking_um[1] < r.tracking_um[2]);
    assert(count('D', 0) == 9 && count('D', 1) == 0);  // tracking only; focus untouched
    assert(count('S') == 8);  // 4 pulses out, 0 back (no return requested)
}

static void scan_validation() {
    reset();
    auto c = config();
    c.calibration.signal_per_count = 0;
    Scanner uncalibrated(c);
    start(uncalibrated);
    assert(uncalibrated.scan(parameters()).status == Status::InvalidConfiguration);

    // 3 x 3 pixels: 3 + 3 + 2 * 9 floats = 96 bytes.
    reset();
    c = config();
    c.max_result_bytes = 95;
    Scanner limited(c);
    start(limited);
    assert(limited.scan(parameters()).status == Status::MemoryLimit);
    reset();
    c.max_result_bytes = 96;
    Scanner exact(c);
    start(exact);
    assert(exact.scan(parameters()).completed());

    reset();
    Scanner unstarted(config());
    assert(unstarted.scan(parameters()).status == Status::InvalidConfiguration);

    reset();
    Scanner scanner(config());
    start(scanner);
    auto p = parameters();
    p.sweep_hz = 3000;  // 111 us points can't hold a settled window of 2 samples
    assert(scanner.scan(p).status == Status::InvalidParameters);
    p = parameters();
    p.tracking_step_um = 0.01;
    assert(scanner.scan(p).status == Status::ResolutionTooFine);
    p = parameters();
    p.stage_x_extent_um = 101;
    assert(scanner.scan(p).status == Status::InvalidParameters);
    p = parameters();
    p.stage_x_step_um = 0.01;
    assert(scanner.scan(p).status == Status::ResolutionTooFine);
    p = parameters();
    p.sweep_hz = std::numeric_limits<double>::quiet_NaN();
    assert(scanner.scan(p).status == Status::InvalidParameters);
    p = parameters();
    p.origin = static_cast<Scanner::Origin>(255);
    assert(scanner.scan(p).status == Status::InvalidParameters);
    assert(count('D') == 0 && count('S') == 0);  // validation never moves anything
}

static void origins_and_return() {
    using O = Scanner::Origin;
    struct Case {
        O origin;
        double t_min;
        double x_min;
    };
    const Case cases[] = {
        {O::Center, -10, -0.625}, {O::BottomLeft, 0, 0}, {O::BottomRight, 0, -1.25},
        {O::TopLeft, -20, 0},     {O::TopRight, -20, -1.25},
    };
    for (const auto& test : cases) {
        for (int direction : {1, -1}) {
            reset();
            auto c = config();
            c.tracking_origin_um = 7;
            Scanner scanner(c);
            start(scanner);
            // The ADC reports where the stage physically is while sampling.
            adc_value = [] { return static_cast<uint16_t>(1000 + physical_x_pulses); };
            auto p = parameters();
            p.origin = test.origin;
            p.stage_x_extent_um *= direction;
            p.return_to_origin = true;
            auto r = scanner.scan(p);
            assert(r.completed() && physical_x_pulses == 0);
            close(r.final_stage_x_um, 0);
            const double first_x = test.x_min + (direction < 0 ? 1.25 : 0);
            for (unsigned row = 0; row < 3; ++row) {
                const double x = first_x + direction * static_cast<double>(row) * 0.625;
                close(r.stage_x_um[row], x);
                for (unsigned column = 0; column < 3; ++column) {
                    close(r.signal[row * 3 + column], signal_of(scanner, 1000 + x / 0.3125));
                }
            }
            for (unsigned column = 0; column < 3; ++column) {
                uint16_t expected;
                assert(tracking_code_of(scanner, 7 + test.t_min + column * 10, expected));
                close(r.tracking_um[column], tracking_um_of(scanner, expected) - 7);
            }
        }
    }
    // Origin fits the DAC, rectangle doesn't; stage range exceeded.
    reset();
    auto c = config();
    c.tracking_origin_um = 490;
    Scanner near_edge(c);
    start(near_edge);
    assert(near_edge.scan(parameters()).status == Status::InvalidParameters);
    reset();
    c = config();
    c.stage_x_min_um = -0.5;
    c.stage_x_max_um = 0.5;
    Scanner limited(c);
    start(limited);
    auto p = parameters();
    p.origin = O::Center;
    assert(limited.scan(p).status == Status::InvalidParameters && count('S') == 0);
}

static void zigzag_order() {
    reset();
    auto c = config();
    c.sweep_pattern = Scanner::SweepPattern::Zigzag;
    Scanner scanner(c);
    start(scanner);
    std::vector<std::size_t> order;
    std::atomic<std::size_t> progress{0};
    Scanner::Result r;
    scanner.scan(parameters(), r, &progress);
    assert(r.completed() && r.zigzag && r.samples_acquired == 9);
    for (unsigned column = 0; column < 3; ++column) {
        uint16_t code;
        assert(tracking_code_of(scanner, r.tracking_um[column], code));
        for (unsigned row = 0; row < 3; ++row) {
            close(r.signal[row * 3 + column], signal_of(scanner, code));
        }
    }
    assert(count('D', 0) == 1 + 3 * 2);  // no flyback writes between rows
    assert(Scanner::pixel_index(r, 2) == 2 && Scanner::pixel_index(r, 3) == 5);
    assert(Scanner::pixel_index(r, 5) == 3 && Scanner::pixel_index(r, 6) == 6);
}

static void cancellation_and_faults() {
    reset();
    Scanner scanner(config());
    start(scanner);
    std::atomic<std::size_t> progress{0};
    Scanner::Result r;
    adc_hook = [&] {
        if (progress.load() == 1) {
            assert(scanner.busy());
            assert(scanner.scan(parameters()).status == Status::Busy);
            scanner.cancel();
        }
    };
    scanner.scan(parameters(), r, &progress);
    assert(r.status == Status::Cancelled && r.samples_acquired == 1);
    assert(std::isfinite(r.signal[0]) && std::isnan(r.signal[1]) && !scanner.busy());
    adc_hook = {};
    assert(scanner.scan(parameters()).completed());  // cancellation doesn't poison the next scan

    events.clear();
    pins[19] = true;
    assert(scanner.scan(parameters()).status == Status::MotorDiagnostic);
    assert(count('D') == 0 && count('S') == 0);
    pins[19] = false;

    // A stall before the second pixel's window misses its deadline.
    bool stalled = false;
    loop_hook = [&] {
        if (progress.load() == 1 && !stalled) {
            stalled = true;
            clock_us += 1000000;
        }
    };
    scanner.scan(parameters(), r, &progress);
    assert(r.status == Status::TimingOverrun && r.samples_acquired == 1);
    assert(r.timing.stage == Scanner::TimingStage::AdcStart);  // the window opened late

    // STOP during the stage move: the move stops after the current step.
    loop_hook = [&] {
        if (pins[16]) {
            scanner.cancel();
        }
    };
    const int32_t before = physical_x_pulses;
    r = scanner.scan(parameters());
    assert(r.status == Status::Cancelled && !pins[16]);
    assert(physical_x_pulses - before == 1);
}

// ---------------------------------------------------------------------------
// Focus servo
// ---------------------------------------------------------------------------

static void servo_lock_follow_and_loss() {
    reset();
    Scanner scanner(config());
    start(scanner);
    auto* servo = scanner.focus_servo();
    double surface = 1500;
    adc_value = [&] { return s_curve(dac_codes[1], surface); };

    assert(set_focus(scanner, focus_um_of(scanner, 1510)) == Status::Completed);
    events.clear();
    assert(scanner.lock_focus() == Status::Completed && servo->locked());
    idle(20000);
    assert(std::abs(servo->focus_code() - 1500) <= 1);
    // Bumpless: the first correction starts from where focus was.
    assert(std::abs(static_cast<int>(events[1].value) - 1510) <= 5);

    // The surface moves within the capture range: focus follows.
    surface = 1525;
    idle(20000);
    assert(std::abs(servo->focus_code() - 1525) <= 1);
    close(scanner.position().focus_um, focus_um_of(scanner, servo->focus_code()));

    // Focus belongs to the servo while locked.
    assert(set_focus(scanner, -100) == Status::FocusLocked);
    Scanner::Sweep sweep;
    scanner.focus_sweep({-300, -400, 100}, sweep);
    assert(sweep.status == Status::FocusLocked);

    // Loss: a jump the slow loop can't follow within lost_ticks.
    auto gains = servo->gains();
    gains.kp = 0.0f;
    gains.ki = 1.0f;
    gains.lost = 100.0f;
    servo->set_gains(gains);
    surface = 1540;  // FES jumps to 2048 + 150 for d = -15 codes
    idle(2000);
    assert(servo->lost() && !servo->locked());
    assert(std::abs(servo->focus_code() - 1525) <= 1);  // held where it was

    // Unlock, relock (clears lost) and output limits.
    servo->unlock();
    assert(set_focus(scanner, focus_um_of(scanner, 1540)) == Status::Completed);
    assert(scanner.lock_focus() == Status::Completed && !servo->lost());
    idle(1000);
    servo->unlock();
    idle(1000);
    assert(!servo->locked());
}

static void servo_output_limits() {
    reset();
    auto c = config();
    // Servo limits: codes 1000..2000 (focus -244.2 .. -488.4 um).
    c.focus_servo_min_um = -1000.0 * 2000 / 4095;
    c.focus_servo_max_um = -1000.0 * 1000 / 4095;
    Scanner scanner(c);
    start(scanner);
    auto* servo = scanner.focus_servo();
    double surface = 1990;
    adc_value = [&] { return s_curve(dac_codes[1], surface); };
    assert(set_focus(scanner, focus_um_of(scanner, 1990)) == Status::Completed);
    assert(scanner.lock_focus() == Status::Completed);
    idle(10000);
    assert(servo->locked());
    surface = 2015;  // beyond the 2000 limit, inside the capture range
    idle(10000);
    assert(servo->lost() && servo->focus_code() <= 2000);
}

static void locked_scan_measures_height() {
    reset();
    Scanner scanner(config());
    start(scanner);
    auto* servo = scanner.focus_servo();
    // A tilted surface: in focus at a code that rises with tracking and stage X.
    auto surface = [] { return 1500.0 + 0.05 * (dac_codes[0] - 2048.0) + 3.0 * physical_x_pulses; };
    adc_value = [&] { return s_curve(dac_codes[1], surface()); };
    assert(set_focus(scanner, focus_um_of(scanner, 1500)) == Status::Completed);
    assert(scanner.lock_focus() == Status::Completed);
    idle(10000);

    auto r = scanner.scan(parameters());
    assert(r.completed() && r.samples_acquired == 9 && servo->locked());
    for (unsigned row = 0; row < 3; ++row) {
        for (unsigned column = 0; column < 3; ++column) {
            uint16_t code;
            assert(tracking_code_of(scanner, r.tracking_um[column], code));
            const double expected = 1500.0 + 0.05 * (code - 2048.0) + 3.0 * (row * 2);
            // Height from the coil current, within half a code (0.12 um).
            close(r.focus_um[row * 3 + column], focus_um_of(scanner, expected), 0.13);
            // ...and the FES residual stays at the setpoint.
            close(r.signal[row * 3 + column], signal_of(scanner, 2048), 2.0);
        }
    }

    // Losing lock mid-scan stops it, keeping the completed pixels.
    std::atomic<std::size_t> progress{0};
    double jump = 0;
    adc_value = [&] { return s_curve(dac_codes[1], surface() + jump); };
    auto gains = servo->gains();
    gains.lost = 100.0f;
    gains.kp = 0.0f;
    gains.ki = 1.0f;
    servo->set_gains(gains);
    adc_hook = [&] {
        if (progress.load() == 4) {
            jump = 15;
        }
    };
    scanner.scan(parameters(), r, &progress);
    assert(r.status == Status::FocusLost && r.samples_acquired == 4);
    assert(std::isfinite(r.focus_um[3]) && std::isnan(r.focus_um[4]));

    // Unlocked scans still work after a loss.
    adc_hook = {};
    assert(!servo->locked() && scanner.scan(parameters()).completed());
}

static void focus_sweep() {
    reset();
    Scanner scanner(config());
    start(scanner);
    adc_value = [] { return s_curve(dac_codes[1], 2000); };
    std::atomic<std::size_t> progress{0};
    Scanner::Sweep s;
    // 200 um/s = 1221 us per code (0.244 um).
    scanner.focus_sweep({focus_um_of(scanner, 1900), focus_um_of(scanner, 2100), 200}, s, &progress);
    assert(s.completed_ok() && s.points == 201 && s.completed == 201 && progress.load() == 201);
    for (unsigned i = 0; i < s.points; ++i) {
        close(s.focus_um[i], focus_um_of(scanner, 1900 + i), 0.001);
        close(s.fes[i], s_curve(1900 + i, 2000));
    }
    assert(scanner.focus_servo()->focus_code() == 2100);
    // Ramped to the start one code at a time: 2048 -> 1900, then 1900 -> 2100.
    assert(count('D', 1) == 148 + 201);

    scanner.focus_sweep({focus_um_of(scanner, 1900), focus_um_of(scanner, 2100), 1000}, s);
    assert(s.status == Status::InvalidParameters);  // < 2 samples per code
    scanner.focus_sweep({0, 1, 100}, s);
    assert(s.status == Status::InvalidParameters);  // outside the calibration
    adc_hook = [&] {
        if (progress.load() == 10) {
            scanner.cancel();
        }
    };
    scanner.focus_sweep({focus_um_of(scanner, 2100), focus_um_of(scanner, 2000), 200}, s, &progress);
    assert(s.status == Status::Cancelled && s.completed == 10 && std::isnan(s.fes[10]));
}

// ---------------------------------------------------------------------------
// Moves
// ---------------------------------------------------------------------------

static void moves() {
    reset();
    auto c = config();
    c.focus_settle_s = 0.0004;
    Scanner scanner(c);
    start(scanner);
    Position p{};
    Scanner::Move m;
    m.stage_x_um = 10;
    m.stage_x_speed_um_s = 100;
    m.tracking_um = -100;
    m.focus_um = -200;
    assert(scanner.move(m, p) == Status::Completed && physical_x_pulses == 32);
    uint16_t t_code, f_code;
    assert(tracking_code_of(scanner, -100, t_code));
    assert(scanner.conversions().dac_code(Axis::Focus, -200, f_code));
    assert(dac_codes[0] == t_code && dac_codes[1] == f_code);
    close(p.stage_x_um, 10);

    // Any out-of-range axis rejects the whole move before anything changes.
    events.clear();
    m = {};
    m.stage_x_um = 0;
    m.stage_x_speed_um_s = 100;
    m.focus_um = 1;
    assert(scanner.move(m, p) == Status::InvalidParameters && count('D') == 0 && count('S') == 0);

    // Relative moves start from the current position; other axes stay put.
    m = {};
    m.relative = true;
    m.tracking_um = 10;
    assert(scanner.move(m, p) == Status::Completed);
    uint16_t expected;
    assert(tracking_code_of(scanner, tracking_um_of(scanner, t_code) + 10, expected));
    assert(dac_codes[0] == expected && dac_codes[1] == f_code);

    // Focus only: waits focus_settle (400 us), not the stage's 1 ms.
    const uint64_t before = clock_us;
    assert(set_focus(scanner, -300) == Status::Completed);
    assert(clock_us - before >= 400 && clock_us - before < 1000);

    // Interrupted stage move reports the actual displacement.
    loop_hook = [&] {
        if (pins[16]) {
            scanner.cancel();
        }
    };
    double moved = 0;
    assert(jog(scanner, 1, 100, moved) == Status::Cancelled);
    close(moved, 0.3125);
    loop_hook = {};

    uint16_t raw = 0;
    assert(scanner.read_adc(raw) == Status::Completed && raw == dac_codes[0]);
}

static void inverted_x_axis() {
    for (bool forward : {true, false}) {
        reset();
        auto c = config();
        c.calibration.stage_x_dir = forward;
        c.stage_x_min_um = -1000;
        c.stage_x_max_um = 1000;
        Scanner scanner(c);
        start(scanner);
        const int sign = forward ? 1 : -1;
        uint32_t rate = 0;
        assert(scanner.conversions().stage_x_rate(100, rate) && rate == 320);
        close(scanner.conversions().um_per_pulse(), sign * 0.3125);
        double moved = 0;
        assert(jog(scanner, 500, 1000, moved) == Status::Completed);
        assert(physical_x_pulses == sign * 1600);
        close(moved, 500);
        auto p = parameters();
        p.return_to_origin = true;
        p.stage_x_extent_um = -1.25;
        auto r = scanner.scan(p);
        assert(r.completed() && physical_x_pulses == sign * 1600);
        assert(r.stage_x_um[2] < r.stage_x_um[0]);
    }
}

static void motor_timing() {
    reset();
    drivers::TMC2209 motor(config().stage_x_motor);
    assert(!motor.start_move(1, 1000));  // disabled
    motor.enable(true);
    assert(motor.start_move(2, 30000));
    for (int i = 0; i < 4; ++i) {
        clock_us += 1000;  // consistently much slower than requested
        motor.poll();
    }
    assert(!motor.busy() && motor.completed_steps() == 2 && motor.late());
    assert(events.size() == 4);  // no compressed bursts and no starvation
    assert(motor.start_move(-1, 1000));
    clock_us += 500;
    motor.poll();
    assert(motor.abort() == -1 && motor.completed_steps() == -1 && !pins[16]);
    motor.enable(false);
    assert(!motor.start_move(1, 1000));
}

// ---------------------------------------------------------------------------
// Serial protocol
// ---------------------------------------------------------------------------

namespace {

struct Session {
    Scanner& scanner;
    std::vector<std::string> replies;
    io::Commands commands;

    explicit Session(Scanner& s)
        : scanner(s),
          commands(s, [](void* context, const char* line) {
              static_cast<std::vector<std::string>*>(context)->emplace_back(line);
          }, &replies) {}

    void send(const std::string& line) {
        for (char c : line + "\n") {
            commands.feed(c);
        }
    }
    // Run the queued job, then poll until its DONE line.
    void finish() {
        commands.work();
        for (int i = 0; i < 1000; ++i) {
            commands.poll();
            if (replies.back().rfind("DONE ", 0) == 0) {
                return;
            }
        }
        assert(false);
    }
    std::size_t lines_starting(const std::string& prefix) const {
        std::size_t n = 0;
        for (const auto& line : replies) {
            n += line.rfind(prefix, 0) == 0 ? 1 : 0;
        }
        return n;
    }
};

bool starts_with(const std::string& text, const std::string& prefix) {
    return text.rfind(prefix, 0) == 0;
}

}  // namespace

static void protocol_basics() {
    reset();
    Scanner scanner(config());
    start(scanner);
    Session s(scanner);
    s.send("PING");
    assert(s.replies.back() == "PONG 3\n");
    char start_position[96];
    std::snprintf(start_position, sizeof(start_position), "SX=0 T=%.17g F=%.17g\n",
                  tracking_um_of(scanner, 2048), focus_um_of(scanner, 2048));
    s.send("POS");
    assert(s.replies.back() == std::string("POS ") + start_position);
    for (const char* bad : {"MOVE_ABS", "MOVE_ABS SX=1", "MOVE_ABS T=1 SPEED=100",
                            "MOVE_ABS SX=nan SPEED=100", "MOVE_ABS T=1 T=2", "MOVE_ABS Q=1",
                            "ADC 1", "POS 1", "LOCK", "LOCK 2", "SERVO SIGN=2", "SERVO LOST=-1",
                            "SERVO KP=x", "STREAM", "STREAM HZ=51", "STREAM HZ=-1",
                            "FSWEEP F0=-100 F1=-200", "SCAN SX=0 SX_STEP=1 T=0 T_STEP=1 HZ=1",
                            "SCAN SX=0 SX_STEP=1 T=0 T_STEP=1 HZ=1 SPEED=1 SAMPLES=2"}) {
        s.send(bad);
        assert(s.replies.back() == "ERR SYNTAX\n");
    }
    s.send(std::string(256, ' ') + "ADC");
    assert(s.replies.back() == "ERR LINE\n");

    // STOP before the worker starts still cancels the queued move.
    s.send("MOVE_REL SX=10 SPEED=100");
    assert(s.replies.back() == "OK MOVE_REL\n");
    s.send("MOVE_ABS F=10");
    assert(s.replies.back() == "ERR BUSY\n");
    s.send("POS");  // positions are atomics: fine while a job is pending
    assert(starts_with(s.replies.back(), "POS SX=0 "));
    s.send("STOP");
    s.finish();
    assert(s.replies.back() == std::string("DONE MOVE_REL 8 ") + start_position);

    s.send("MOVE_ABS SX=10 T=-100 F=-200 SPEED=100");
    s.finish();
    assert(starts_with(s.replies.back(), "DONE MOVE_ABS 0 SX=10 T=") && physical_x_pulses == 32);
    s.send("ADC");
    s.finish();
    assert(starts_with(s.replies.back(), "DONE ADC 0 "));
}

static void protocol_scan_and_fetch() {
    reset();
    Scanner scanner(config());
    start(scanner);
    Session s(scanner);
    s.send("SCAN SX=1.25 SX_STEP=0.625 T=20 T_STEP=10 HZ=5 SPEED=100 ORIGIN=BOTTOM_LEFT");
    assert(s.replies.back() == "OK SCAN\n");
    s.send("FETCH");
    assert(s.replies.back() == "ERR BUSY\n");
    s.finish();
    assert(s.replies.back() == "DONE SCAN 0 3 3 9 0 0\n");
    assert(s.lines_starting("P ") == 9);  // every pixel streamed before DONE
    assert(physical_x_pulses == 0);       // RETURN defaults to 1

    s.replies.clear();
    s.send("FETCH");
    assert(s.replies.back() == "BEGIN 0 3 3 9 0 0\n");
    s.send("ADC");
    assert(s.replies.back() == "ERR BUSY\n");
    for (unsigned i = 0; i < 16; ++i) {
        s.commands.poll();
    }
    assert(s.replies.back() == "END\n");
    assert(starts_with(s.replies[2], "SX 0 0") && starts_with(s.replies[5], "T 0 "));
    assert(starts_with(s.replies[8], "P 0 ") && s.lines_starting("P ") == 9);
    s.send("FETCH");
    s.send("STOP");
    assert(s.replies[s.replies.size() - 2] == "ABORT FETCH\n");

    // Live streaming: records go out while the scan runs (here, from a hook
    // inside the scan standing in for core 0's loop).
    s.replies.clear();
    s.send("SCAN SX=0 SX_STEP=1 T=20 T_STEP=10 HZ=5 SPEED=100");
    bool polled_during_scan = false;
    adc_hook = [&] {
        s.commands.poll();
        polled_during_scan = polled_during_scan || s.lines_starting("P ") > 0;
    };
    s.finish();
    adc_hook = {};
    assert(polled_during_scan && s.lines_starting("P ") == 3);
}

static void protocol_servo_and_stream() {
    reset();
    Scanner scanner(config());
    start(scanner);
    Session s(scanner);
    adc_value = [] { return s_curve(dac_codes[1], 2000); };

    s.send("SERVO");
    assert(s.replies.back() ==
           "SERVO KP=0.0299999993 KI=100 KD=0 SET=2048 LOST=150 SIGN=1 STATE=UNLOCKED RATE=10000\n");
    s.send("SERVO KP=0.05 SIGN=-1");
    assert(starts_with(s.replies.back(), "SERVO KP=0.0500000007 KI=100 ") &&
           s.replies.back().find("SIGN=-1") != std::string::npos);
    s.send("SERVO SIGN=1 KP=0.03");

    s.send("FSWEEP F0=-463.98 F1=-512.82 SPEED=200");
    assert(s.replies.back() == "OK FSWEEP\n");
    s.finish();
    assert(s.replies.back() == "DONE FSWEEP 0 201 201\n");  // codes 1900..2100
    assert(s.lines_starting("W ") == 201 && s.lines_starting("W 0 1900 -463.") == 1);
    assert(s.lines_starting("W 200 2100 -512.") == 1);

    s.send("MOVE_ABS F=-488.4");  // code 2000: in focus
    s.finish();
    s.send("LOCK 1");
    assert(s.replies.back() == "OK LOCK\n");
    s.send("SERVO");
    assert(s.replies.back().find("STATE=LOCKED") != std::string::npos);
    s.send("MOVE_ABS F=-100");
    s.finish();
    assert(starts_with(s.replies.back(), "DONE MOVE_ABS 13 "));
    s.send("FSWEEP F0=-100 F1=-200 SPEED=100");
    s.finish();
    assert(starts_with(s.replies.back(), "DONE FSWEEP 13 "));

    s.send("STREAM HZ=10");
    assert(s.replies.back() == "OK STREAM\n");
    idle(1000);
    s.commands.poll();  // not due yet
    assert(s.lines_starting("TLM ") == 0);
    idle(100000);
    s.commands.poll();  // due: statistics requested
    idle(200);
    s.commands.poll();  // published by the next tick: sent
    assert(s.lines_starting("TLM ") == 1);
    const auto& tlm = s.replies.back();
    assert(starts_with(tlm, "TLM MS=") && tlm.find(" LOCK=1 LOST=0 ") != std::string::npos);
    // One interval of readings while locked in focus (not the sweep before).
    assert(tlm.find(" FES=2048 FES_MIN=2048 FES_MAX=2048 ") != std::string::npos);
    assert(tlm.find(" STATE=IDLE PROG=") != std::string::npos);
    s.send("STREAM HZ=0");
    idle(200000);
    s.commands.poll();
    assert(s.lines_starting("TLM ") == 1);  // stopped

    s.send("LOCK 0");
    assert(s.replies.back() == "OK LOCK\n" && !scanner.focus_servo()->locked());
    s.send("MOVE_REL SX=1 SPEED=100");
    s.send("LOCK 1");
    assert(s.replies.back() == "ERR BUSY\n");
    s.finish();
}

int main() {
    configuration_entry_point();
    invalid_configurations();
    conversions();
    raster_scan();
    scan_validation();
    origins_and_return();
    zigzag_order();
    cancellation_and_faults();
    servo_lock_follow_and_loss();
    servo_output_limits();
    locked_scan_measures_height();
    focus_sweep();
    moves();
    inverted_x_axis();
    motor_timing();
    protocol_basics();
    protocol_scan_and_fetch();
    protocol_servo_and_stream();
    std::puts("scan, servo and protocol tests passed");
}
