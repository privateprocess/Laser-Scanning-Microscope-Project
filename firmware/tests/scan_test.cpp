// Host simulation of the actual drivers + scanner, not a model of scan logic.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <vector>
#include <string>
#include "io/commands.h"
#include "scan/scan.h"
#include "microscope_config.h"
#include "hardware/gpio.h"

using scan::Scanner;
using Status = Scanner::Status;
spi_inst_t fake_spi[2]{};
namespace {
uint64_t clock_us = 0;
bool pins[30]{};
unsigned initialized = 0;
uint16_t dac_code = 0;
uint16_t dac_codes[2]{};
int32_t physical_x_pulses = 0;
unsigned adc_reads = 0;
uint64_t extra_adc_delay = 0;
uint64_t extra_dac_delay = 0;
std::function<uint16_t()> adc_value;
std::function<void()> adc_hook;
std::function<void()> loop_hook;
std::function<void(uint64_t)> deadline_hook;
struct Event { char kind; uint16_t value; uint64_t time; int32_t x_pulses = 0; uint8_t channel = 0; };
std::vector<Event> events;
void reset() {
    clock_us = 0; initialized = 0; adc_reads = 0; extra_adc_delay = 0; extra_dac_delay = 0;
    physical_x_pulses = 0; dac_code = 0; dac_codes[0] = dac_codes[1] = 0;
    adc_hook = {}; loop_hook = {}; adc_value = {}; deadline_hook = {}; events.clear();
    for (bool& pin : pins) { pin = false; }
}
Scanner::Config config() {
    // Explicit simulation fixture, independent of real microscope tuning.
    Scanner::Config c;
    c.dac = {spi0, 2, 3, 5, 6, 20000000,
        drivers::MCP4922::Gain::x1, drivers::MCP4922::Buffering::Buffered};
    c.adc = {spi1, 10, 11, 12, 13, 1000000};
    c.motor = {16, 17, 18, 20, 21, 19, false, drivers::TMC2209::Microsteps::x8};
    c.calibration.dac_y = {-500.0, 500.0};
    c.calibration.dac_z = {0.0, -1000.0};
    c.calibration.slow_um_per_revolution = 500.0;
    c.calibration.motor_full_steps_per_revolution = 200;
    c.calibration.z_um_per_count = 0.5;
    c.calibration.z_offset_um = -100.0;
    c.fast_settle_s = 0.0001;
    c.fast_flyback_settle_s = 0.0001;
    c.sweep_pattern = Scanner::SweepPattern::Flyback; // legacy raster coverage
    c.fine_settle_s = 0.0001;
    c.slow_settle_s = 0.001;
    c.io_margin_s = 0.000050; // general simulation allowance; fixed deadline cases use timing_config()
    c.max_slow_travel_um = 100.0;
    c.max_result_bytes = 256 * 1024;
    return c;
}
Scanner::Parameters parameters() { return {1.25, 0.625, 20, 10, 5, 100, Scanner::Origin::BottomLeft}; }
void close(double actual, double expected) {
    if (std::abs(actual - expected) >= 0.0001) {
        std::fprintf(stderr, "actual %.9g, expected %.9g\n", actual, expected);
    }
    assert(std::abs(actual - expected) < 0.0001);
}
}
absolute_time_t get_absolute_time() { return clock_us; }
absolute_time_t delayed_by_us(absolute_time_t t, uint64_t us) {
    if (deadline_hook) { deadline_hook(us); }
    return t + us;
}
int64_t absolute_time_diff_us(absolute_time_t a, absolute_time_t b) {
    return static_cast<int64_t>(b) - static_cast<int64_t>(a);
}
bool time_reached(absolute_time_t t) { return clock_us >= t; }
void sleep_us(uint64_t us) { clock_us += us; }
void tight_loop_contents() {
    ++clock_us;
    if (loop_hook) { loop_hook(); }
}
void gpio_init(uint p) { pins[p] = false; ++initialized; }
void gpio_set_dir(uint, bool) {}
void gpio_put(uint p, bool level) {
    if (p == 16 && pins[p] != level) {
        if (level && !pins[18]) { physical_x_pulses += pins[17] ? -1 : 1; }
        events.push_back({'S', level, clock_us, physical_x_pulses});
    }
    pins[p] = level;
}
bool gpio_get(uint p) { return pins[p]; }
void gpio_pull_down(uint) {}
void gpio_set_function(uint, int) {}
uint32_t spi_init(spi_inst_t* spi, uint32_t baud) { spi->baud = baud; return baud; }
uint spi_get_baudrate(const spi_inst_t* spi) { return spi->baud; }
void spi_set_format(spi_inst_t* spi, unsigned bits, int, int, int) { spi->bits = bits; }
int spi_write16_blocking(spi_inst_t* spi, const uint16_t* data, std::size_t count) {
    assert(spi->bits == 16 && count == 1);
    const uint8_t channel = (*data >> 15) & 1;
    dac_codes[channel] = *data & 4095;
    if (channel == 0) { dac_code = dac_codes[0]; }
    events.push_back({'D', dac_codes[channel], clock_us, physical_x_pulses, channel});
    clock_us += (16000000u + spi->baud - 1) / spi->baud + extra_dac_delay;
    return 1;
}
int spi_write_read_blocking(spi_inst_t* spi, const uint8_t*, uint8_t* rx, std::size_t count) {
    assert(spi->bits == 8 && count == 3);
    events.push_back({'A', dac_code, clock_us, physical_x_pulses});
    ++adc_reads;
    const uint16_t value = adc_value ? adc_value() : dac_code;
    rx[0] = 0; rx[1] = value >> 8; rx[2] = value & 255;
    clock_us += (24000000u + spi->baud - 1) / spi->baud + extra_adc_delay;
    if (adc_hook) { adc_hook(); }
    return 3;
}
bool spi_is_busy(spi_inst_t*) { return false; }

static void configuration_entry_point() {
    reset(); const auto c = microscope::scanner_config();
    assert(initialized == 0 && events.empty()); // making settings performs no IO
    Scanner configured(c);
    assert(configured.configuration_status() == Status::Completed);
    reset(); Scanner unconfigured(Scanner::Config{});
    assert(unconfigured.configuration_status() == Status::InvalidConfiguration);
    assert(initialized == 0 && events.empty());
}

static void raster_and_conversions() {
    reset(); Scanner scanner(config());
    assert(scanner.configuration_status() == Status::Completed);
    uint16_t code; int32_t pulses;
    assert(scanner.fast_code(-500, code) && code == 0);
    assert(scanner.fast_code(500, code) && code == 4095);
    assert(!scanner.fast_code(501, code));
    assert(scanner.slow_pulses(500, pulses) && pulses == 1600);
    assert(scanner.slow_pulses(-0.625, pulses) && pulses == -2);
    close(scanner.slow_um(1), 0.3125);
    close(scanner.z_um(200), 0);
    auto r = scanner.scan(parameters());
    assert(r.completed() && r.rows == 3 && r.columns == 3 && r.samples_acquired == 9);
    assert(!scanner.busy());
    close(r.final_x_um, 1.25);
    unsigned rising = 0, writes = 0, reads = 0;
    uint16_t last = 0;
    char last_transfer = 'A';
    for (const auto& e : events) {
        if (e.kind == 'S') { rising += e.value; continue; }
        // Every positioning write is followed by sampling that position before
        // the next write, including last-column sampling before flyback.
        if (e.kind == 'D') {
            assert(last_transfer == 'A'); last = e.value; ++writes;
        } else {
            assert(last_transfer == 'D' && e.value == last);
            close(r.z_um[reads], -100 + 0.5 * last);
            close(r.y_um[reads % 3], scanner.fast_um(last));
            ++reads;
        }
        last_transfer = e.kind;
    }
    assert(writes == 9 && reads == 9 && rising == 4);
    for (unsigned y = 0; y < 3; ++y) {
        close(r.x_um[y], y * 0.625);
        assert(r.y_um[0] < r.y_um[1] && r.y_um[1] < r.y_um[2]);
    }
}

static void invalid_inputs_have_no_motion() {
    reset(); auto c = config(); c.adc.spi = spi0;
    Scanner invalid(c);
    assert(initialized == 0 && invalid.scan(parameters()).status == Status::InvalidConfiguration);
    c = config(); c.motor.pin_en = c.dac.pin_cs;
    Scanner conflict(c); assert(initialized == 0);
    c = config(); c.calibration.z_um_per_count = 0;
    Scanner uncalibrated(c);
    assert(uncalibrated.configuration_status() == Status::Completed);
    assert(uncalibrated.scan(parameters()).status == Status::InvalidConfiguration);
    c = config(); c.max_result_bytes = 59; // 3*3 Z + 3 X + 3 Y = 60 bytes
    Scanner limited(c);
    assert(limited.scan(parameters()).status == Status::MemoryLimit);
    assert(events.empty());
    c = config(); c.max_result_bytes = 60;
    Scanner exact(c); assert(exact.scan(parameters()).completed());
    events.clear();
    Scanner scanner(config());
    auto p = parameters(); p.sweep_hz = 1e9;
    assert(scanner.scan(p).status == Status::InvalidParameters);
    p = parameters(); p.y_resolution_um = 0.01;
    assert(scanner.scan(p).status == Status::ResolutionTooFine);
    p = parameters(); p.x_extent_um = 101;
    assert(scanner.scan(p).status == Status::InvalidParameters);
    p = parameters(); p.x_resolution_um = 0.01;
    assert(scanner.scan(p).status == Status::ResolutionTooFine);
    p = parameters(); p.sweep_hz = std::numeric_limits<double>::quiet_NaN();
    assert(scanner.scan(p).status == Status::InvalidParameters);
    p = parameters(); p.y_resolution_um = 0;
    assert(scanner.scan(p).status == Status::InvalidParameters);
    p = parameters(); p.origin = static_cast<Scanner::Origin>(255);
    assert(scanner.scan(p).status == Status::InvalidParameters);
    assert(events.empty());
    c = config(); c.max_slow_travel_um = 0.6;
    Scanner rounded_limit(c);
    p = parameters(); p.x_extent_um = 0.6;
    // Nearest pulse would reach 0.625 um, outside the configured travel bound.
    assert(rounded_limit.scan(p).status == Status::InvalidParameters);
    assert(events.empty());
}

static void negative_y_and_endpoints() {
    reset(); Scanner scanner(config()); auto p = parameters();
    p.y_resolution_um = 6; p.x_extent_um = -1.4; p.origin = Scanner::Origin::BottomRight;
    auto r = scanner.scan(p);
    assert(r.completed() && r.rows == 3 && r.columns == 4);
    close(r.final_x_um, -1.25); close(r.x_um[2], -1.25);
    assert(r.y_um[3] < p.y_extent_um);
    p.y_extent_um = 0; p.x_extent_um = 0;
    auto single = scanner.scan(p);
    assert(single.completed() && single.rows == 1 && single.columns == 1);
}

static void cancellation_busy_and_faults() {
    reset(); Scanner scanner(config());
    adc_hook = [&] {
        assert(scanner.busy());
        assert(scanner.scan(parameters()).status == Status::Busy);
        scanner.cancel();
    };
    auto cancelled = scanner.scan(parameters());
    assert(cancelled.status == Status::Cancelled && cancelled.samples_acquired == 1);
    assert(std::isnan(cancelled.z_um[1]) && !scanner.busy());
    adc_hook = {};
    assert(scanner.scan(parameters()).completed()); // cancellation doesn't poison next scan
    events.clear(); pins[19] = true;
    assert(scanner.scan(parameters()).status == Status::MotorDiagnostic);
    assert(events.empty()); pins[19] = false;
    extra_adc_delay = 1000000;
    assert(scanner.scan(parameters()).status == Status::TimingOverrun);
    extra_adc_delay = 0; events.clear();
    loop_hook = [&] { if (pins[16]) { scanner.cancel(); } };
    auto stopped = scanner.scan(parameters());
    assert(stopped.status == Status::Cancelled && !pins[16]);
    close(stopped.final_x_um, 0.3125); // stop after the first rising edge
}

static void physical_origins() {
    using O = Scanner::Origin;
    struct Case { O origin; double x_min; double y_min; };
    const Case cases[] = {
        {O::Center, -10, -0.625}, {O::BottomLeft, 0, 0},
        {O::BottomRight, 0, -1.25}, {O::TopLeft, -20, 0},
        {O::TopRight, -20, -1.25},
    };
    for (const auto& test : cases) {
        for (int direction : {1, -1}) {
            reset(); auto c = config(); c.fast_origin_um = 7;
            Scanner scanner(c); auto p = parameters();
            p.origin = test.origin; p.x_extent_um *= direction;
            auto r = scanner.scan(p);
            assert(r.completed());
            const double first_y = test.y_min + (direction < 0 ? 1.25 : 0);
            for (unsigned y = 0; y < 3; ++y) { close(r.x_um[y], first_y + direction * static_cast<double>(y) * 0.625); }
            unsigned sample = 0;
            for (const auto& e : events) {
                if (e.kind != 'A') { continue; }
                const unsigned row = sample / 3, col = sample % 3;
                uint16_t expected;
                assert(scanner.fast_code(7 + test.x_min + col * 10, expected));
                assert(e.value == expected); // actual DAC commands, not just relabeled data
                close(r.y_um[col], scanner.fast_um(expected) - 7);
                close(e.x_pulses * 0.3125, r.x_um[row]); // actual motor location at sampling
                ++sample;
            }
            assert(sample == 9);
            close(r.final_x_um, r.x_um[2]);
        }
    }
    reset(); auto c = config(); c.fast_origin_um = 490;
    Scanner near_edge(c); auto p = parameters(); p.origin = O::BottomLeft;
    assert(near_edge.scan(p).status == Status::InvalidParameters);
    assert(events.empty()); // origin fits DAC, rectangle doesn't

    reset(); c = config(); c.max_slow_travel_um = 0.5;
    Scanner limited(c); p = parameters(); p.origin = O::Center;
    assert(limited.scan(p).status == Status::InvalidParameters);
    assert(events.empty()); // initial backwards move would exceed travel limit

    reset(); Scanner cancelled(config());
    loop_hook = [&] { if (pins[16]) { cancelled.cancel(); } };
    auto stopped = cancelled.scan(p);
    assert(stopped.status == Status::Cancelled && stopped.samples_acquired == 0);
    close(stopped.final_x_um, -0.3125);
    assert(std::isnan(stopped.z_um[0]) && !pins[16]);

    reset(); Scanner truncated(config()); p = parameters(); p.origin = O::Center;
    p.y_extent_um = 23; p.x_extent_um = 1.5;
    auto partial_grid = truncated.scan(p);
    assert(partial_grid.completed() && partial_grid.columns == 3 && partial_grid.rows == 3);
    // Anchor is the REQUESTED rectangle's center even if its end isn't sampled.
    uint16_t first;
    assert(truncated.fast_code(-11.5, first));
    close(partial_grid.y_um[0], truncated.fast_um(first));
    close(partial_grid.x_um[0], -0.625); // -0.75 rounded to nearest microstep
    close(partial_grid.x_um[2], 0.625); // +0.5 rounded to nearest microstep

    p.y_extent_um = 0; p.x_extent_um = 0;
    auto point = truncated.scan(p);
    assert(point.completed() && point.columns == 1 && point.rows == 1);
    close(point.x_um[0], 0);
}

static void return_to_origin() {
    using O = Scanner::Origin;
    for (O origin : {O::Center, O::BottomLeft, O::BottomRight, O::TopLeft, O::TopRight}) {
        for (int direction : {1, -1}) {
            reset(); Scanner scanner(config()); auto p = parameters();
            p.origin = origin; p.x_extent_um *= direction; p.return_to_origin = true;
            // Repeat on the same hardware state to detect center drift.
            for (int repeat = 0; repeat < 2; ++repeat) {
                events.clear(); adc_reads = 0;
                auto r = scanner.scan(p);
                assert(r.completed() && r.samples_acquired == 9 && physical_x_pulses == 0);
                close(r.final_x_um, 0);
                assert(!scanner.busy() && !pins[16]);
                unsigned samples = 0;
                bool saw_return_edge = false;
                uint64_t last_edge = 0;
                for (const auto& event : events) {
                    if (event.kind == 'A') {
                        close(event.x_pulses * 0.3125, r.x_um[samples / 3]);
                        close(r.z_um[samples], -100 + 0.5 * event.value);
                        ++samples;
                    } else if (samples == 9) {
                        assert(event.kind == 'S'); // no extra DAC/ADC commands on return
                        saw_return_edge = true; last_edge = event.time;
                    }
                }
                assert(samples == 9);
                if (r.x_um[2] != 0) {
                    assert(saw_return_edge && clock_us >= last_edge + 200);
                } else { assert(!saw_return_edge); }
            }
        }
    }
    reset(); Scanner scanner(config()); auto p = parameters();
    p.return_to_origin = true; p.origin = O::Center; p.x_extent_um = 1.5;
    auto rounded = scanner.scan(p);
    assert(rounded.completed() && physical_x_pulses == 0); // return from actual rounded endpoint
    p.x_extent_um = 0;
    events.clear(); auto stationary = scanner.scan(p);
    assert(stationary.completed());
    for (const auto& event : events) { assert(event.kind != 'S'); }
}

static void interrupted_return() {
    // Interrupt either immediately after the last ADC sample or after the first
    // return pulse. Preserve the full image and report the actual partial Y.
    for (bool diagnostic : {false, true}) {
        for (bool during_motion : {false, true}) {
            reset(); Scanner scanner(config()); auto p = parameters();
            p.return_to_origin = true; // BottomLeft: final acquisition position = 4 pulses
            if (during_motion) {
                loop_hook = [&] {
                    if (adc_reads == 9 && physical_x_pulses == 3) {
                        assert(scanner.busy());
                        assert(scanner.scan(p).status == Status::Busy);
                        if (diagnostic) { pins[19] = true; } else { scanner.cancel(); }
                    }
                };
            } else {
                adc_hook = [&] {
                    if (adc_reads == 9) {
                        if (diagnostic) { pins[19] = true; } else { scanner.cancel(); }
                    }
                };
            }
            auto r = scanner.scan(p);
            assert(r.status == (diagnostic ? Status::MotorDiagnostic : Status::Cancelled));
            assert(r.samples_acquired == 9 && !scanner.busy() && !pins[16]);
            assert(physical_x_pulses == (during_motion ? 3 : 4));
            close(r.final_x_um, physical_x_pulses * 0.3125);
            for (unsigned i = 0; i < 9; ++i) { assert(std::isfinite(r.z_um[i])); }
        }
    }
    reset(); Scanner scanner(config()); auto p = parameters(); p.return_to_origin = true;
    // A timing error during acquisition must not trigger the optional return.
    adc_hook = [&] { if (adc_reads == 4) { clock_us += 1000000; } };
    auto failed = scanner.scan(p);
    assert(failed.status == Status::TimingOverrun && physical_x_pulses == 2);
    close(failed.final_x_um, 0.625);
}

static void commands_and_manual_motion() {
    reset(); Scanner scanner(config());
    std::vector<std::string> replies;
    auto write = [](void* context, const char* line) {
        static_cast<std::vector<std::string>*>(context)->emplace_back(line);
    };
    io::Commands commands(scanner, write, &replies);
    auto send = [&](const std::string& command) { for (char c : command) { commands.feed(c); } };
    auto finish = [&] { commands.work(); commands.poll(); };
    send("PING\r\n"); assert(replies.back() == "PONG 1\n");
    send("X nan 100\n"); assert(replies.back() == "ERR SYNTAX\n");
    send("MOVE 1 2 3 100 extra\n"); assert(replies.back() == "ERR SYNTAX\n");
    send(std::string(256, ' ') + "X 100 100\n"); assert(replies.back() == "ERR LINE\n");
    assert(events.empty());
    send("X 10 100\n"); assert(replies.back() == "OK X\n");
    send("Z 10\n"); assert(replies.back() == "ERR BUSY\n");
    send("STOP\n"); finish(); assert(replies.back() == "DONE X 8 0\n");
    assert(physical_x_pulses == 0); // queued cancellation survives operation startup

    send("MOVE 10 -100 -200 100\n"); finish();
    assert(replies.back().find("DONE MOVE 0 10 ") == 0 && physical_x_pulses == 32);
    uint16_t y_code, z_code;
    assert(scanner.fast_code(-100, y_code) && scanner.conversions().dac_code(motion::Conversions::DacAxis::Z, -200, z_code));
    assert(dac_codes[0] == y_code && dac_codes[1] == z_code);
    const std::size_t before = events.size();
    send("MOVE 10 100 501 100\n"); finish();
    assert(replies.back().find("DONE MOVE 3 ") == 0 && events.size() == before);

    send("SCAN 1.25 0.625 20 10 5 100 CENTER 1\n");
    adc_hook = [&] {
        if (adc_reads == 1) { send("Y 100\n"); assert(replies.back() == "ERR BUSY\n"); }
    };
    finish(); adc_hook = {};
    assert(replies.back() == "DONE SCAN 0 3 3 9 0 0\n");
    assert(physical_x_pulses == 32); // return to pre-scan X=10, NOT power-on zero
    assert(dac_codes[1] == z_code);  // scanning never overwrites fine Z
    replies.clear(); send("FETCH\n");
    assert(replies.back() == "BEGIN 0 3 3 9 0 0\n");
    send("X 1 100\n"); assert(replies.back() == "ERR BUSY\n");
    for (unsigned i = 0; i < 16; ++i) { commands.poll(); }
    assert(replies.back() == "END\n");
    assert(replies[2].find("X 0 -0.625") == 0 && replies[5].find("Y 0 ") == 0);

    send("FETCH\n"); send("STOP\n");
    assert(replies[replies.size() - 2] == "ABORT FETCH\n");
    send("X -1.25 100\n"); finish();
    assert(replies.back() == "DONE X 0 -1.25\n" && physical_x_pulses == 28);
    send("Z -200\n"); finish();
    assert(replies.back().find("DONE Z 0 ") == 0);
    send("Y 50\n"); finish();
    assert(replies.back().find("DONE Y 0 ") == 0);
    send("ADC\n"); finish(); assert(replies.back().find("DONE ADC 0 ") == 0);

    send("X 20 100\n");
    loop_hook = [&] { if (pins[16]) { send("STOP\n"); } };
    finish(); loop_hook = {};
    assert(replies.back().find("DONE X 8 ") == 0 && physical_x_pulses == 29);
    send("X 20 100\n"); commands.disconnected(); finish();
    assert(replies.back() == "DONE X 8 0\n" && physical_x_pulses == 29);
}

// Fixed synthetic timings for deadline arithmetic and fault-injection tests.
// These are deliberately independent of the microscope's measured settings.
static Scanner::Config timing_config() {
    auto c = config();
    c.fast_settle_s = 0.0001;
    c.fine_settle_s = 0.0004;
    c.slow_settle_s = 0.0002;
    c.io_margin_s = 0.000010;
    return c;
}

static void separate_flyback_settling() {
    reset(); auto c = timing_config();
    c.fast_flyback_settle_s = 0.00500025; // rounded UP to 5001 us
    Scanner scanner(c); auto p = parameters();
    p.sweep_hz = 1000.0 / 3; p.slow_speed_um_s = 1000;
    p.samples_per_point = -1;
    auto r = scanner.scan(p);
    // The long flyback does not consume the 1000 us point dwell or reduce the
    // maximum count (878 us sampling window / 35 us per read = 25).
    assert(r.completed() && r.samples_acquired == 9 && adc_reads == 225);
    std::vector<uint64_t> writes, reads;
    for (const auto& e : events) {
        if (e.kind == 'D') { writes.push_back(e.time); }
        if (e.kind == 'A') { reads.push_back(e.time); }
    }
    assert(writes.size() == 9 && reads.size() == 225);
    for (unsigned row = 0; row < 3; ++row) {
        const auto first_delay = reads[row * 75] - writes[row * 3];
        assert(first_delay >= 2 + 5001); // includes actual DAC completion
        assert(first_delay < 5200); // X movement/settling overlaps, not added
        assert(writes[row * 3 + 2] - writes[row * 3 + 1] == 1000);
        for (unsigned col = 1; col < 3; ++col) {
            const auto delay = reads[(row * 3 + col) * 25] - writes[row * 3 + col];
            assert(delay >= 2 + 100 && delay < 200); // only small-step settling
        }
    }

    // MOVE may travel across all of Y, so it also uses full-span settling even
    // when the scan's small-step delay is unset. Y/Z and X waits overlap.
    reset(); c.fast_settle_s = 0;
    Scanner manual(c); double xyz[3]{};
    assert(manual.move_xyz(0, 500, -100, 100, xyz) == Status::Completed);
    const auto move_delay = clock_us - events.back().time;
    assert(move_delay >= 2 + 5001 && move_delay < 5100);

    // STOP and DIAG remain responsive during the second row's long flyback;
    // no sample from that row is acquired after the interruption.
    for (bool fault : {false, true}) {
        reset(); c = timing_config(); c.fast_flyback_settle_s = 0.005;
        Scanner interrupted(c);
        loop_hook = [&] {
            unsigned count = 0; uint64_t last_write = 0;
            for (const auto& e : events) {
                if (e.kind == 'D') { ++count; last_write = e.time; }
            }
            if (count == 4 && clock_us >= last_write + 1000) {
                if (fault) { pins[19] = true; } else { interrupted.cancel(); }
            }
        };
        auto partial = interrupted.scan(p);
        assert(partial.status == (fault ? Status::MotorDiagnostic : Status::Cancelled));
        assert(partial.samples_acquired == 3 && adc_reads == 75);
        assert(std::isnan(partial.z_um[3]));
    }

    for (double delay : {-1.0, std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(), UINT32_MAX / 1e6 + 1}) {
        reset(); c = config(); c.fast_flyback_settle_s = delay;
        Scanner invalid(c);
        assert(invalid.configuration_status() == Status::InvalidConfiguration);
        assert(initialized == 0 && events.empty());
    }
    reset(); c = config(); c.fast_flyback_settle_s = 0;
    Scanner unset(c);
    assert(unset.configuration_status() == Status::Completed);
    assert(unset.scan(p).status == Status::InvalidConfiguration);
    assert(unset.move_xyz(0, 0, 0, 100, xyz) == Status::InvalidConfiguration);
    assert(events.empty()); // refuse unconfigured moves before touching outputs
    double actual = 0;
    assert(unset.set_fast_y(0, actual) == Status::Completed); // calibration still possible
}

static void zigzag_scanning() {
    // Cover odd/even row counts, singleton grids, signed X and a Y extent not
    // divisible by spacing: reversal must start at the last SAMPLED coordinate.
    for (unsigned rows : {1u, 2u, 3u, 4u}) {
        for (double y_extent : {0.0, 25.0}) {
            for (int direction : {-1, 1}) {
                reset(); auto c = timing_config();
                c.sweep_pattern = Scanner::SweepPattern::Zigzag;
                c.fast_flyback_settle_s = 0.005;
                Scanner scanner(c); auto p = parameters();
                p.origin = Scanner::Origin::Center;
                p.x_extent_um = direction * static_cast<double>(rows - 1) * p.x_resolution_um;
                p.y_extent_um = y_extent; p.return_to_origin = true;
                p.slow_speed_um_s = 1000;
                const unsigned columns = y_extent == 0 ? 1 : 3;
                p.sweep_hz = 1000.0 / columns; p.samples_per_point = -1;
                auto r = scanner.scan(p);
                assert(r.completed() && r.rows == rows && r.columns == columns);
                assert(r.samples_acquired == rows * columns && adc_reads == rows * columns * 25);
                close(r.final_x_um, 0); assert(physical_x_pulses == 0);
                std::vector<Event> writes, reads;
                for (const auto& e : events) {
                    if (e.kind == 'D') { writes.push_back(e); }
                    if (e.kind == 'A') { reads.push_back(e); }
                }
                assert(writes.size() == 1 + rows * (columns - 1)); // no inter-row writes
                assert(reads[0].time >= writes[0].time + 2 + 5000);
                for (unsigned row = 0; row < rows; ++row) {
                    for (unsigned step = 0; step < columns; ++step) {
                        const unsigned col = row % 2 ? columns - 1 - step : step;
                        const auto& e = reads[(row * columns + step) * 25];
                        close(scanner.fast_um(e.value), r.y_um[col]);
                        close(scanner.slow_um(e.x_pulses), r.x_um[row]);
                        close(r.z_um[row * columns + col], scanner.z_um(e.value));
                        if (step > 0) {
                            assert(e.time - reads[(row * columns + step - 1) * 25].time == 1000);
                        } else if (row > 0) {
                            const auto& previous = reads[(row * columns - 1) * 25];
                            assert(e.value == previous.value); // shared endpoint, no jump
                            assert(e.time - previous.time < 3000); // no 5 ms flyback delay
                        }
                    }
                }
            }
        }
    }

    // Cancel or fault during averaging on a reverse row. Only the complete
    // high-Y cell is committed; unfinished lower-Y cells must remain NaN.
    for (bool fault : {false, true}) {
        reset(); auto c = timing_config(); c.sweep_pattern = Scanner::SweepPattern::Zigzag;
        Scanner scanner(c); auto p = parameters(); p.samples_per_point = 3;
        p.return_to_origin = true;
        adc_hook = [&] {
            if (adc_reads == 14) {
                if (fault) { pins[19] = true; } else { scanner.cancel(); }
            }
        };
        auto r = scanner.scan(p);
        assert(r.status == (fault ? Status::MotorDiagnostic : Status::Cancelled));
        assert(r.samples_acquired == 4 && adc_reads == 14);
        assert(std::isfinite(r.z_um[5]) && std::isnan(r.z_um[4]) && std::isnan(r.z_um[3]));
        close(r.z_um[5], r.z_um[2]);
        close(r.final_x_um, 0.625); // no automatic return after interruption
    }
    reset(); auto c = config(); c.sweep_pattern = static_cast<Scanner::SweepPattern>(99);
    Scanner invalid(c);
    assert(invalid.configuration_status() == Status::InvalidConfiguration);
    assert(initialized == 0 && events.empty());
}

static void averaged_sampling() {
    // 1000 us dwell, 100 us settling, 12 us DAC budget, 10 us tail:
    // 878 us settled window, 35 us/read => maximum 25 readings.
    for (int requested : {1, 2, 3, 25, -1}) {
        reset(); Scanner scanner(timing_config()); auto p = parameters();
        p.x_extent_um = 0; p.sweep_hz = 1000.0 / 3; p.samples_per_point = requested;
        const unsigned n = requested == -1 ? 25 : requested;
        // Vary raw readings within each pixel to verify fractional means, not
        // just repeatedly reading the same value. No extra image buffer exists.
        adc_value = [n] { return static_cast<uint16_t>((adc_reads - 1) % n); };
        auto r = scanner.scan(p);
        assert(r.completed() && r.samples_acquired == 3 && adc_reads == 3 * n);
        for (unsigned col = 0; col < 3; ++col) { close(r.z_um[col], -100 + (n - 1) * 0.25); }
        std::vector<uint64_t> writes, reads;
        for (const auto& e : events) {
            if (e.kind == 'D') { writes.push_back(e.time); }
            if (e.kind == 'A') { reads.push_back(e.time); }
        }
        assert(writes.size() == 3 && reads.size() == 3 * n);
        assert(writes[2] - writes[1] == 1000); // averaging does not slow row cadence
        for (unsigned col = 0; col < 3; ++col) {
            assert(reads[col * n] >= writes[col] + 2 + 100); // DAC transfer + settling
            if (col < 2) { assert(reads[(col + 1) * n - 1] + 25 <= writes[col + 1]); }
            for (unsigned j = 1; j < n; ++j) {
                const uint64_t spacing = reads[col * n + j] - reads[col * n + j - 1];
                const uint64_t nominal = 843 / (n - 1);
                assert(spacing == nominal || spacing == nominal + 1);
                assert(spacing >= 35);
            }
        }
        // The midpoint rule for a single read and endpoints for multiple reads.
        const uint64_t planned_offset = n == 1 ? 533u : 112u;
        assert(reads[n] - writes[1] >= planned_offset - 1 &&
               reads[n] - writes[1] <= planned_offset);
    }
    reset(); Scanner scanner(timing_config()); auto p = parameters();
    p.x_extent_um = p.y_extent_um = 0; p.sweep_hz = 1000; p.samples_per_point = 3;
    adc_value = [] { const uint16_t values[] = {0, 1, 4095}; return values[(adc_reads - 1) % 3]; };
    auto r = scanner.scan(p);
    assert(r.completed()); close(r.z_um[0], -100 + 0.5 * (4096.0 / 3));
    assert(std::isnan(scanner.conversions().adc_um(-0.1)));
    assert(std::isnan(scanner.conversions().adc_um(4095.1)));
    assert(std::isnan(scanner.conversions().adc_um(std::numeric_limits<double>::infinity())));
}

static void averaging_validation_and_deadlines() {
    for (int count : {0, -2, INT32_MIN, 26, INT32_MAX}) {
        reset(); Scanner scanner(timing_config()); auto p = parameters();
        p.sweep_hz = 1000.0 / 3; p.samples_per_point = count;
        assert(scanner.scan(p).status == Status::InvalidParameters && events.empty());
    }
    for (double margin : {0.0, -1.0, 5000.0, std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::infinity()}) {
        reset(); auto c = timing_config(); c.io_margin_s = margin; Scanner scanner(c);
        assert(scanner.configuration_status() == Status::InvalidConfiguration && initialized == 0);
    }
    // Actual SPI rate matters even if the requested rate was higher.
    reset(); Scanner slower(timing_config()); fake_spi[1].baud = 500000;
    auto p = parameters(); p.sweep_hz = 1000.0 / 3; p.samples_per_point = 25;
    assert(slower.scan(p).status == Status::InvalidParameters && events.empty());
    p.samples_per_point = -1;
    assert(slower.scan(p).completed() && adc_reads == 9 * (878 / 59));

    // Interrupt during the SECOND averaged pixel: preserve the first only.
    for (bool diagnostic : {false, true}) {
        reset(); Scanner scanner(timing_config()); p = parameters(); p.samples_per_point = 3;
        p.return_to_origin = true;
        adc_hook = [&] { if (adc_reads == 5) {
            if (diagnostic) { pins[19] = true; } else { scanner.cancel(); }
        } };
        auto result = scanner.scan(p);
        assert(result.status == (diagnostic ? Status::MotorDiagnostic : Status::Cancelled));
        assert(result.samples_acquired == 1 && adc_reads == 5);
        assert(std::isfinite(result.z_um[0]) && std::isnan(result.z_um[1]));
        assert(!scanner.busy() && physical_x_pulses == 0);
    }
    // Overlong read is discarded; no catch-up read/write or automatic return.
    reset(); Scanner late(timing_config()); p = parameters(); p.samples_per_point = 3;
    extra_adc_delay = 11;
    auto failed = late.scan(p);
    assert(failed.status == Status::TimingOverrun && failed.samples_acquired == 0);
    assert(failed.timing.stage == Scanner::TimingStage::AdcRead && failed.timing.budget_us == 35);
    assert(failed.timing.elapsed_us > failed.timing.budget_us);
    assert(failed.timing.readings_per_point == 3 && failed.timing.readings_completed == 1);
    assert(adc_reads == 1 && std::isnan(failed.z_um[0]) && events.size() == 2);

    // Late DAC update cannot be followed by sampling before it has settled.
    reset(); Scanner late_dac(timing_config());
    adc_hook = [&] { if (adc_reads == 3) { extra_dac_delay = 20; } };
    auto dac_failed = late_dac.scan(p);
    assert(dac_failed.status == Status::TimingOverrun && dac_failed.samples_acquired == 1);
    assert(dac_failed.timing.stage == Scanner::TimingStage::DacUpdate);
    assert(adc_reads == 3 && std::isnan(dac_failed.z_um[1]));

    // Scheduling stall before a read: abort instead of squeezing the samples.
    reset(); Scanner stalled(timing_config());
    loop_hook = [&] { if (clock_us == 1000) { clock_us += 100000; } };
    auto scheduling_failed = stalled.scan(p);
    assert(scheduling_failed.status == Status::TimingOverrun && adc_reads == 1 &&
           scheduling_failed.samples_acquired == 0);
    assert(scheduling_failed.timing.stage == Scanner::TimingStage::AdcStart);

    // Large legal time/count products exercise 64-bit deadline interpolation
    // without simulating hours of acquisition: cancel on the second read.
    reset(); Scanner wide(timing_config()); p = parameters();
    p.x_extent_um = p.y_extent_um = 0; p.sweep_hz = 1e6 / UINT32_MAX; p.samples_per_point = -1;
    adc_hook = [&] { if (adc_reads == 2) { wide.cancel(); } };
    auto long_scan = wide.scan(p);
    assert(long_scan.status == Status::Cancelled && adc_reads == 2 && long_scan.samples_acquired == 0);
}

static void measured_adc_overhead_budget() {
    reset(); auto c = timing_config(); c.fast_settle_s = 0.005;
    c.io_margin_s = 0.000050; // reproduce the budget chosen for the 46 us observation
    Scanner scanner(c); auto p = parameters();
    p.x_extent_um = 0; p.y_extent_um = 500; p.origin = Scanner::Origin::Center;
    p.sweep_hz = 3; p.samples_per_point = -1;
    // Model the reported 46 us end-to-end read: 25 us wire/CS + 21 us overhead.
    extra_adc_delay = 21;
    auto r = scanner.scan(p);
    assert(r.completed() && r.columns == 51 && r.samples_acquired == 51);
    assert(r.timing.readings_per_point == 19 && adc_reads == 51 * 19);
    // More headroom is still a budget, not permission to ignore timing faults.
    extra_adc_delay = 51;
    r = scanner.scan(p);
    assert(r.status == Status::TimingOverrun && r.samples_acquired == 0);
    assert(r.timing.stage == Scanner::TimingStage::AdcRead && r.timing.budget_us == 75);
    assert(r.timing.elapsed_us > r.timing.budget_us);
}

static void point_setup_before_deadline() {
    for (bool single : {true, false}) {
        reset(); Scanner scanner(timing_config()); auto p = parameters();
        p.x_extent_um = 0; p.y_extent_um = single ? 0 : 20;
        p.sweep_hz = single ? 1000 : 1000.0 / 3;
        // Reproduce 13 us of schedule setup with a 10 us lateness allowance.
        // It belongs before the point deadline, not after it. No allowances
        // are relaxed, and subsequent DAC transitions remain 1000 us apart.
        deadline_hook = [](uint64_t us) { if (us == 1000) { clock_us += 13; } };
        auto r = scanner.scan(p);
        assert(r.completed() && r.samples_acquired == (single ? 1u : 3u));
        std::vector<uint64_t> writes;
        for (const auto& e : events) { if (e.kind == 'D') { writes.push_back(e.time); } }
        if (!single) { assert(writes[2] - writes[1] == 1000); }
    }
    // A real missed transition must still fail before issuing the next DAC code.
    reset(); Scanner scanner(timing_config()); auto p = parameters(); p.x_extent_um = 0;
    p.sweep_hz = 1000.0 / 3;
    bool injected = false;
    loop_hook = [&] { if (adc_reads == 1 && !injected) { injected = true; clock_us += 2000; } };
    auto late = scanner.scan(p);
    assert(late.status == Status::TimingOverrun && late.timing.stage == Scanner::TimingStage::PointStart);
    assert(late.samples_acquired == 1 && adc_reads == 1 && events.size() == 2);
}

static void averaging_commands() {
    reset(); Scanner scanner(timing_config()); std::vector<std::string> replies;
    io::Commands commands(scanner, [](void* context, const char* line) {
        static_cast<std::vector<std::string>*>(context)->emplace_back(line);
    }, &replies);
    auto send = [&](const std::string& line) { for (char c : line) { commands.feed(c); } };
    send("TIMING\n"); assert(replies.back() == "TIMING none 0 0 0 0\n");
    for (const std::string count : {"0", "-2", "1.5", "nan", "2147483648", "-2147483649", "999999999999999999999"}) {
        send("SCAN 0 1 0 1 1000 100 CENTER 1 " + count + "\n");
        assert(replies.back() == "ERR SYNTAX\n" && events.empty());
    }
    for (const std::string count : {"1", "2", "3", "-1"}) {
        adc_reads = 0;
        send("SCAN 0 1 0 1 1000 100 CENTER 1 " + count + "\n");
        assert(replies.back() == "OK SCAN\n"); commands.work(); commands.poll();
        assert(replies.back() == "DONE SCAN 0 1 1 1 0 0\n");
        assert(adc_reads == (count == "-1" ? 25u : static_cast<unsigned>(std::stoi(count))));
    }
    events.clear(); send("SCAN 0 1 0 1 1000 100 CENTER 1 26\n");
    commands.work(); commands.poll();
    assert(replies.back() == "DONE SCAN 3 1 1 0 0 0\n" && events.empty());
    // STOP during an average preserves only full pixels in the FETCH stream.
    adc_reads = 0;
    send("SCAN 0 1 10 10 5 100 CENTER 1 3\n");
    adc_hook = [&] { if (adc_reads == 5) { send("STOP\n"); } };
    commands.work(); commands.poll();
    assert(replies.back() == "DONE SCAN 8 1 2 1 0 0\n");
    send("FETCH\n");
    for (unsigned i = 0; i < 6; ++i) { commands.poll(); }
    assert(replies[replies.size() - 2] == "Z 1 nan\n" && replies.back() == "END\n");
    adc_hook = {}; extra_adc_delay = 11;
    send("SCAN 0 1 0 1 1000 100 CENTER 1 3\n");
    send("TIMING\n"); assert(replies.back() == "ERR BUSY\n");
    commands.work(); commands.poll();
    send("TIMING\n"); assert(replies.back() == "TIMING adc_read 35 36 3 1\n");
}

static void calibration_before_scan() {
    reset(); auto c = config(); c.calibration.z_um_per_count = 0;
    c.fast_settle_s = c.slow_settle_s = c.max_slow_travel_um = 0;
    Scanner scanner(c);
    assert(scanner.configuration_status() == Status::Completed);
    double actual = 0;
    assert(scanner.set_fine_z(-100, actual) == Status::Completed);
    uint16_t raw = 0;
    assert(scanner.read_adc(raw) == Status::Completed && std::isnan(scanner.z_um(raw)));
    assert(scanner.move_slow(1, 100, actual) == Status::InvalidConfiguration);
    assert(scanner.scan(parameters()).status == Status::InvalidConfiguration);
}

static void independent_dac_calibrations() {
    using Axis = motion::Conversions::DacAxis;
    reset(); Scanner scanner(config());
    const auto& units = scanner.conversions();
    uint16_t y_code, z_code;
    assert(units.dac_code(Axis::Y, 0, y_code) && y_code == 2048);
    assert(units.dac_code(Axis::Z, 0, z_code) && z_code == 0);
    assert(units.dac_code(Axis::Z, -1000, z_code) && z_code == 4095);
    assert(units.dac_code(Axis::Z, -500, z_code) && z_code == 2048);
    assert(!units.dac_code(Axis::Z, 0.1, z_code));
    assert(!units.dac_code(Axis::Z, -1000.1, z_code));
    assert(!units.dac_code(Axis::Y, -1000, y_code));
    close(units.dac_um(Axis::Z, 4095), -1000);
    close(units.dac_um(Axis::Y, 4095), 500);
    // Changing focus offset/span must not change tracking or ADC conversion.
    auto c = config(); c.calibration.dac_z.zero_scale_um = 50;
    c.calibration.dac_z.full_scale_um = -350;
    motion::Conversions altered(c.calibration, c.motor.microsteps);
    assert(altered.dac_code(Axis::Z, -150, z_code) && z_code == 2048);
    assert(altered.dac_code(Axis::Y, 0, y_code) && y_code == 2048);
    close(altered.adc_um(200), units.adc_um(200));

    double actual;
    assert(scanner.set_fine_z(-1000, actual) == Status::Completed);
    assert(dac_codes[1] == 4095); close(actual, -1000);
    const auto before = events.size();
    double xyz[3]{};
    assert(scanner.move_xyz(1, 0, 1, 100, xyz) == Status::InvalidParameters);
    assert(events.size() == before); // invalid Z must not change X or Y
    assert(scanner.move_xyz(0, 0, -1000, 100, xyz) == Status::Completed);
    close(xyz[2], -1000); assert(dac_codes[0] == 2048 && dac_codes[1] == 4095);
    assert(clock_us >= events.back().time + 400); // independent, longer focus settling

    // Unset/bad focus ranges reject Z/MOVE without disabling Y, ADC, or scans.
    for (double endpoint : {0.0, std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity()}) {
        reset(); c = config(); c.calibration.dac_z.full_scale_um = endpoint;
        Scanner uncalibrated(c);
        assert(uncalibrated.configuration_status() == Status::Completed);
        assert(uncalibrated.set_fine_z(0, actual) == Status::InvalidConfiguration);
        assert(uncalibrated.move_xyz(1, 0, 0, 100, xyz) == Status::InvalidConfiguration);
        assert(events.empty());
        assert(uncalibrated.set_fast_y(100, actual) == Status::Completed);
        assert(uncalibrated.scan(parameters()).completed());
    }
    reset(); c = config(); c.fine_settle_s = 0;
    Scanner unsettled(c);
    assert(unsettled.set_fine_z(-10, actual) == Status::Completed);
    const auto writes = events.size();
    assert(unsettled.move_xyz(1, 0, -10, 100, xyz) == Status::InvalidConfiguration);
    assert(events.size() == writes);
    assert(unsettled.scan(parameters()).completed());
}

static void inverted_x_axis() {
    using O = Scanner::Origin;
    for (bool forward : {true, false}) {
        reset(); auto c = config(); c.calibration.slow_dir = forward;
        c.max_slow_travel_um = 1000;
        Scanner scanner(c);
        assert(scanner.configuration_status() == Status::Completed);
        const int sign = forward ? 1 : -1;
        int32_t pulses = 0; uint32_t rate = 0;
        assert(scanner.slow_pulses(500, pulses) && pulses == sign * 1600);
        close(scanner.slow_um(pulses), 500);
        assert(scanner.conversions().slow_rate(100, rate) && rate == 320);
        close(scanner.conversions().um_per_pulse(), sign * 0.3125);

        // Reproduce MOVE 500 0 0 100. Coordinates remain in requested X units
        // while the physical motor pulses reverse for the inverted mounting.
        double actual[3]{};
        assert(scanner.move_xyz(500, 0, 0, 100, actual) == Status::Completed);
        assert(physical_x_pulses == sign * 1600); close(actual[0], 500);
        double moved = 0;
        assert(scanner.move_slow(-499.375, 100, moved) == Status::Completed);
        close(moved, -499.375); assert(physical_x_pulses == sign * 2);
        const int32_t origin_pulses = physical_x_pulses;
        for (O origin : {O::Center, O::BottomLeft, O::BottomRight, O::TopLeft, O::TopRight}) {
            for (int scan_direction : {1, -1}) {
                events.clear(); auto p = parameters(); p.origin = origin;
                p.x_extent_um *= scan_direction; p.return_to_origin = true;
                auto r = scanner.scan(p);
                assert(r.completed() && physical_x_pulses == origin_pulses);
                close(r.final_x_um, 0);
                unsigned sample = 0;
                for (const auto& e : events) {
                    if (e.kind == 'A') {
                        close((e.x_pulses - origin_pulses) * sign * 0.3125, r.x_um[sample / 3]);
                        ++sample;
                    }
                }
                assert(sample == 9);
                assert((r.x_um[2] - r.x_um[0]) * scan_direction > 0);
            }
        }
        events.clear(); auto p = parameters(); p.x_resolution_um = 0.1;
        assert(scanner.scan(p).status == Status::ResolutionTooFine && events.empty());
        assert(scanner.move_xyz(1001, 100, -100, 100, actual) == Status::InvalidParameters);
        assert(events.empty()); // inverted travel limit still validates BEFORE DAC changes
        // Interrupted inverse motion reports displacement in X, not motor sign.
        loop_hook = [&] { if (pins[16]) { scanner.cancel(); } };
        assert(scanner.move_slow(1, 100, moved) == Status::Cancelled);
        close(moved, 0.3125);
        assert(physical_x_pulses == origin_pulses + sign);
    }
    for (double travel : {-500.0, 0.0, std::numeric_limits<double>::infinity()}) {
        reset(); auto c = config(); c.calibration.slow_um_per_revolution = travel;
        Scanner scanner(c);
        assert(scanner.configuration_status() == Status::InvalidConfiguration && initialized == 0);
    }
}

static void motor_timing() {
    reset(); drivers::TMC2209 motor(config().motor);
    assert(!motor.start_move(1, 1000)); // disabled
    motor.enable(true);
    assert(motor.start_move(2, 30000));
    for (int i = 0; i < 4; ++i) {
        clock_us += 1000; motor.poll(); // consistently much slower than requested
    }
    assert(!motor.busy() && motor.completed_steps() == 2 && motor.late());
    assert(events.size() == 4); // no compressed bursts and no starvation
    assert(motor.start_move(-1, 1000)); clock_us += 500; motor.poll();
    assert(motor.abort() == -1 && motor.completed_steps() == -1 && !pins[16]);
    motor.enable(false); assert(!motor.start_move(1, 1000));
}

int main() {
    configuration_entry_point();
    separate_flyback_settling();
    zigzag_scanning();
    inverted_x_axis();
    measured_adc_overhead_budget();
    averaged_sampling(); averaging_validation_and_deadlines(); point_setup_before_deadline(); averaging_commands();
    raster_and_conversions(); invalid_inputs_have_no_motion(); negative_y_and_endpoints();
    cancellation_busy_and_faults(); physical_origins(); return_to_origin();
    interrupted_return(); commands_and_manual_motion(); calibration_before_scan(); independent_dac_calibrations(); motor_timing();
    puts("scan and stepper tests passed");
}
