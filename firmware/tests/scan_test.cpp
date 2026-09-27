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
std::function<void()> adc_hook;
std::function<void()> loop_hook;
struct Event { char kind; uint16_t value; uint64_t time; int32_t x_pulses = 0; uint8_t channel = 0; };
std::vector<Event> events;
void reset() {
    clock_us = 0; initialized = 0; adc_reads = 0; extra_adc_delay = 0;
    physical_x_pulses = 0; dac_code = 0; dac_codes[0] = dac_codes[1] = 0;
    adc_hook = {}; loop_hook = {}; events.clear();
    for (bool& pin : pins) { pin = false; }
}
Scanner::Config config() {
    Scanner::Config c;
    c.dac = {spi0, 2, 3, 5, 6, 20000000,
        drivers::MCP4922::Gain::x1, drivers::MCP4922::Buffering::Buffered};
    c.adc = {spi1, 10, 11, 12, 13, 1000000};
    c.motor = {16, 17, 18, 20, 21, 19, false, drivers::TMC2209::Microsteps::x8};
    c.calibration.z_um_per_count = 0.5;
    c.calibration.z_offset_um = -100.0;
    c.fast_settle_s = 0.0001;
    c.slow_settle_s = 0.0002;
    c.max_slow_travel_um = 100.0;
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
absolute_time_t delayed_by_us(absolute_time_t t, uint64_t us) { return t + us; }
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
void spi_set_format(spi_inst_t* spi, unsigned bits, int, int, int) { spi->bits = bits; }
int spi_write16_blocking(spi_inst_t* spi, const uint16_t* data, std::size_t count) {
    assert(spi->bits == 16 && count == 1);
    const uint8_t channel = (*data >> 15) & 1;
    dac_codes[channel] = *data & 4095;
    if (channel == 0) { dac_code = dac_codes[0]; }
    events.push_back({'D', dac_codes[channel], clock_us, physical_x_pulses, channel});
    clock_us += (16000000u + spi->baud - 1) / spi->baud;
    return 1;
}
int spi_write_read_blocking(spi_inst_t* spi, const uint8_t*, uint8_t* rx, std::size_t count) {
    assert(spi->bits == 8 && count == 3);
    events.push_back({'A', dac_code, clock_us, physical_x_pulses});
    ++adc_reads;
    rx[0] = 0; rx[1] = dac_code >> 8; rx[2] = dac_code & 255;
    clock_us += (24000000u + spi->baud - 1) / spi->baud + extra_adc_delay;
    if (adc_hook) { adc_hook(); }
    return 3;
}
bool spi_is_busy(spi_inst_t*) { return false; }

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

    send("MOVE 10 -100 200 100\n"); finish();
    assert(replies.back().find("DONE MOVE 0 10 ") == 0 && physical_x_pulses == 32);
    uint16_t y_code, z_code;
    assert(scanner.fast_code(-100, y_code) && scanner.fast_code(200, z_code));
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

static void calibration_before_scan() {
    reset(); auto c = config(); c.calibration.z_um_per_count = 0;
    c.fast_settle_s = c.slow_settle_s = c.max_slow_travel_um = 0;
    Scanner scanner(c);
    assert(scanner.configuration_status() == Status::Completed);
    double actual = 0;
    assert(scanner.set_fine_z(100, actual) == Status::Completed);
    uint16_t raw = 0;
    assert(scanner.read_adc(raw) == Status::Completed && std::isnan(scanner.z_um(raw)));
    assert(scanner.move_slow(1, 100, actual) == Status::InvalidConfiguration);
    assert(scanner.scan(parameters()).status == Status::InvalidConfiguration);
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
    raster_and_conversions(); invalid_inputs_have_no_motion(); negative_y_and_endpoints();
    cancellation_busy_and_faults(); physical_origins(); return_to_origin();
    interrupted_return(); commands_and_manual_motion(); calibration_before_scan(); motor_timing();
    puts("scan and stepper tests passed");
}
