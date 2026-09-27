/* USB CDC command application. See io/README.md for the protocol.
 * Verify wiring and enter measured calibration/settling/travel values below.
 * No motion runs at startup. Raw ADC and fine-Z commands allow calibration
 * before a measured ADC distance scale is available.
 */
#include <cstdio>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "scan/scan.h"
#include "io/commands.h"
#include "pico/multicore.h"

using scan::Scanner;

static Scanner::Config scan_config() {
    Scanner::Config config;
    // Keep the DAC demo wiring. ADC uses SPI1 because its frame format differs.
    config.dac = {
        .spi = spi0, .pin_sck = 2, .pin_mosi = 3, .pin_cs = 5, .pin_ldac = 6,
        .baudrate = 20000000,
        .gain = drivers::MCP4922::Gain::x1,
        .buffering = drivers::MCP4922::Buffering::Buffered,
    };
    // Proposed ADC and motor wiring: verify against the assembled microscope.
    // The old serial motor demo's GPIO 2..7 conflicts with the DAC above.
    config.adc = {
        .spi = spi1, .pin_sck = 10, .pin_mosi = 11, .pin_miso = 12, .pin_cs = 13,
        .baudrate = 1000000,
    };
    config.motor = {
        .pin_step = 16, .pin_dir = 17, .pin_en = 18,
        .pin_ms1 = 20, .pin_ms2 = 21, .pin_diag = 19,
        .dir_level_positive = false,
        .microsteps = drivers::TMC2209::Microsteps::x8,
    };
    config.calibration.motor_full_steps_per_revolution = 200;
    config.calibration.z_um_per_count = 1.0; // TODO: measured ADC-to-Z slope
    config.calibration.z_offset_um = 0.0;   // TODO: measured Z offset
    config.fast_settle_s = 0.0;             // TODO: include full-span flyback
    config.slow_settle_s = 0.0;             // TODO: motor/stage settling
    config.max_slow_travel_um = 0.0;        // TODO: allowed travel from test start
    return config;
}

namespace {
io::Commands* commands = nullptr;
void worker() {
    while (true) { commands->work(); tight_loop_contents(); }
}
void serial_write(void*, const char* line) {
    if (stdio_usb_connected()) { printf("%s", line); }
}
}

int main() {
    stdio_init_all();
    // Static lifetime: the worker and its cancellation flag outlive every job.
    static Scanner scanner(scan_config());
    static io::Commands server(scanner, serial_write, nullptr);
    commands = &server;
    multicore_launch_core1(worker);
    bool connected = false;
    while (true) {
        const bool now_connected = stdio_usb_connected();
        if (connected && !now_connected) { server.disconnected(); }
        if (!connected && now_connected) { printf("READY 1\n"); }
        connected = now_connected;
        // Bound input work so completion notifications and FETCH also progress.
        for (unsigned i = 0; connected && i < 64; ++i) {
            const int c = getchar_timeout_us(0);
            if (c == PICO_ERROR_TIMEOUT) { break; }
            server.feed(static_cast<char>(c));
        }
        server.poll();
        tight_loop_contents();
    }
}
