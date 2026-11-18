/* USB CDC command application. See io/README.md for the protocol.
 * Hardware and calibration settings: microscope_config.h.
 * No motion runs at startup. Raw ADC and fine-Z commands allow calibration
 * before a measured ADC distance scale is available.
 */
#include <cstdio>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "microscope_config.h"
#include "io/commands.h"
#include "pico/multicore.h"

using scan::Scanner;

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
    static Scanner scanner(microscope::scanner_config());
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
