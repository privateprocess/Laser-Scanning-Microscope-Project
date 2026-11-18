// Laser scanning microscope firmware: USB CDC command server.
//
// Core 0 handles USB input/output (io::Commands::feed/poll); core 1 runs the
// blocking hardware jobs (io::Commands::work). Nothing moves at startup.
// Protocol: io/README.md. Settings: microscope_config.h.
#include <cstdio>
#include "pico/multicore.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "io/commands.h"
#include "microscope_config.h"

namespace {

io::Commands* g_commands = nullptr;

void worker_core() {
    while (true) {
        g_commands->work();
        tight_loop_contents();
    }
}

void serial_write(void*, const char* line) {
    if (stdio_usb_connected()) {
        printf("%s", line);
    }
}

}  // namespace

int main() {
    stdio_init_all();

    // Static: core 1 and the job's stop flag outlive every call.
    static scan::Scanner scanner(microscope::scanner_config());
    static io::Commands commands(scanner, serial_write, nullptr);
    g_commands = &commands;
    multicore_launch_core1(worker_core);

    bool connected = false;
    while (true) {
        const bool now_connected = stdio_usb_connected();
        if (connected && !now_connected) {
            commands.disconnected();
        }
        if (!connected && now_connected) {
            printf("READY %d\n", io::kProtocolVersion);
        }
        connected = now_connected;

        // Bound the input work per pass so job completions and FETCH records
        // keep flowing during a burst of input.
        for (unsigned i = 0; connected && i < 64; ++i) {
            const int c = getchar_timeout_us(0);
            if (c == PICO_ERROR_TIMEOUT) {
                break;
            }
            commands.feed(static_cast<char>(c));
        }
        commands.poll();
        tight_loop_contents();
    }
}
