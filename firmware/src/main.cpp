// Laser scanning microscope firmware: USB CDC command server.
//
// Core 0 handles USB input/output (io::Commands::feed/poll); core 1 runs the
// blocking hardware jobs (io::Commands::work). At startup the stage stays put,
// both coils go to zero current, and the on-board LED blinks twice. Core 1
// also runs the FES sampler / focus servo from a timer interrupt. Between
// jobs, core 1 re-sends the coil currents every 100 ms, so the driver board
// can be switched on after the Pico (e.g. with USB left plugged in).
// Protocol: io/README.md. Settings: microscope_config.h.
#include <cstdio>
#include "pico/multicore.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "io/commands.h"
#include "microscope_config.h"

namespace {

constexpr uint32_t kCoilRefreshMs = 100;

io::Commands* g_commands = nullptr;
scan::Scanner* g_scanner = nullptr;

void worker_core() {
    g_scanner->start_sampler();  // its timer interrupt runs on this core
    absolute_time_t next_refresh = get_absolute_time();
    while (true) {
        g_commands->work();
        if (time_reached(next_refresh)) {
            g_scanner->refresh_coils();  // safe here: no job is running
            next_refresh = make_timeout_time_ms(kCoilRefreshMs);
        }
        tight_loop_contents();
    }
}

// Two short blinks: the firmware is running and the hardware is set up.
void blink_started() {
#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    for (int i = 0; i < 2; ++i) {
        gpio_put(PICO_DEFAULT_LED_PIN, 1);
        sleep_ms(150);
        gpio_put(PICO_DEFAULT_LED_PIN, 0);
        sleep_ms(150);
    }
#endif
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
    g_scanner = &scanner;
    multicore_launch_core1(worker_core);
    blink_started();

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
