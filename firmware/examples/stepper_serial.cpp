/*
 * TMC2209 step/dir controller over USB CDC.
 *
 * Protocol (ASCII, newline-terminated):
 *   PING                    -> PONG
 *   GO REL <steps> <pps>    -> OK, then DONE <steps> when the move finishes
 *   STOP                    -> STOPPED <steps_completed>
 *   EN <0|1>                -> OK              (1 = driver enabled;
 *                                              EN 0 also cancels a move)
 *   MS <8|16|32|64>         -> OK              (microstep setting)
 *   STATUS                  -> STATUS <busy> <remaining> <pps>
 *
 * <steps> is SIGNED: positive = CCW, negative = CW.  Replies report signed
 * values too, so DONE echoes what you commanded.
 *
 * This file is the command layer only; pin handling and pulse generation
 * live in drivers/TMC2209, and the wiring comes from microscope_config.h.
 * Step counts here are raw driver pulses, not microns.
 */

#include <errno.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"

#include "drivers/TMC2209.h"
#include "microscope_config.h"

#define LINE_MAX   64

using drivers::TMC2209;

/* ------------------------------------------------------------------ */
/* Parsing helpers                                                    */
/* ------------------------------------------------------------------ */

static const char *skip_ws(const char *p)
{
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    return p;
}

/*
 * Parse one base-10 integer and range-check it.  Using strtol (not "%u")
 * means a leading '-' produces a negative value that fails the bounds test
 * instead of silently wrapping to a huge unsigned number.
 */
static bool parse_int(const char **p, long min, long max, long *out)
{
    char *end;
    errno = 0;
    long v = strtol(*p, &end, 10);
    if (end == *p || errno == ERANGE || v < min || v > max) {
        return false;
    }
    *p  = end;
    *out = v;
    return true;
}

/* ------------------------------------------------------------------ */
/* Command handling                                                   */
/* ------------------------------------------------------------------ */

static void go_relative(TMC2209 &motor, const char *args)
{
    const char *p = args;
    long steps, pps;

    /* The bound here is the representable range, not a policy limit:
     * the driver stores |steps| * 2 in a uint32_t. */
    if (!parse_int(&p, -(long)TMC2209::kMaxSteps, (long)TMC2209::kMaxSteps,
                   &steps)
        || steps == 0) {
        printf("ERR steps must be a nonzero integer (+ = CCW, - = CW)\n");
        return;
    }
    if (!parse_int(&p, 1, (long)TMC2209::kMaxPps, &pps)) {
        printf("ERR pps must be 1..%ld\n", (long)TMC2209::kMaxPps);
        return;
    }
    if (*skip_ws(p) != '\0') {
        printf("ERR trailing junk after arguments\n");
        return;
    }
    if (!motor.start_move((int32_t)steps, (uint32_t)pps)) {
        printf("ERR busy\n");
        return;
    }

    printf("OK\n");
}

static void handle_go(TMC2209 &motor, const char *args)
{
    const char *p = skip_ws(args);

    if (strncmp(p, "REL", 3) == 0 && (p[3] == ' ' || p[3] == '\t')) {
        go_relative(motor, p + 3);
    } else {
        printf("ERR usage: GO REL <steps> <pps>\n");
    }
}

static void handle_command(TMC2209 &motor, char *line)
{
    if (strcmp(line, "PING") == 0) {
        printf("PONG\n");

    } else if (strncmp(line, "GO ", 3) == 0) {
        handle_go(motor, line + 3);

    } else if (strcmp(line, "STOP") == 0) {
        printf("STOPPED %ld\n", (long)motor.abort());

    } else if (strncmp(line, "EN ", 3) == 0) {
        const char *p = line + 3;
        long v;
        if (!parse_int(&p, 0, 1, &v) || *skip_ws(p) != '\0') {
            printf("ERR usage: EN <0|1>\n");
        } else {
            motor.enable(v != 0);
            printf("OK\n");
        }

    } else if (strncmp(line, "MS ", 3) == 0) {
        const char *p = line + 3;
        long v;
        TMC2209::Microsteps ms;
        if (motor.busy()) {
            printf("ERR busy\n");
        } else if (!parse_int(&p, 1, 64, &v) || *skip_ws(p) != '\0'
                   || !TMC2209::microsteps_from_count(v, &ms)) {
            printf("ERR usage: MS <8|16|32|64>\n");
        } else {
            motor.set_microsteps(ms);
            printf("OK\n");
        }

    } else if (strcmp(line, "STATUS") == 0) {
        printf("STATUS %d %ld %u\n",
               motor.busy() ? 1 : 0,
               (long)motor.remaining_steps(),
               (unsigned)motor.pps());

    } else {
        printf("ERR unknown\n");
    }
}

/* Drive the pulse generator and report a move that just finished. */
static void motor_poll(TMC2209 &motor)
{
    if (motor.poll()) {
        printf("DONE %ld\n", (long)motor.commanded_steps());
    }
}

/* ------------------------------------------------------------------ */

int main(void)
{
    stdio_init_all();

    TMC2209 motor(microscope::scanner_config().stage_x_motor);
    motor.enable(true);         /* the driver constructs de-energized */

    while (!stdio_usb_connected()) {
        sleep_ms(100);
    }
    printf("READY\n");

    char line[LINE_MAX];
    int  len = 0;
    bool discard = false;   /* rest of an overlong line is being dropped */

    while (true) {
        /* Drain buffered input and assemble whole lines.  getchar_timeout_us(0)
         * returns PICO_ERROR_TIMEOUT immediately when nothing is waiting, so
         * this never stalls the pulse generator. */
        int c;
        while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (c == '\n' || c == '\r') {
                if (discard) {
                    printf("ERR line too long\n");
                } else if (len > 0) {
                    line[len] = '\0';
                    handle_command(motor, line);
                }
                len = 0;
                discard = false;
            } else if (discard) {
                /* drop the tail so it cannot run as a command of its own */
            } else if (len < LINE_MAX - 1) {
                line[len++] = (char)c;
            } else {
                discard = true;
            }
            motor_poll(motor);  /* keep pulses on schedule during input bursts */
        }

        motor_poll(motor);
        tight_loop_contents();
    }
}
