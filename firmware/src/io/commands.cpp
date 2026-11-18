#include "commands.h"

#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "motion/conversions.h"

namespace io {

namespace {

constexpr unsigned kMaxTokens = 12;

bool parse_number(const char* text, double& value) {
    errno = 0;
    char* end;
    value = std::strtod(text, &end);
    return end != text && *end == '\0' && errno != ERANGE && std::isfinite(value);
}

// Samples per point: a positive integer, or -1 for "as many as fit".
bool parse_sample_count(const char* text, int32_t& value) {
    errno = 0;
    char* end;
    const long count = std::strtol(text, &end, 10);
    if (end == text || *end != '\0' || errno == ERANGE || count > INT32_MAX ||
        (count != -1 && count < 1)) {
        return false;
    }
    value = static_cast<int32_t>(count);
    return true;
}

bool parse_origin(const char* text, scan::Scanner::Origin& value) {
    using O = scan::Scanner::Origin;
    struct Entry {
        const char* name;
        O value;
    };
    static constexpr Entry kEntries[] = {
        {"CENTER", O::Center},       {"BOTTOM_LEFT", O::BottomLeft},
        {"BOTTOM_RIGHT", O::BottomRight}, {"TOP_LEFT", O::TopLeft},
        {"TOP_RIGHT", O::TopRight},
    };
    for (const auto& entry : kEntries) {
        if (std::strcmp(text, entry.name) == 0) {
            value = entry.value;
            return true;
        }
    }
    return false;
}

bool parse_flag(const char* text, bool& value) {
    if (std::strcmp(text, "0") != 0 && std::strcmp(text, "1") != 0) {
        return false;
    }
    value = text[0] == '1';
    return true;
}

}  // namespace

Commands::Commands(scan::Scanner& scanner, Write write, void* context)
    : m_scanner(scanner), m_write(write), m_context(context) {
    mutex_init(&m_mutex);
}

void Commands::emit(const char* format, ...) {
    char text[192];
    va_list args;
    va_start(args, format);
    std::vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    m_write(m_context, text);
}

const char* Commands::name(Kind kind) {
    switch (kind) {
        case Kind::X: return "X";
        case Kind::Y: return "Y";
        case Kind::Z: return "Z";
        case Kind::Move: return "MOVE";
        case Kind::Adc: return "ADC";
        case Kind::Scan: return "SCAN";
    }
    return "UNKNOWN";
}

bool Commands::job_pending() {
    mutex_enter_blocking(&m_mutex);
    const bool pending = m_state != State::Idle;
    mutex_exit(&m_mutex);
    return pending;
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

void Commands::feed(char byte) {
    if (byte == '\n' || byte == '\r') {
        if (m_discard) {
            emit("ERR LINE\n");
        } else if (m_length) {
            m_line[m_length] = '\0';
            command(m_line);
        }
        m_length = 0;
        m_discard = false;
        return;
    }
    if (m_discard) {
        return;
    }
    // A bad or overlong line is discarded through its terminator, so that its
    // tail (e.g. "X 100 10") can never run as a command of its own.
    const auto c = static_cast<unsigned char>(byte);
    const bool printable = byte == '\t' || (c >= 32 && c <= 126);
    if (!printable || m_length == sizeof(m_line) - 1) {
        m_discard = true;
    } else {
        m_line[m_length++] = byte;
    }
}

void Commands::command(char* line) {
    // Split on spaces/tabs in place.
    char* tokens[kMaxTokens];
    unsigned count = 0;
    for (char* cursor = line; *cursor;) {
        while (*cursor == ' ' || *cursor == '\t') {
            ++cursor;
        }
        if (!*cursor) {
            break;
        }
        if (count == kMaxTokens) {
            emit("ERR SYNTAX\n");
            return;
        }
        tokens[count++] = cursor;
        while (*cursor && *cursor != ' ' && *cursor != '\t') {
            ++cursor;
        }
        if (*cursor) {
            *cursor++ = '\0';
        }
    }
    if (!count) {
        return;
    }
    const auto is = [&](const char* text, unsigned arguments) {
        return count == arguments + 1 && std::strcmp(tokens[0], text) == 0;
    };

    // ---- Immediate commands (handled on this core) ----
    if (is("PING", 0)) {
        emit("PONG 1\n");
        return;
    }
    if (is("STATUS", 0)) {
        const char* state = m_transfer ? "TRANSFER" : job_pending() ? "BUSY" : "IDLE";
        emit("STATUS %s %u\n", state, static_cast<unsigned>(m_scanner.configuration_status()));
        return;
    }
    if (is("STOP", 0)) {
        // Stays set until the next job is submitted, so it also catches a job
        // the worker has not picked up yet.
        m_stop.store(true);
        if (m_transfer) {
            m_transfer = false;
            emit("ABORT FETCH\n");
        }
        emit("OK STOP\n");
        return;
    }
    if (is("TIMING", 0)) {
        if (job_pending() || m_transfer) {
            emit("ERR BUSY\n");
            return;
        }
        // The worker only touches m_image while a job is pending.
        const auto& t = m_image.timing;
        emit("TIMING %s %llu %llu %lu %lu\n", scan::Scanner::timing_stage_name(t.stage),
             static_cast<unsigned long long>(t.budget_us),
             static_cast<unsigned long long>(t.elapsed_us),
             static_cast<unsigned long>(t.readings_per_point),
             static_cast<unsigned long>(t.readings_completed));
        return;
    }
    if (is("FETCH", 0)) {
        if (job_pending() || m_transfer) {
            emit("ERR BUSY\n");
            return;
        }
        if (!m_image.x_um || !m_image.y_um || !m_image.z_um) {
            emit("ERR NO_IMAGE\n");
            return;
        }
        m_transfer = true;
        m_transfer_index = 0;
        emit_scan_summary("BEGIN");
        return;
    }

    // ---- Hardware jobs (run on the worker core) ----
    Job job;
    bool valid = false;
    if (is("X", 2)) {
        job.kind = Kind::X;
        valid = parse_number(tokens[1], job.args[0]) && parse_number(tokens[2], job.args[1]);
    } else if (is("Y", 1)) {
        job.kind = Kind::Y;
        valid = parse_number(tokens[1], job.args[0]);
    } else if (is("Z", 1)) {
        job.kind = Kind::Z;
        valid = parse_number(tokens[1], job.args[0]);
    } else if (is("MOVE", 4)) {
        job.kind = Kind::Move;
        valid = true;
        for (unsigned i = 0; i < 4; ++i) {
            valid = valid && parse_number(tokens[i + 1], job.args[i]);
        }
    } else if (is("ADC", 0)) {
        job.kind = Kind::Adc;
        valid = true;
    } else if (is("SCAN", 8) || is("SCAN", 9)) {
        auto& s = job.scan;
        job.kind = Kind::Scan;
        valid = parse_number(tokens[1], s.x_extent_um) && parse_number(tokens[2], s.x_resolution_um) &&
                parse_number(tokens[3], s.y_extent_um) && parse_number(tokens[4], s.y_resolution_um) &&
                parse_number(tokens[5], s.sweep_hz) && parse_number(tokens[6], s.slow_speed_um_s) &&
                parse_origin(tokens[7], s.origin) && parse_flag(tokens[8], s.return_to_origin) &&
                (count == 9 || parse_sample_count(tokens[9], s.samples_per_point));
    }
    if (!valid) {
        emit("ERR SYNTAX\n");
        return;
    }
    submit(job);
}

void Commands::submit(const Job& job) {
    mutex_enter_blocking(&m_mutex);
    const bool accepted = m_state == State::Idle && !m_transfer;
    if (accepted) {
        m_job = job;
        m_stop.store(false);
        m_state = State::Queued;
    }
    mutex_exit(&m_mutex);
    if (accepted) {
        emit("OK %s\n", name(job.kind));
    } else {
        emit("ERR BUSY\n");
    }
}

// ---------------------------------------------------------------------------
// Worker (core 1)
// ---------------------------------------------------------------------------

void Commands::work() {
    mutex_enter_blocking(&m_mutex);
    if (m_state != State::Queued) {
        mutex_exit(&m_mutex);
        return;
    }
    const Job job = m_job;
    m_state = State::Running;
    mutex_exit(&m_mutex);

    m_value = 0;
    m_raw = 0;
    for (double& value : m_xyz) {
        value = std::nan("");
    }
    switch (job.kind) {
        case Kind::Scan:
            // Free the previous image first: two full images don't fit in RAM.
            m_image = {};
            m_image = m_scanner.scan(job.scan, &m_stop);
            m_status = m_image.status;
            break;
        case Kind::X:
            m_status = m_scanner.move_slow(job.args[0], job.args[1], m_value, &m_stop);
            break;
        case Kind::Y:
            m_status = m_scanner.set_fast_y(job.args[0], m_value, &m_stop);
            break;
        case Kind::Z:
            m_status = m_scanner.set_fine_z(job.args[0], m_value, &m_stop);
            break;
        case Kind::Move:
            m_status = m_scanner.move_xyz(job.args[0], job.args[1], job.args[2], job.args[3],
                                          m_xyz, &m_stop);
            break;
        case Kind::Adc:
            m_status = m_scanner.read_adc(m_raw, &m_stop);
            m_value = m_scanner.conversions().adc_um(m_raw);
            break;
    }

    mutex_enter_blocking(&m_mutex);
    m_state = State::Ready;  // the mutex also publishes the results to core 0
    mutex_exit(&m_mutex);
}

// ---------------------------------------------------------------------------
// Output (core 0)
// ---------------------------------------------------------------------------

void Commands::emit_scan_summary(const char* prefix) {
    emit("%s %u %lu %lu %lu %.17g %u\n", prefix, static_cast<unsigned>(m_image.status),
         static_cast<unsigned long>(m_image.rows), static_cast<unsigned long>(m_image.columns),
         static_cast<unsigned long>(m_image.samples_acquired), m_image.final_x_um,
         m_image.motor_was_late ? 1u : 0u);
}

void Commands::poll() {
    mutex_enter_blocking(&m_mutex);
    const bool ready = m_state == State::Ready;
    if (ready) {
        m_state = State::Idle;
    }
    mutex_exit(&m_mutex);

    // Only this core can submit the next job, so the results below cannot
    // change while they are being reported.
    if (ready) {
        const auto status = static_cast<unsigned>(m_status);
        switch (m_job.kind) {
            case Kind::Scan:
                emit_scan_summary("DONE SCAN");
                break;
            case Kind::Move:
                emit("DONE MOVE %u %.17g %.17g %.17g\n", status, m_xyz[0], m_xyz[1], m_xyz[2]);
                break;
            case Kind::Adc:
                emit("DONE ADC %u %u %.17g\n", status, m_raw, m_value);
                break;
            default:
                emit("DONE %s %u %.17g\n", name(m_job.kind), status, m_value);
                break;
        }
    }

    // FETCH sends one record per call so other IO keeps flowing.
    if (!m_transfer) {
        return;
    }
    const std::size_t rows = m_image.rows;
    const std::size_t columns = m_image.columns;
    const std::size_t i = m_transfer_index++;
    if (i < rows) {
        emit("X %lu %.9g\n", static_cast<unsigned long>(i), static_cast<double>(m_image.x_um[i]));
    } else if (i < rows + columns) {
        const std::size_t j = i - rows;
        emit("Y %lu %.9g\n", static_cast<unsigned long>(j), static_cast<double>(m_image.y_um[j]));
    } else if (i < rows + columns + rows * columns) {
        const std::size_t j = i - rows - columns;
        emit("Z %lu %.9g\n", static_cast<unsigned long>(j), static_cast<double>(m_image.z_um[j]));
    } else {
        emit("END\n");
        m_transfer = false;
    }
}

void Commands::disconnected() {
    m_stop.store(true);
    m_length = 0;
    m_discard = false;
    m_transfer = false;
}

}  // namespace io
