#include "commands.h"

#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>

namespace io {

namespace {

using Scanner = scan::Scanner;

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

bool parse_origin(const char* text, Scanner::Origin& value) {
    using O = Scanner::Origin;
    struct Entry {
        const char* name;
        O value;
    };
    static constexpr Entry kEntries[] = {
        {"CENTER", O::Center},           {"BOTTOM_LEFT", O::BottomLeft},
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

// One KEY=value argument. `parse` stores the value and returns false if it
// is malformed; `seen` rejects repeated keys.
struct Field {
    const char* key;
    bool (*parse)(const char* text, void* target);
    void* target;
    bool seen = false;
};

template <typename T, bool (*Parse)(const char*, T&)>
bool parse_into(const char* text, void* target) {
    return Parse(text, *static_cast<T*>(target));
}

bool parse_optional_number(const char* text, void* target) {
    double value;
    if (!parse_number(text, value)) {
        return false;
    }
    *static_cast<std::optional<double>*>(target) = value;
    return true;
}

// Fill `fields` from KEY=value tokens. Unknown or repeated keys fail.
template <std::size_t N>
bool parse_fields(char** args, unsigned count, Field (&fields)[N]) {
    for (unsigned i = 0; i < count; ++i) {
        char* equals = std::strchr(args[i], '=');
        if (!equals) {
            return false;
        }
        *equals = '\0';
        Field* field = nullptr;
        for (auto& candidate : fields) {
            if (std::strcmp(args[i], candidate.key) == 0) {
                field = &candidate;
            }
        }
        if (!field || field->seen || !field->parse(equals + 1, field->target)) {
            return false;
        }
        field->seen = true;
    }
    return true;
}

}  // namespace

Commands::Commands(Scanner& scanner, Write write, void* context)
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

void Commands::emit_position(const char* prefix, const Scanner::Position& position) {
    emit("%s SX=%.17g T=%.17g F=%.17g\n", prefix, position.stage_x_um, position.tracking_um,
         position.focus_um);
}

const char* Commands::name(Kind kind) {
    switch (kind) {
        case Kind::MoveAbs: return "MOVE_ABS";
        case Kind::MoveRel: return "MOVE_REL";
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
    // tail can never run as a command of its own.
    const auto c = static_cast<unsigned char>(byte);
    const bool printable = byte == '\t' || (c >= 32 && c <= 126);
    if (!printable || m_length == sizeof(m_line) - 1) {
        m_discard = true;
    } else {
        m_line[m_length++] = byte;
    }
}

bool Commands::parse_move(char** args, unsigned count, Scanner::Move& move) {
    std::optional<double> speed;
    Field fields[] = {
        {"SX", parse_optional_number, &move.stage_x_um},
        {"T", parse_optional_number, &move.tracking_um},
        {"F", parse_optional_number, &move.focus_um},
        {"SPEED", parse_optional_number, &speed},
    };
    if (!parse_fields(args, count, fields)) {
        return false;
    }
    // At least one axis; SPEED goes with (and only with) SX.
    if (!move.stage_x_um && !move.tracking_um && !move.focus_um) {
        return false;
    }
    if (move.stage_x_um.has_value() != speed.has_value()) {
        return false;
    }
    move.stage_x_speed_um_s = speed.value_or(0.0);
    return true;
}

bool Commands::parse_scan(char** args, unsigned count, Scanner::Parameters& scan) {
    scan.origin = Scanner::Origin::Center;
    scan.return_to_origin = true;
    scan.samples_per_point = 1;
    Field fields[] = {
        {"SX", parse_into<double, parse_number>, &scan.stage_x_extent_um},
        {"SX_STEP", parse_into<double, parse_number>, &scan.stage_x_step_um},
        {"T", parse_into<double, parse_number>, &scan.tracking_extent_um},
        {"T_STEP", parse_into<double, parse_number>, &scan.tracking_step_um},
        {"HZ", parse_into<double, parse_number>, &scan.sweep_hz},
        {"SPEED", parse_into<double, parse_number>, &scan.stage_x_speed_um_s},
        {"ORIGIN", parse_into<Scanner::Origin, parse_origin>, &scan.origin},
        {"RETURN", parse_into<bool, parse_flag>, &scan.return_to_origin},
        {"SAMPLES", parse_into<int32_t, parse_sample_count>, &scan.samples_per_point},
    };
    if (!parse_fields(args, count, fields)) {
        return false;
    }
    for (std::size_t i = 0; i < 6; ++i) {  // the first six are required
        if (!fields[i].seen) {
            return false;
        }
    }
    return true;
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
    const auto is = [&](const char* text) { return std::strcmp(tokens[0], text) == 0; };
    char** args = tokens + 1;
    const unsigned arg_count = count - 1;

    // ---- Immediate commands (answered on this core) ----
    if (is("PING") && arg_count == 0) {
        emit("PONG %d\n", kProtocolVersion);
        return;
    }
    if (is("STATUS") && arg_count == 0) {
        const char* state = m_transfer ? "TRANSFER" : job_pending() ? "BUSY" : "IDLE";
        emit("STATUS %s %u\n", state, static_cast<unsigned>(m_scanner.configuration_status()));
        return;
    }
    if (is("STOP") && arg_count == 0) {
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
    // The commands below read state that the worker changes while a job runs.
    const bool reads_job_state = is("POS") || is("TIMING") || is("FETCH");
    if (reads_job_state && arg_count == 0 && (job_pending() || m_transfer)) {
        emit("ERR BUSY\n");
        return;
    }
    if (is("POS") && arg_count == 0) {
        emit_position("POS", m_scanner.position());
        return;
    }
    if (is("TIMING") && arg_count == 0) {
        const auto& t = m_image.timing;
        emit("TIMING %s %llu %llu %lu %lu\n", Scanner::timing_stage_name(t.stage),
             static_cast<unsigned long long>(t.budget_us),
             static_cast<unsigned long long>(t.elapsed_us),
             static_cast<unsigned long>(t.readings_per_point),
             static_cast<unsigned long>(t.readings_completed));
        return;
    }
    if (is("FETCH") && arg_count == 0) {
        if (!m_image.stage_x_um || !m_image.tracking_um || !m_image.signal) {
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
    if (is("MOVE_ABS") || is("MOVE_REL")) {
        job.kind = is("MOVE_ABS") ? Kind::MoveAbs : Kind::MoveRel;
        job.move.relative = job.kind == Kind::MoveRel;
        valid = parse_move(args, arg_count, job.move);
    } else if (is("ADC")) {
        job.kind = Kind::Adc;
        valid = arg_count == 0;
    } else if (is("SCAN")) {
        job.kind = Kind::Scan;
        valid = parse_scan(args, arg_count, job.scan);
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

    switch (job.kind) {
        case Kind::Scan:
            // Free the previous image first: two full images don't fit in RAM.
            m_image = {};
            m_image = m_scanner.scan(job.scan, &m_stop);
            m_status = m_image.status;
            break;
        case Kind::MoveAbs:
        case Kind::MoveRel:
            m_status = m_scanner.move(job.move, m_position, &m_stop);
            break;
        case Kind::Adc:
            m_raw = 0;
            m_status = m_scanner.read_adc(m_raw, &m_stop);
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
         static_cast<unsigned long>(m_image.samples_acquired), m_image.final_stage_x_um,
         m_image.motor_was_late ? 1u : 0u);
}

void Commands::poll() {
    mutex_enter_blocking(&m_mutex);
    const bool ready = m_state == State::Ready;
    if (ready) {
        m_state = State::Idle;
    }
    mutex_exit(&m_mutex);

    // Only this core submits jobs, so the results cannot change while they
    // are being reported.
    if (ready) {
        const auto status = static_cast<unsigned>(m_status);
        switch (m_job.kind) {
            case Kind::Scan:
                emit_scan_summary("DONE SCAN");
                break;
            case Kind::MoveAbs:
            case Kind::MoveRel: {
                char prefix[32];
                std::snprintf(prefix, sizeof(prefix), "DONE %s %u", name(m_job.kind), status);
                emit_position(prefix, m_position);
                break;
            }
            case Kind::Adc:
                emit("DONE ADC %u %u %.17g\n", status, m_raw,
                     m_scanner.conversions().signal(m_raw));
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
        emit("SX %lu %.9g\n", static_cast<unsigned long>(i),
             static_cast<double>(m_image.stage_x_um[i]));
    } else if (i < rows + columns) {
        const std::size_t j = i - rows;
        emit("T %lu %.9g\n", static_cast<unsigned long>(j),
             static_cast<double>(m_image.tracking_um[j]));
    } else if (i < rows + columns + rows * columns) {
        const std::size_t k = i - rows - columns;
        emit("S %lu %.9g\n", static_cast<unsigned long>(k), static_cast<double>(m_image.signal[k]));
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
