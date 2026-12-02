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
constexpr double kMaxStreamHz = 50.0;
constexpr unsigned kRecordsPerPoll = 16;

bool parse_number(const char* text, double& value) {
    errno = 0;
    char* end;
    value = std::strtod(text, &end);
    return end != text && *end == '\0' && errno != ERANGE && std::isfinite(value);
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

bool parse_sign(const char* text, int& value) {
    if (std::strcmp(text, "1") == 0) {
        value = 1;
        return true;
    }
    if (std::strcmp(text, "-1") == 0) {
        value = -1;
        return true;
    }
    return false;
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

bool parse_optional_sign(const char* text, void* target) {
    int value;
    if (!parse_sign(text, value)) {
        return false;
    }
    *static_cast<std::optional<int>*>(target) = value;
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
    : m_scanner(scanner), m_write(write), m_context(context) {}

void Commands::emit(const char* format, ...) {
    char text[256];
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
        case Kind::Sweep: return "FSWEEP";
    }
    return "UNKNOWN";
}

bool Commands::job_pending() {
    return m_state.load() != State::Idle;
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
    Field fields[] = {
        {"SX", parse_into<double, parse_number>, &scan.stage_x_extent_um},
        {"SX_STEP", parse_into<double, parse_number>, &scan.stage_x_step_um},
        {"T", parse_into<double, parse_number>, &scan.tracking_extent_um},
        {"T_STEP", parse_into<double, parse_number>, &scan.tracking_step_um},
        {"HZ", parse_into<double, parse_number>, &scan.sweep_hz},
        {"SPEED", parse_into<double, parse_number>, &scan.stage_x_speed_um_s},
        {"ORIGIN", parse_into<Scanner::Origin, parse_origin>, &scan.origin},
        {"RETURN", parse_into<bool, parse_flag>, &scan.return_to_origin},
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

bool Commands::parse_sweep(char** args, unsigned count, Scanner::SweepParameters& sweep) {
    Field fields[] = {
        {"F0", parse_into<double, parse_number>, &sweep.start_um},
        {"F1", parse_into<double, parse_number>, &sweep.end_um},
        {"SPEED", parse_into<double, parse_number>, &sweep.speed_um_s},
    };
    if (!parse_fields(args, count, fields)) {
        return false;
    }
    for (const auto& field : fields) {
        if (!field.seen) {
            return false;
        }
    }
    return true;
}

// SERVO [KP= KI= KD= SET= LOST= SIGN=]: change the given values, then report.
bool Commands::servo_command(char** args, unsigned count) {
    std::optional<double> kp, ki, kd, setpoint, lost;
    std::optional<int> sign;
    Field fields[] = {
        {"KP", parse_optional_number, &kp},
        {"KI", parse_optional_number, &ki},
        {"KD", parse_optional_number, &kd},
        {"SET", parse_optional_number, &setpoint},
        {"LOST", parse_optional_number, &lost},
        {"SIGN", parse_optional_sign, &sign},
    };
    if (!parse_fields(args, count, fields) || (lost && *lost < 0.0)) {
        return false;
    }
    auto* servo = m_scanner.focus_servo();
    if (!servo) {
        emit("ERR CONFIG\n");
        return true;
    }
    auto gains = servo->gains();
    gains.kp = static_cast<float>(kp.value_or(gains.kp));
    gains.ki = static_cast<float>(ki.value_or(gains.ki));
    gains.kd = static_cast<float>(kd.value_or(gains.kd));
    gains.setpoint = static_cast<float>(setpoint.value_or(gains.setpoint));
    gains.lost = static_cast<float>(lost.value_or(gains.lost));
    gains.sign = sign.value_or(gains.sign);
    servo->set_gains(gains);
    emit_servo();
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
    if (is("POS") && arg_count == 0) {
        emit_position("POS", m_scanner.position());  // atomics: fine while busy
        return;
    }
    if (is("LOCK") && arg_count == 1) {
        bool on;
        if (!parse_flag(args[0], on)) {
            emit("ERR SYNTAX\n");
            return;
        }
        if (!on) {
            m_scanner.unlock_focus();
            emit("OK LOCK\n");
            return;
        }
        // Locking takes over focus, which a running job may be writing.
        if (job_pending()) {
            emit("ERR BUSY\n");
            return;
        }
        if (m_scanner.lock_focus() != Scanner::Status::Completed) {
            emit("ERR CONFIG\n");
            return;
        }
        emit("OK LOCK\n");
        return;
    }
    if (is("SERVO")) {
        if (!servo_command(args, arg_count)) {
            emit("ERR SYNTAX\n");
        }
        return;
    }
    if (is("STREAM") && arg_count == 1) {
        std::optional<double> hz;
        Field fields[] = {{"HZ", parse_optional_number, &hz}};
        if (!parse_fields(args, arg_count, fields) || !hz || *hz < 0.0 || *hz > kMaxStreamHz) {
            emit("ERR SYNTAX\n");
            return;
        }
        m_stream_period_us = *hz > 0.0 ? static_cast<uint32_t>(std::lround(1e6 / *hz)) : 0;
        m_next_telemetry = delayed_by_us(get_absolute_time(), m_stream_period_us);
        m_stats_pending = false;
        if (auto* servo = m_scanner.focus_servo()) {
            servo->request_stats();  // start the first interval now
        }
        emit("OK STREAM\n");
        return;
    }
    // The commands below read state that the worker changes while a job runs.
    const bool reads_job_state = is("TIMING") || is("FETCH");
    if (reads_job_state && arg_count == 0 && (job_pending() || m_transfer)) {
        emit("ERR BUSY\n");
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
        if (!m_image.stage_x_um || !m_image.tracking_um || !m_image.signal || !m_image.focus_um) {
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
    } else if (is("FSWEEP")) {
        job.kind = Kind::Sweep;
        valid = parse_sweep(args, arg_count, job.sweep);
    }
    if (!valid) {
        emit("ERR SYNTAX\n");
        return;
    }
    submit(job);
}

void Commands::submit(const Job& job) {
    if (m_state.load() != State::Idle || m_transfer) {
        emit("ERR BUSY\n");
        return;
    }
    m_job = job;  // core 1 doesn't read m_job until it sees Queued
    m_stop.store(false);
    m_progress.store(0);
    m_streamed = 0;
    m_state.store(State::Queued);
    emit("OK %s\n", name(job.kind));
}

// ---------------------------------------------------------------------------
// Worker (core 1)
// ---------------------------------------------------------------------------

void Commands::work() {
    if (m_state.load() != State::Queued) {
        return;
    }
    const Job job = m_job;
    m_state.store(State::Running);

    switch (job.kind) {
        case Kind::Scan:
            m_scanner.scan(job.scan, m_image, &m_progress, &m_stop);
            m_status = m_image.status;
            break;
        case Kind::Sweep:
            m_scanner.focus_sweep(job.sweep, m_sweep, &m_progress, &m_stop);
            m_status = m_sweep.status;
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

    m_state.store(State::Ready);  // also publishes the results to core 0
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

void Commands::emit_pixel(std::size_t index) {
    emit("P %lu %.9g %.9g\n", static_cast<unsigned long>(index),
         static_cast<double>(m_image.signal[index]), static_cast<double>(m_image.focus_um[index]));
}

void Commands::emit_servo() {
    auto* servo = m_scanner.focus_servo();
    const auto g = servo->gains();
    const char* state = servo->locked() ? "LOCKED" : servo->lost() ? "LOST" : "UNLOCKED";
    emit("SERVO KP=%.9g KI=%.9g KD=%.9g SET=%.9g LOST=%.9g SIGN=%d STATE=%s RATE=%.9g\n",
         static_cast<double>(g.kp), static_cast<double>(g.ki), static_cast<double>(g.kd),
         static_cast<double>(g.setpoint), static_cast<double>(g.lost), g.sign, state,
         1e6 / servo->period_us());
}

void Commands::emit_telemetry() {
    const auto p = m_scanner.position();
    auto* servo = m_scanner.focus_servo();
    servo::FocusServo::Stats stats;
    bool locked = false;
    bool lost = false;
    unsigned long overruns = 0;
    if (servo) {
        stats = servo->published_stats();
        locked = servo->locked();
        lost = servo->lost();
        overruns = servo->overruns();
    }
    const double mean = stats.count ? static_cast<double>(stats.fes_mean) : NAN;
    const char* state = m_transfer ? "TRANSFER" : job_pending() ? "BUSY" : "IDLE";
    emit("TLM MS=%llu SX=%.9g T=%.9g F=%.9g FES=%.6g FES_MIN=%u FES_MAX=%u N=%lu LOCK=%u "
         "LOST=%u OVR=%lu STATE=%s PROG=%lu\n",
         static_cast<unsigned long long>(to_us_since_boot(get_absolute_time()) / 1000),
         p.stage_x_um, p.tracking_um, p.focus_um, mean, stats.fes_min, stats.fes_max,
         static_cast<unsigned long>(stats.count), locked ? 1u : 0u, lost ? 1u : 0u, overruns,
         state, static_cast<unsigned long>(m_progress.load()));
}

bool Commands::stream_records() {
    const std::size_t done = m_progress.load();
    for (unsigned i = 0; i < kRecordsPerPoll && m_streamed < done; ++i, ++m_streamed) {
        if (m_job.kind == Kind::Scan) {
            emit_pixel(Scanner::pixel_index(m_image, m_streamed));
        } else if (m_job.kind == Kind::Sweep) {
            const long code = m_sweep.start_code + m_sweep.step * static_cast<long>(m_streamed);
            emit("W %lu %ld %.9g %.9g\n", static_cast<unsigned long>(m_streamed), code,
                 static_cast<double>(m_sweep.focus_um[m_streamed]),
                 static_cast<double>(m_sweep.fes[m_streamed]));
        }
    }
    return m_streamed >= done;
}

void Commands::poll() {
    const State state = m_state.load();
    if (state == State::Running) {
        stream_records();
    } else if (state == State::Ready && stream_records()) {
        // Only this core submits jobs, so the results cannot change while they
        // are being reported.
        m_state.store(State::Idle);
        const auto status = static_cast<unsigned>(m_status);
        switch (m_job.kind) {
            case Kind::Scan:
                emit_scan_summary("DONE SCAN");
                break;
            case Kind::Sweep:
                emit("DONE FSWEEP %u %lu %lu\n", status, static_cast<unsigned long>(m_sweep.points),
                     static_cast<unsigned long>(m_sweep.completed));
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

    // Telemetry: when due, ask the sampler for its statistics; send the line
    // once a tick has published them (or at once if it isn't running).
    auto* servo = m_scanner.focus_servo();
    if (m_stream_period_us && !m_stats_pending && time_reached(m_next_telemetry)) {
        m_stats_pending = true;
        if (servo && servo->running()) {
            servo->request_stats();
        }
    }
    if (m_stats_pending && (!servo || !servo->running() || servo->stats_ready())) {
        m_stats_pending = false;
        emit_telemetry();
        m_next_telemetry = delayed_by_us(m_next_telemetry, m_stream_period_us);
        if (time_reached(m_next_telemetry)) {
            m_next_telemetry = delayed_by_us(get_absolute_time(), m_stream_period_us);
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
        emit_pixel(i - rows - columns);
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
    m_stream_period_us = 0;
    m_stats_pending = false;
}

}  // namespace io
