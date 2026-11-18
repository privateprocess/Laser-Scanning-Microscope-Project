#include "commands.h"
#include "motion/conversions.h"
#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace io {
namespace {
bool number(const char* text, double& value) {
    errno = 0;
    char* end;
    value = std::strtod(text, &end);
    return end != text && *end == '\0' && errno != ERANGE && std::isfinite(value);
}
bool sample_count(const char* text, int32_t& value) {
    errno = 0;
    char* end;
    const long count = std::strtol(text, &end, 10);
    if (end == text || *end != '\0' || errno == ERANGE ||
        count > INT32_MAX || (count != -1 && count < 1)) { return false; }
    value = static_cast<int32_t>(count);
    return true;
}
bool origin(const char* text, scan::Scanner::Origin& value) {
    using O = scan::Scanner::Origin;
    struct Entry { const char* name; O value; };
    const Entry entries[] = {{"CENTER", O::Center}, {"BOTTOM_LEFT", O::BottomLeft},
        {"BOTTOM_RIGHT", O::BottomRight}, {"TOP_LEFT", O::TopLeft}, {"TOP_RIGHT", O::TopRight}};
    for (const auto& entry : entries) {
        if (std::strcmp(text, entry.name) == 0) { value = entry.value; return true; }
    }
    return false;
}
} // namespace

Commands::Commands(scan::Scanner& scanner, Write write, void* context)
    : m_scanner(scanner), m_write(write), m_context(context) { mutex_init(&m_mutex); }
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
        case Kind::Move: return "MOVE";
        case Kind::Z: return "Z";
        case Kind::Adc: return "ADC";
        case Kind::Scan: return "SCAN";
    }
    return "UNKNOWN";
}
void Commands::feed(char byte) {
    if (byte == '\n' || byte == '\r') {
        if (m_discard) { emit("ERR LINE\n"); }
        else if (m_length) { m_line[m_length] = '\0'; command(m_line); }
        m_length = 0; m_discard = false;
    } else if (!m_discard) {
        // Discard the ENTIRE malformed/overlong line, not just its prefix. A
        // suffix such as "X 100 10" must never become an unintended command.
        if ((byte != '\t' && (static_cast<unsigned char>(byte) < 32 ||
             static_cast<unsigned char>(byte) > 126)) || m_length == sizeof(m_line) - 1) {
            m_discard = true;
        } else { m_line[m_length++] = byte; }
    }
}
void Commands::submit(const Job& job) {
    mutex_enter_blocking(&m_mutex);
    if (m_state != State::Idle || m_transfer) {
        mutex_exit(&m_mutex); emit("ERR BUSY\n"); return;
    }
    m_job = job;
    m_stop.store(false);
    m_state = State::Queued;
    mutex_exit(&m_mutex);
    emit("OK %s\n", name(job.kind));
}
void Commands::command(char* line) {
    char* tokens[12];
    unsigned count = 0;
    char* cursor = line;
    while (*cursor) {
        while (*cursor == ' ' || *cursor == '\t') { ++cursor; }
        if (!*cursor) { break; }
        if (count == 12) { emit("ERR SYNTAX\n"); return; }
        tokens[count++] = cursor;
        while (*cursor && *cursor != ' ' && *cursor != '\t') { ++cursor; }
        if (*cursor) { *cursor++ = '\0'; }
    }
    if (!count) { return; }
    const auto is = [&](const char* text) { return std::strcmp(tokens[0], text) == 0; };
    if (is("PING") && count == 1) { emit("PONG 1\n"); return; }
    if (is("TIMING") && count == 1) {
        mutex_enter_blocking(&m_mutex);
        const bool busy = m_state != State::Idle;
        mutex_exit(&m_mutex);
        if (busy || m_transfer) { emit("ERR BUSY\n"); return; }
        // The worker cannot change the retained result until core 0 submits
        // another job. Keep diagnostics out of the acquisition timing path.
        const auto& t = m_image.timing;
        emit("TIMING %s %llu %llu %lu %lu\n", scan::Scanner::timing_stage_name(t.stage),
            static_cast<unsigned long long>(t.budget_us),
            static_cast<unsigned long long>(t.elapsed_us),
            static_cast<unsigned long>(t.readings_per_point),
            static_cast<unsigned long>(t.readings_completed));
        return;
    }
    if (is("STATUS") && count == 1) {
        mutex_enter_blocking(&m_mutex);
        const bool busy = m_state != State::Idle;
        mutex_exit(&m_mutex);
        emit("STATUS %s %u\n", m_transfer ? "TRANSFER" : busy ? "BUSY" : "IDLE",
             static_cast<unsigned>(m_scanner.configuration_status()));
        return;
    }
    if (is("STOP") && count == 1) {
        m_stop.store(true); // persistent even if the worker hasn't entered Scanner yet
        if (m_transfer) { m_transfer = false; emit("ABORT FETCH\n"); }
        emit("OK STOP\n");
        return;
    }
    if (is("FETCH") && count == 1) {
        mutex_enter_blocking(&m_mutex);
        const bool busy = m_state != State::Idle;
        mutex_exit(&m_mutex);
        if (busy || m_transfer) { emit("ERR BUSY\n"); return; }
        if (!m_image.y_um || !m_image.x_um || !m_image.z_um) { emit("ERR NO_IMAGE\n"); return; }
        m_transfer = true; m_transfer_index = 0;
        emit("BEGIN %u %lu %lu %lu %.17g %u\n", static_cast<unsigned>(m_image.status),
            static_cast<unsigned long>(m_image.rows), static_cast<unsigned long>(m_image.columns),
            static_cast<unsigned long>(m_image.samples_acquired), m_image.final_x_um,
            m_image.motor_was_late ? 1u : 0u);
        return;
    }
    Job job;
    if (is("X") && count == 3 && number(tokens[1], job.first) && number(tokens[2], job.second)) {
        job.kind = Kind::X;
    } else if (is("Y") && count == 2 && number(tokens[1], job.first)) {
        job.kind = Kind::Y;
    } else if (is("MOVE") && count == 5 && number(tokens[1], job.first) &&
        number(tokens[2], job.second) && number(tokens[3], job.third) && number(tokens[4], job.speed)) {
        job.kind = Kind::Move;
    } else if (is("Z") && count == 2 && number(tokens[1], job.first)) {
        job.kind = Kind::Z;
    } else if (is("ADC") && count == 1) {
        job.kind = Kind::Adc;
    } else if (is("SCAN") && (count == 9 || count == 10) &&
        number(tokens[1], job.scan.x_extent_um) && number(tokens[2], job.scan.x_resolution_um) &&
        number(tokens[3], job.scan.y_extent_um) && number(tokens[4], job.scan.y_resolution_um) &&
        number(tokens[5], job.scan.sweep_hz) && number(tokens[6], job.scan.slow_speed_um_s) &&
        origin(tokens[7], job.scan.origin) &&
        (std::strcmp(tokens[8], "0") == 0 || std::strcmp(tokens[8], "1") == 0) &&
        (count == 9 || sample_count(tokens[9], job.scan.samples_per_point))) {
        job.kind = Kind::Scan;
        job.scan.return_to_origin = tokens[8][0] == '1';
    } else { emit("ERR SYNTAX\n"); return; }
    submit(job);
}
void Commands::work() {
    mutex_enter_blocking(&m_mutex);
    if (m_state != State::Queued) { mutex_exit(&m_mutex); return; }
    const Job job = m_job;
    m_state = State::Running;
    mutex_exit(&m_mutex);
    m_value = 0; m_raw = 0;
    for (double& value : m_xyz) { value = std::nan(""); }
    if (job.kind == Kind::Scan) {
        // Free the previous image BEFORE allocating another. Never hold two
        // full-size results in the Pico's limited RAM.
        m_image = {};
        m_image = m_scanner.scan(job.scan, &m_stop);
        m_status = m_image.status;
    } else if (job.kind == Kind::X) {
        m_status = m_scanner.move_slow(job.first, job.second, m_value, &m_stop);
    } else if (job.kind == Kind::Y) {
        m_status = m_scanner.set_fast_y(job.first, m_value, &m_stop);
    } else if (job.kind == Kind::Move) {
        m_status = m_scanner.move_xyz(job.first, job.second, job.third, job.speed, m_xyz, &m_stop);
    } else if (job.kind == Kind::Z) {
        m_status = m_scanner.set_fine_z(job.first, m_value, &m_stop);
    } else {
        m_status = m_scanner.read_adc(m_raw, &m_stop);
        m_value = m_scanner.conversions().adc_um(m_raw);
    }
    mutex_enter_blocking(&m_mutex);
    m_state = State::Ready; // mutex publishes result data to the IO core
    mutex_exit(&m_mutex);
}
void Commands::poll() {
    mutex_enter_blocking(&m_mutex);
    const bool ready = m_state == State::Ready;
    if (ready) { m_state = State::Idle; }
    mutex_exit(&m_mutex);
    // Only feed() can submit another job; it runs on this same core, so the
    // worker cannot overwrite this result while it is being reported.
    if (ready) {
        if (m_job.kind == Kind::Scan) {
            emit("DONE SCAN %u %lu %lu %lu %.17g %u\n", static_cast<unsigned>(m_status),
                static_cast<unsigned long>(m_image.rows), static_cast<unsigned long>(m_image.columns),
                static_cast<unsigned long>(m_image.samples_acquired), m_image.final_x_um,
                m_image.motor_was_late ? 1u : 0u);
        } else if (m_job.kind == Kind::Move) {
            emit("DONE MOVE %u %.17g %.17g %.17g\n", static_cast<unsigned>(m_status),
                m_xyz[0], m_xyz[1], m_xyz[2]);
        } else if (m_job.kind == Kind::Adc) {
            emit("DONE ADC %u %u %.17g\n", static_cast<unsigned>(m_status), m_raw, m_value);
        } else {
            emit("DONE %s %u %.17g\n", name(m_job.kind), static_cast<unsigned>(m_status), m_value);
        }
    }
    if (!m_transfer) { return; }
    const auto i = m_transfer_index++;
    if (i < m_image.rows) { emit("X %lu %.9g\n", static_cast<unsigned long>(i), static_cast<double>(m_image.x_um[i])); }
    else if (i < m_image.columns + m_image.rows) {
        const auto j = i - m_image.rows;
        emit("Y %lu %.9g\n", static_cast<unsigned long>(j), static_cast<double>(m_image.y_um[j]));
    } else {
        const auto j = i - m_image.columns - m_image.rows;
        if (j < m_image.columns * m_image.rows) {
            emit("Z %lu %.9g\n", static_cast<unsigned long>(j), static_cast<double>(m_image.z_um[j]));
        } else { emit("END\n"); m_transfer = false; }
    }
}
void Commands::disconnected() {
    m_stop.store(true);
    m_length = 0; m_discard = false; m_transfer = false;
}
} // namespace io
