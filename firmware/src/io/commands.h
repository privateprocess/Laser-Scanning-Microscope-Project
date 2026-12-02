#pragma once
#include <atomic>
#include <cstddef>
#include "scan/scan.h"

namespace io {

constexpr int kProtocolVersion = 3;

// Serial command layer; see io/README.md for the protocol.
//
// One job slot, no queue. Core 0 calls feed()/poll()/disconnected() and does
// all output; core 1 calls work(), which runs the pending job to completion.
// `write` receives one complete, newline-terminated line at a time.
class Commands {
public:
    using Write = void (*)(void* context, const char* line);

    Commands(scan::Scanner& scanner, Write write, void* context);
    void feed(char byte);  // core 0: one received byte
    // Core 0: stream live records, report a finished job, send telemetry and
    // one FETCH record.
    void poll();
    void work();           // core 1: run the pending job, if any (blocks)
    void disconnected();   // core 0: drop partial input/transfer/stream and request stop

private:
    enum class State { Idle, Queued, Running, Ready };
    enum class Kind { MoveAbs, MoveRel, Adc, Scan, Sweep };
    struct Job {
        Kind kind = Kind::Adc;
        scan::Scanner::Move move{};
        scan::Scanner::Parameters scan{};
        scan::Scanner::SweepParameters sweep{};
    };

    void command(char* line);
    bool parse_move(char** args, unsigned count, scan::Scanner::Move& move);
    bool parse_scan(char** args, unsigned count, scan::Scanner::Parameters& scan);
    bool parse_sweep(char** args, unsigned count, scan::Scanner::SweepParameters& sweep);
    bool servo_command(char** args, unsigned count);
    void submit(const Job& job);
    bool job_pending();
    void emit(const char* format, ...);
    void emit_position(const char* prefix, const scan::Scanner::Position& position);
    void emit_scan_summary(const char* prefix);
    void emit_pixel(std::size_t index);
    void emit_servo();
    void emit_telemetry();
    bool stream_records();  // true once every record of the current job was sent
    static const char* name(Kind kind);

    scan::Scanner& m_scanner;
    Write m_write;
    void* m_context;

    // Job handoff between the cores. Each change of m_state is made by one
    // core only: core 0 sets Queued (after writing m_job) and Idle; core 1 sets
    // Running and Ready (after writing the results). The atomic store/load
    // publishes m_job and the results to the other core.
    //
    // Deliberately lock-free: core 1 checks m_state continuously while idle.
    // When that check took a mutex, the constant locking on core 1 could
    // starve core 0 of the USB stack's lock (RP2350 software spin locks are
    // neighbouring bytes), and USB stopped responding.
    std::atomic<State> m_state{State::Idle};
    Job m_job;
    std::atomic<bool> m_stop{false};
    // Records (pixels or sweep points) the running job has finished; set by
    // core 1, which writes each record before counting it.
    std::atomic<std::size_t> m_progress{0};

    // Job results: written by core 1 while Running, read by core 0 once Ready
    // (and, for records below m_progress, while Running).
    scan::Scanner::Status m_status = scan::Scanner::Status::Completed;
    scan::Scanner::Position m_position{};
    uint16_t m_raw = 0;
    scan::Scanner::Result m_image;  // retained until the next SCAN
    scan::Scanner::Sweep m_sweep;   // retained until the next FSWEEP

    // Core 0 only.
    char m_line[256]{};
    std::size_t m_length = 0;
    bool m_discard = false;
    bool m_transfer = false;
    std::size_t m_transfer_index = 0;
    std::size_t m_streamed = 0;  // live records sent for the current job
    uint32_t m_stream_period_us = 0;  // telemetry; 0 = off
    absolute_time_t m_next_telemetry = nil_time;
    bool m_stats_pending = false;  // requested FES statistics, not yet sent
};

}  // namespace io
