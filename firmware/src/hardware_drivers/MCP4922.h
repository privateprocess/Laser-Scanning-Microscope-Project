#pragma once

#include <cstdint>
#include <cstddef>
#include "pico/stdlib.h"
#include "hardware/spi.h"

// Driver for the MCP4922 dual 12-bit DAC.
//
// Supports blocking writes, non-blocking DMA writes, and timer-paced
// DMA streaming of pre-formatted waveform buffers.
//
// CS is managed manually (GPIO) to ensure proper per-word latching
// required by the MCP4922, which is incompatible with hardware CS
// during DMA bursts.
//
// LDAC behavior:
//   pin_ldac >= 0 : Driver manages LDAC. Output updates on LDAC pulse.
//                   write_dual() pulses after both channels are written
//                   for simultaneous update.
//   pin_ldac == -1: Tie LDAC low externally. Output updates immediately
//                   on CS rising edge. write_dual() updates are sequential
//                   (not simultaneous), separated by ~1 us.
//
// Only one instance is supported (static ISR routing).
// Uses DMA_IRQ_0 exclusively for the claimed DMA channel.

class MCP4922 {
public:
    enum class Channel : uint8_t { A = 0, B = 1 };
    enum class Gain    : uint8_t { x1 = 1, x2 = 0 };
    enum class Buffering : uint8_t { Unbuffered = 0, Buffered = 1 };

    struct Config {
        spi_inst_t* spi;        // SPI instance (e.g. spi0)
        uint pin_sck;           // SPI clock pin
        uint pin_mosi;          // SPI MOSI/TX pin
        uint pin_cs;            // Chip select (manual GPIO, active low)
        int  pin_ldac;          // LDAC pin, or -1 if tied low externally
        uint32_t baudrate;      // SPI clock rate in Hz (max 20 MHz)
        Gain gain;
        Buffering buffering;
    };

    explicit MCP4922(const Config& cfg);
    ~MCP4922();

    MCP4922(const MCP4922&) = delete;
    MCP4922& operator=(const MCP4922&) = delete;

    // Reconfigure gain or buffering (takes effect on next write)
    void set_gain(Gain gain);
    void set_buffering(Buffering buf);

    // Build a 16-bit command word from a 12-bit data value
    uint16_t format_command(Channel ch, uint16_t data_12bit) const;

    // Convert an array of 12-bit values to command words (in-place)
    void format_buffer(uint16_t* buf, size_t count, Channel ch) const;

    // Interleave two 12-bit arrays into [A,B,A,B,...] command words.
    // out must have space for 2*count entries.
    void format_dual_buffer(uint16_t* out, const uint16_t* data_a,
                            const uint16_t* data_b, size_t count) const;

    // --- Blocking writes (do not call while streaming) ---
    void write(Channel ch, uint16_t data_12bit);
    void write_dual(uint16_t data_a, uint16_t data_b);

    // --- Non-blocking DMA write (do not call while streaming) ---
    // Initiates transfer and returns immediately. DMA ISR raises CS
    // and pulses LDAC when the SPI transfer completes.
    void write_dma(Channel ch, uint16_t data_12bit);
    bool is_busy() const;
    void wait() const;

    // --- Streaming ---
    // Stream pre-formatted command words at a fixed sample rate.
    // buf must remain valid for the lifetime of the stream.
    //
    // For single-channel: format with format_buffer(), ldac_period=1.
    // For dual-channel:   format with format_dual_buffer(), ldac_period=2.
    //   sample_rate_hz is the per-sample rate (so effective update rate
    //   for each channel pair is sample_rate_hz / 2).
    void start_stream(const uint16_t* buf, size_t count,
                      uint32_t sample_rate_hz, bool loop,
                      uint ldac_period = 1);
    void stop_stream();
    bool is_streaming() const;

    // Software shutdown (high-impedance output)
    void shutdown(Channel ch);

private:
    void cs_low();
    void cs_high();
    void ldac_pulse();

    static void dma_isr();
    static bool stream_timer_cb(struct repeating_timer* t);

    Config m_cfg;
    int    m_dma_ch;
    volatile uint16_t m_dma_word;
    volatile bool     m_busy;

    volatile bool     m_streaming;
    const uint16_t*   m_stream_buf;
    size_t            m_stream_len;
    volatile size_t   m_stream_pos;
    bool              m_stream_loop;
    uint              m_stream_ldac_period;
    volatile uint     m_stream_ldac_cnt;
    struct repeating_timer m_timer;

    static MCP4922* s_instance;
};
