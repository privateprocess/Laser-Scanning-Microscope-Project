#pragma once

#include <cstdint>
#include "pico/stdlib.h"
#include "hardware/spi.h"

// Driver for the MCP4922 dual 12-bit voltage output DAC (DS22250A).
//
// Every transfer is one 16-bit write command: four configuration bits
// (A/B, BUF, GA, SHDN) followed by twelve data bits, clocked MSB first in
// mode 0,0 with CS held low for all sixteen clocks.  The device is
// write-only -- nothing is ever read back -- and the input register is
// latched on the CS rising edge (Section 5.2).
//
// Writes block; one costs about a microsecond at 20 MHz, and the output
// settles 4.5 us after it is latched.
//
// LDAC behavior:
//   pin_ldac >= 0 : the driver holds LDAC high and pulses it after a
//                   write, so write_dual() updates both outputs at the
//                   same instant.
//   pin_ldac == -1: tie LDAC low on the board.  Each output updates on
//                   its own CS rising edge, so write_dual() moves the two
//                   channels about a microsecond apart.
//
// The driver owns the SPI instance: it sets 16-bit frames in the
// constructor and never changes them.
//
// Out of power-on reset both outputs are high impedance (~500 kOhm) until
// the first write command has been latched.

namespace drivers {

class MCP4922 {
public:
    // Configuration bits, valued as in the write command register
    // (Register 5-1).
    enum class Channel   : uint8_t { A = 0, B = 1 };                 // A/B
    enum class Buffering : uint8_t { Unbuffered = 0, Buffered = 1 }; // BUF
    enum class Gain      : uint8_t { x2 = 0, x1 = 1 };               // GA

    struct Config {
        spi_inst_t* spi;      // SPI instance (e.g. spi0)
        uint pin_sck;         // SCK
        uint pin_mosi;        // SDI on the DAC
        uint pin_cs;          // CS, manual GPIO, active low
        int  pin_ldac;        // LDAC, or -1 when tied low externally
        uint32_t baudrate;    // clamped to kMaxBaudrate
        Gain gain;
        Buffering buffering;
    };

    static constexpr uint32_t kMaxBaudrate = 20000000;  // FCLK max, 20 MHz
    static constexpr uint16_t kMaxCode     = 4095;      // 12 data bits

    explicit MCP4922(const Config& cfg);

    MCP4922(const MCP4922&) = delete;
    MCP4922& operator=(const MCP4922&) = delete;

    // --- Configuration (takes effect on the next write) ---
    void set_gain(Gain gain);
    void set_buffering(Buffering buffering);

    // --- Writes ---
    // Bits above the twelfth of a code are ignored.
    void write(Channel ch, uint16_t code);

    // Load both input registers, then latch.  Simultaneous only when the
    // driver manages LDAC; see the LDAC note above.
    void write_dual(uint16_t code_a, uint16_t code_b);

    // Software shutdown of one channel (SHDN = 0): its amplifier is turned
    // off and the output is tied to 500 kOhm.  Any later write to that
    // channel brings it back, settling in under 10 us.
    void shutdown(Channel ch);

    // The 16-bit command a code produces under the current gain and
    // buffering settings.
    uint16_t format_command(Channel ch, uint16_t code) const;

private:
    void send(uint16_t cmd);
    void latch();

    Config m_cfg;
};

}  // namespace drivers
