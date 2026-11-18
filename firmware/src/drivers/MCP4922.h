#pragma once

#include <cstdint>
#include "pico/stdlib.h"
#include "hardware/spi.h"

// MCP4922 dual 12-bit voltage-output DAC (datasheet DS22250A, in resources/).
//
// Each write is one 16-bit command (A/B, BUF, GA, SHDN + 12 data bits), SPI
// mode 0,0, with CS low for all 16 clocks; the device is write-only.
//
// LDAC: with pin_ldac >= 0 the driver holds LDAC high and pulses it after
// writing, so write_dual() updates both outputs at the same instant. With
// pin_ldac = -1, LDAC must be tied low and each output updates on its own CS
// rising edge (~1 us apart).
//
// The driver configures its SPI instance once (16-bit frames). Outputs are
// high impedance after power-on until the first write.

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

    // Take effect on the next write.
    void set_gain(Gain gain);
    void set_buffering(Buffering buffering);

    // Writes block for ~1 us at 20 MHz; the output settles ~4.5 us later.
    // Code bits above bit 11 are ignored.
    void write(Channel ch, uint16_t code);
    void write_dual(uint16_t code_a, uint16_t code_b);  // see the LDAC note above

    // Turn one output off (high impedance, 500 kOhm to ground) until its next write.
    void shutdown(Channel ch);

    uint16_t format_command(Channel ch, uint16_t code) const;

private:
    void send(uint16_t cmd);
    void latch();

    Config m_cfg;
};

}  // namespace drivers
