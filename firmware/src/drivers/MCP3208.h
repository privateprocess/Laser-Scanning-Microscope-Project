#pragma once

#include <cstdint>
#include "pico/stdlib.h"
#include "hardware/spi.h"

// MCP3208 8-channel 12-bit SAR ADC (datasheet DS21298E, in resources/).
//
// One conversion is a 24-clock exchange with CS held low: start bit, mode and
// channel go out; a null bit and 12 result bits come back (Figure 6-1). The
// clock must stay within 10 kHz..2 MHz (2 MHz at VDD = 5 V, ~1 MHz at 2.7 V),
// or the sample capacitor droops before the last bit is read.
//
// The driver configures its SPI instance once (8-bit frames), so it cannot
// share that instance with the MCP4922 (16-bit frames).

namespace drivers {

class MCP3208 {
public:
    // Single-ended inputs, valued as the D2:D0 select bits (Table 5-2).
    enum class Channel : uint8_t {
        CH0 = 0, CH1 = 1, CH2 = 2, CH3 = 3,
        CH4 = 4, CH5 = 5, CH6 = 6, CH7 = 7,
    };

    // Pseudo-differential pairs; the first channel is IN+ (IN- within
    // +/-100 mV of VSS).
    enum class DiffPair : uint8_t {
        CH0_CH1 = 0, CH1_CH0 = 1,
        CH2_CH3 = 2, CH3_CH2 = 3,
        CH4_CH5 = 4, CH5_CH4 = 5,
        CH6_CH7 = 6, CH7_CH6 = 7,
    };

    struct Config {
        spi_inst_t* spi;      // SPI instance (e.g. spi0)
        uint pin_sck;         // CLK
        uint pin_mosi;        // DIN on the ADC
        uint pin_miso;        // DOUT on the ADC
        uint pin_cs;          // CS/SHDN, manual GPIO, active low
        uint32_t baudrate;    // clamped to kMinBaudrate..kMaxBaudrate
    };

    static constexpr uint32_t kMaxBaudrate = 2000000;  // at VDD = 5 V
    static constexpr uint32_t kMinBaudrate = 10000;
    static constexpr uint16_t kMaxCode     = 4095;

    explicit MCP3208(const Config& cfg);

    MCP3208(const MCP3208&) = delete;
    MCP3208& operator=(const MCP3208&) = delete;

    // Blocking; returns 0..kMaxCode = 4096 * VIN / VREF.
    uint16_t read(Channel ch);
    uint16_t read_diff(DiffPair pair);

private:
    uint16_t convert(bool single_ended, uint8_t select);

    Config m_cfg;
};

}  // namespace drivers
