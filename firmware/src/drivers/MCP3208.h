#pragma once

#include <cstdint>
#include "pico/stdlib.h"
#include "hardware/spi.h"

// Driver for the MCP3208 8-channel 12-bit SAR ADC (DS21298E).
//
// One conversion is a 24-clock full-duplex exchange with CS held low:
// five leading zeros, a start bit, SGL/DIFF and the three channel select
// bits go out on DIN, while the device returns a null bit followed by the
// twelve result bits, MSB first.  Splitting the frame into three bytes
// this way lands the result in the low four bits of the second byte plus
// all of the third (Section 6.1, Figure 6-1).
//
// Reads block for 24 clocks -- about 12 us at 2 MHz.
//
// Sampling starts on the fourth rising clock after the start bit, and all
// twelve bits must be clocked out within 1.2 ms of it or the sample
// capacitor droops, hence the lower bound on the clock (Section 6.2).
//
// The driver owns the SPI instance: it sets 8-bit frames and the baud
// rate in the constructor and never changes them.  Sharing one instance
// with the MCP4922 does not work as written -- that driver wants 16-bit
// frames at 20 MHz, and neither reapplies its settings per transfer.
//
// CS idles high, which is also the device's standby state (500 nA), and
// it has to go high between conversions.

namespace drivers {

class MCP3208 {
public:
    // Single-ended inputs, valued as the D2:D0 select bits (Table 5-2).
    // Each is measured against AGND.
    enum class Channel : uint8_t {
        CH0 = 0, CH1 = 1, CH2 = 2, CH3 = 3,
        CH4 = 4, CH5 = 5, CH6 = 6, CH7 = 7,
    };

    // Pseudo-differential pairs, same encoding; the channel named first
    // is IN+.  IN- has to stay within +/-100 mV of VSS.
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

    // fCLK max is 2 MHz at VDD = 5V; halve this for a 2.7V supply.
    static constexpr uint32_t kMaxBaudrate = 2000000;
    // Below this the sample capacitor droops during the conversion.
    static constexpr uint32_t kMinBaudrate = 10000;
    static constexpr uint16_t kMaxCode     = 4095;

    explicit MCP3208(const Config& cfg);

    MCP3208(const MCP3208&) = delete;
    MCP3208& operator=(const MCP3208&) = delete;

    // Both return straight binary, 0..kMaxCode: code = 4096 * VIN / VREF.
    uint16_t read(Channel ch);
    uint16_t read_diff(DiffPair pair);

private:
    uint16_t convert(bool single_ended, uint8_t select);

    Config m_cfg;
};

}  // namespace drivers
