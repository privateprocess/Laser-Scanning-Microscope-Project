#include "MCP3208.h"

#include <cstdint>
#include "hardware/gpio.h"

namespace drivers {

MCP3208::MCP3208(const Config& cfg)
    : m_cfg(cfg)
{
    if (m_cfg.baudrate > kMaxBaudrate) {
        m_cfg.baudrate = kMaxBaudrate;
    }
    if (m_cfg.baudrate < kMinBaudrate) {
        m_cfg.baudrate = kMinBaudrate;
    }

    // 8-bit frames, mode 0,0, MSB first: DIN is latched on the rising
    // clock edge and DOUT changes on the falling edge (Section 5.0).
    spi_init(m_cfg.spi, m_cfg.baudrate);
    spi_set_format(m_cfg.spi, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);

    gpio_set_function(m_cfg.pin_sck,  GPIO_FUNC_SPI);
    gpio_set_function(m_cfg.pin_mosi, GPIO_FUNC_SPI);
    gpio_set_function(m_cfg.pin_miso, GPIO_FUNC_SPI);

    // CS is a plain GPIO: it has to stay low for the whole 24-clock
    // conversion and go high in between, which hardware CS would not do.
    // Starting it high also clears the "powered up with CS low" case,
    // where the device needs one high-to-low edge before it will talk.
    gpio_init(m_cfg.pin_cs);
    gpio_set_dir(m_cfg.pin_cs, GPIO_OUT);
    gpio_put(m_cfg.pin_cs, 1);
}

// ---------------------------------------------------------------------------
// Conversions
// ---------------------------------------------------------------------------

uint16_t MCP3208::convert(bool single_ended, uint8_t select) {
    // byte 0: 0 0 0 0 0 START SGL/DIFF D2
    // byte 1: D1 D0 and six don't-care clocks, over which the device
    //         finishes sampling and returns the null bit and B11:B8
    // byte 2: eight more clocks for B7:B0
    uint8_t tx[3] = {
        (uint8_t)(0x04 | (single_ended ? 0x02 : 0x00) | ((select >> 2) & 0x01)),
        (uint8_t)((select & 0x03) << 6),
        0,
    };
    uint8_t rx[3];

    gpio_put(m_cfg.pin_cs, 0);
    spi_write_read_blocking(m_cfg.spi, tx, rx, 3);
    gpio_put(m_cfg.pin_cs, 1);
    sleep_us(1);   // tCSH: CS stays high 500 ns minimum between conversions

    // rx[1] holds three undefined bits, the null bit, then B11:B8.
    return (uint16_t)(((rx[1] & 0x0F) << 8) | rx[2]);
}

uint16_t MCP3208::read(Channel ch) {
    return convert(true, static_cast<uint8_t>(ch));
}

uint16_t MCP3208::read_diff(DiffPair pair) {
    return convert(false, static_cast<uint8_t>(pair));
}

}  // namespace drivers
