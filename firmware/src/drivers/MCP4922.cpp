#include "MCP4922.h"

#include <cstdint>
#include "hardware/gpio.h"

namespace drivers {

MCP4922::MCP4922(const Config& cfg)
    : m_cfg(cfg)
{
    if (m_cfg.baudrate > kMaxBaudrate) {
        m_cfg.baudrate = kMaxBaudrate;
    }

    // 16-bit frames, mode 0,0, MSB first (Section 5.1).
    spi_init(m_cfg.spi, m_cfg.baudrate);
    spi_set_format(m_cfg.spi, 16, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);

    gpio_set_function(m_cfg.pin_sck,  GPIO_FUNC_SPI);
    gpio_set_function(m_cfg.pin_mosi, GPIO_FUNC_SPI);

    // CS is a plain GPIO rather than the SPI block's own: the DAC latches
    // on the CS rising edge, and hardware CS does not guarantee one
    // between back-to-back frames.
    gpio_init(m_cfg.pin_cs);
    gpio_set_dir(m_cfg.pin_cs, GPIO_OUT);
    gpio_put(m_cfg.pin_cs, 1);

    if (m_cfg.pin_ldac >= 0) {
        gpio_init((uint)m_cfg.pin_ldac);
        gpio_set_dir((uint)m_cfg.pin_ldac, GPIO_OUT);
        gpio_put((uint)m_cfg.pin_ldac, 1);
    }
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

void MCP4922::set_gain(Gain gain)             { m_cfg.gain = gain; }
void MCP4922::set_buffering(Buffering buffering) { m_cfg.buffering = buffering; }

uint16_t MCP4922::format_command(Channel ch, uint16_t code) const {
    // bit 15:    A/B  channel select
    // bit 14:    BUF  buffered VREF
    // bit 13:    GA   gain (1 = 1x, 0 = 2x)
    // bit 12:    SHDN (1 = active)
    // bits 11-0: D11:D0
    uint16_t cmd = code & 0x0FFF;
    cmd |= static_cast<uint16_t>(ch)              << 15;
    cmd |= static_cast<uint16_t>(m_cfg.buffering) << 14;
    cmd |= static_cast<uint16_t>(m_cfg.gain)      << 13;
    cmd |= 1u << 12;
    return cmd;
}

// ---------------------------------------------------------------------------
// Transfers
// ---------------------------------------------------------------------------

void MCP4922::send(uint16_t cmd) {
    gpio_put(m_cfg.pin_cs, 0);
    spi_write16_blocking(m_cfg.spi, &cmd, 1);
    // spi_write16_blocking returns once the frame has been received back,
    // but SCK may still be settling; CS must not rise before it does
    // (tCHS = 15 ns).
    while (spi_is_busy(m_cfg.spi)) {
        tight_loop_contents();
    }
    gpio_put(m_cfg.pin_cs, 1);
}

void MCP4922::latch() {
    if (m_cfg.pin_ldac < 0) {
        return;              // tied low: the CS rising edge already latched
    }
    gpio_put((uint)m_cfg.pin_ldac, 0);
    sleep_us(1);             // tLD (LDAC pulse width) is 100 ns minimum
    gpio_put((uint)m_cfg.pin_ldac, 1);
}

void MCP4922::write(Channel ch, uint16_t code) {
    send(format_command(ch, code));
    latch();
}

void MCP4922::write_dual(uint16_t code_a, uint16_t code_b) {
    send(format_command(Channel::A, code_a));
    send(format_command(Channel::B, code_b));
    // Both input registers are loaded; one LDAC pulse moves both outputs.
    latch();
}

void MCP4922::shutdown(Channel ch) {
    // SHDN = 0; the remaining configuration bits are ignored in shutdown.
    send(static_cast<uint16_t>(ch) << 15);
    latch();
}

}  // namespace drivers
