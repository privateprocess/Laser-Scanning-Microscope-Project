#include "MCP4922.h"

#include <cassert>
#include "hardware/gpio.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include <cstdint>

MCP4922* MCP4922::s_instance = nullptr;

MCP4922::MCP4922(const Config& cfg)
    : m_cfg(cfg)
    , m_dma_ch(-1)
    , m_dma_word(0)
    , m_busy(false)
    , m_streaming(false)
    , m_stream_buf(nullptr)
    , m_stream_len(0)
    , m_stream_pos(0)
    , m_stream_loop(false)
    , m_stream_ldac_period(1)
    , m_stream_ldac_cnt(0)
    , m_timer{}
{
    assert(s_instance == nullptr);
    s_instance = this;

    // Clamp to MCP4922 maximum SPI clock
    uint32_t baud = m_cfg.baudrate;
    if (baud > 20000000) baud = 20000000;

    // SPI: 16-bit frames, Mode 0,0 (CPOL=0, CPHA=0), MSB first
    spi_init(m_cfg.spi, baud);
    spi_set_format(m_cfg.spi, 16, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);

    gpio_set_function(m_cfg.pin_sck,  GPIO_FUNC_SPI);
    gpio_set_function(m_cfg.pin_mosi, GPIO_FUNC_SPI);

    gpio_init(m_cfg.pin_cs);
    gpio_set_dir(m_cfg.pin_cs, GPIO_OUT);
    gpio_put(m_cfg.pin_cs, 1);

    if (m_cfg.pin_ldac >= 0) {
        gpio_init((uint)m_cfg.pin_ldac);
        gpio_set_dir((uint)m_cfg.pin_ldac, GPIO_OUT);
        gpio_put((uint)m_cfg.pin_ldac, 1);
    }

    // DMA: single 16-bit transfer to SPI TX, paced by TX DREQ
    m_dma_ch = dma_claim_unused_channel(true);

    dma_channel_config c = dma_channel_get_default_config(m_dma_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_dreq(&c, spi_get_dreq(m_cfg.spi, true));
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, false);

    dma_channel_configure(
        m_dma_ch, &c,
        &spi_get_hw(m_cfg.spi)->dr,   // write: SPI data register
        &m_dma_word,                   // read:  local word buffer
        1,                             // one 16-bit transfer per trigger
        false                          // don't start yet
    );

    dma_channel_set_irq0_enabled(m_dma_ch, true);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_isr);
    irq_set_enabled(DMA_IRQ_0, true);
}

MCP4922::~MCP4922() {
    stop_stream();
    while (m_busy) tight_loop_contents();

    dma_channel_set_irq0_enabled(m_dma_ch, false);
    irq_remove_handler(DMA_IRQ_0, dma_isr);
    dma_channel_unclaim(m_dma_ch);
    spi_deinit(m_cfg.spi);

    s_instance = nullptr;
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

void MCP4922::set_gain(Gain gain)        { m_cfg.gain = gain; }
void MCP4922::set_buffering(Buffering b) { m_cfg.buffering = b; }

// ---------------------------------------------------------------------------
// Command formatting
// ---------------------------------------------------------------------------

uint16_t MCP4922::format_command(Channel ch, uint16_t data_12bit) const {
    // Bit 15:   A/B channel select
    // Bit 14:   BUF (buffered VREF)
    // Bit 13:   GA  (gain: 1=1x, 0=2x)
    // Bit 12:   SHDN (1=active, 0=shutdown)
    // Bits 11-0: 12-bit data
    uint16_t cmd = data_12bit & 0x0FFF;
    cmd |= static_cast<uint16_t>(ch)              << 15;
    cmd |= static_cast<uint16_t>(m_cfg.buffering) << 14;
    cmd |= static_cast<uint16_t>(m_cfg.gain)      << 13;
    cmd |= 1u << 12;  // SHDN = active
    return cmd;
}

void MCP4922::format_buffer(uint16_t* buf, size_t count, Channel ch) const {
    for (size_t i = 0; i < count; i++)
        buf[i] = format_command(ch, buf[i]);
}

void MCP4922::format_dual_buffer(uint16_t* out,
                                  const uint16_t* data_a,
                                  const uint16_t* data_b,
                                  size_t count) const {
    for (size_t i = 0; i < count; i++) {
        out[2 * i]     = format_command(Channel::A, data_a[i]);
        out[2 * i + 1] = format_command(Channel::B, data_b[i]);
    }
}

// ---------------------------------------------------------------------------
// GPIO helpers
// ---------------------------------------------------------------------------

void MCP4922::cs_low()  { gpio_put(m_cfg.pin_cs, 0); }
void MCP4922::cs_high() { gpio_put(m_cfg.pin_cs, 1); }

void MCP4922::ldac_pulse() {
    if (m_cfg.pin_ldac < 0) return;
    gpio_put((uint)m_cfg.pin_ldac, 0);
    // Minimum LDAC pulse width: 100 ns (datasheet Table 1-1).
    // At 125 MHz each NOP is 8 ns; gpio_put adds a few more cycles.
    // 15 NOPs ~ 120 ns of padding → total low time well above 100 ns.
    __asm volatile(
        "nop \n nop \n nop \n nop \n nop \n"
        "nop \n nop \n nop \n nop \n nop \n"
        "nop \n nop \n nop \n nop \n nop"
    );
    gpio_put((uint)m_cfg.pin_ldac, 1);
}

// ---------------------------------------------------------------------------
// Blocking writes
// ---------------------------------------------------------------------------

void MCP4922::write(Channel ch, uint16_t data_12bit) {
    assert(!m_streaming);
    wait();

    uint16_t cmd = format_command(ch, data_12bit);
    cs_low();
    spi_write16_blocking(m_cfg.spi, &cmd, 1);
    cs_high();
    ldac_pulse();
}

void MCP4922::write_dual(uint16_t data_a, uint16_t data_b) {
    assert(!m_streaming);
    wait();

    uint16_t cmd_a = format_command(Channel::A, data_a);
    uint16_t cmd_b = format_command(Channel::B, data_b);

    cs_low();
    spi_write16_blocking(m_cfg.spi, &cmd_a, 1);
    cs_high();

    cs_low();
    spi_write16_blocking(m_cfg.spi, &cmd_b, 1);
    cs_high();

    // Both input registers are loaded; pulse LDAC to update both
    // output registers simultaneously.
    ldac_pulse();
}

// ---------------------------------------------------------------------------
// Non-blocking DMA write
// ---------------------------------------------------------------------------

void MCP4922::write_dma(Channel ch, uint16_t data_12bit) {
    assert(!m_streaming);
    wait();

    m_dma_word = format_command(ch, data_12bit);
    m_busy = true;
    cs_low();
    dma_channel_transfer_from_buffer_now(
        m_dma_ch, (const volatile void*)&m_dma_word, 1);
}

bool MCP4922::is_busy() const { return m_busy; }

void MCP4922::wait() const {
    while (m_busy) tight_loop_contents();
}

// ---------------------------------------------------------------------------
// DMA completion ISR
// ---------------------------------------------------------------------------

void MCP4922::dma_isr() {
    MCP4922* self = s_instance;
    if (!self) return;
    if (!(dma_hw->ints0 & (1u << self->m_dma_ch))) return;

    dma_hw->ints0 = 1u << self->m_dma_ch;

    // DMA has written to the SPI TX FIFO; wait for SPI to finish
    // clocking out the 16 bits before raising CS.
    while (spi_get_hw(self->m_cfg.spi)->sr & SPI_SSPSR_BSY_BITS)
        tight_loop_contents();

    self->cs_high();

    // MCP4922 is write-only — discard any received data so the
    // RX FIFO doesn't fill up over many transfers.
    while (spi_get_hw(self->m_cfg.spi)->sr & SPI_SSPSR_RNE_BITS)
        (void)spi_get_hw(self->m_cfg.spi)->dr;

    // LDAC: for streaming, pulse every ldac_period samples.
    // For non-streaming DMA writes, pulse immediately.
    if (self->m_streaming) {
        if (self->m_cfg.pin_ldac >= 0 && self->m_stream_ldac_period > 0) {
            self->m_stream_ldac_cnt++;
            if (self->m_stream_ldac_cnt >= self->m_stream_ldac_period) {
                self->ldac_pulse();
                self->m_stream_ldac_cnt = 0;
            }
        }
    } else {
        self->ldac_pulse();
    }

    self->m_busy = false;
}

// ---------------------------------------------------------------------------
// Streaming
// ---------------------------------------------------------------------------

bool MCP4922::stream_timer_cb(struct repeating_timer* t) {
    (void)t;
    MCP4922* self = s_instance;
    if (!self || !self->m_streaming) return false;

    // Previous transfer still in flight — skip this tick.
    // This should not happen under normal conditions (SPI transfer
    // completes in < 1 us, timer period is typically >= 10 us).
    if (self->m_busy) return true;

    // End-of-buffer check
    if (self->m_stream_pos >= self->m_stream_len) {
        if (self->m_stream_loop) {
            self->m_stream_pos = 0;
        } else {
            self->m_streaming = false;
            return false;
        }
    }

    self->m_dma_word = self->m_stream_buf[self->m_stream_pos++];
    self->m_busy = true;

    self->cs_low();
    dma_channel_transfer_from_buffer_now(
        self->m_dma_ch, (const volatile void*)&self->m_dma_word, 1);

    return true;
}

void MCP4922::start_stream(const uint16_t* buf, size_t count,
                           uint32_t sample_rate_hz, bool loop,
                           uint ldac_period) {
    stop_stream();
    wait();

    m_stream_buf         = buf;
    m_stream_len         = count;
    m_stream_pos         = 0;
    m_stream_loop        = loop;
    m_stream_ldac_period = ldac_period;
    m_stream_ldac_cnt    = 0;
    m_streaming          = true;

    // Negative interval → exact period (SDK compensates for callback time)
    int64_t period_us = -(int64_t)(1000000 / sample_rate_hz);
    add_repeating_timer_us(period_us, stream_timer_cb, nullptr, &m_timer);
}

void MCP4922::stop_stream() {
    if (!m_streaming) return;
    m_streaming = false;
    cancel_repeating_timer(&m_timer);
    while (m_busy) tight_loop_contents();
}

bool MCP4922::is_streaming() const { return m_streaming; }

// ---------------------------------------------------------------------------
// Shutdown
// ---------------------------------------------------------------------------

void MCP4922::shutdown(Channel ch) {
    assert(!m_streaming);
    wait();

    // SHDN bit = 0 → channel enters shutdown (500k output impedance)
    uint16_t cmd = static_cast<uint16_t>(ch) << 15;
    cs_low();
    spi_write16_blocking(m_cfg.spi, &cmd, 1);
    cs_high();
}
