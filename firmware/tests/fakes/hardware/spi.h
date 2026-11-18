#pragma once
#include <cstddef>
#include "pico/stdlib.h"
struct spi_inst_t { unsigned bits; uint32_t baud; };
extern spi_inst_t fake_spi[2];
inline spi_inst_t* const spi0 = &fake_spi[0];
inline spi_inst_t* const spi1 = &fake_spi[1];
constexpr int SPI_CPOL_0 = 0, SPI_CPHA_0 = 0, SPI_MSB_FIRST = 0;
uint32_t spi_init(spi_inst_t* spi, uint32_t baud);
uint spi_get_baudrate(const spi_inst_t* spi);
void spi_set_format(spi_inst_t* spi, unsigned bits, int, int, int);
int spi_write16_blocking(spi_inst_t* spi, const uint16_t* values, std::size_t count);
int spi_write_read_blocking(spi_inst_t* spi, const uint8_t* tx, uint8_t* rx, std::size_t count);
bool spi_is_busy(spi_inst_t* spi);
