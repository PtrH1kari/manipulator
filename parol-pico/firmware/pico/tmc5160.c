// TMC5160 register access over a daisy-chained SPI bus.
//
// Each TMC5160 is a 40-bit shift register: [addr | 0x80 for write][data 32 bit, MSB first].
// With 6 chips chained, one transaction shifts 6 x 40 bits. The FIRST datagram sent ends up
// in the LAST chip of the chain (J6), and the first bytes received come from J6 too.
// A read is pipelined: the reply to a read request arrives in the NEXT transaction.
#include <string.h>

#include "../core/hal.h"
#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"
#include "pins.h"

#define DGRAM 5

static void chain_xfer(uint8_t tx[NJ][DGRAM], uint8_t rx[NJ][DGRAM]) {
    uint8_t out[NJ * DGRAM], in[NJ * DGRAM];
    for (int j = 0; j < NJ; j++) memcpy(&out[(NJ - 1 - j) * DGRAM], tx[j], DGRAM);
    gpio_put(PIN_CS, 0);
    busy_wait_us_32(1);
    spi_write_read_blocking(spi0, out, in, sizeof out);
    busy_wait_us_32(1);
    gpio_put(PIN_CS, 1);  // rising CS latches the datagram in every chip
    busy_wait_us_32(1);
    for (int j = 0; j < NJ; j++) memcpy(rx[j], &in[(NJ - 1 - j) * DGRAM], DGRAM);
}

static void fill_nop(uint8_t tx[NJ][DGRAM]) {
    memset(tx, 0, NJ * DGRAM);  // "read GCONF" = harmless no-op for the other chips
}

int hal_tmc_write(int j, uint8_t reg, uint32_t val, uint8_t *status) {
    uint8_t tx[NJ][DGRAM], rx[NJ][DGRAM];
    fill_nop(tx);
    tx[j][0] = reg | 0x80;
    tx[j][1] = val >> 24;
    tx[j][2] = val >> 16;
    tx[j][3] = val >> 8;
    tx[j][4] = val;
    chain_xfer(tx, rx);
    *status = rx[j][0];
    return 0;
}

int hal_tmc_read(int j, uint8_t reg, uint32_t *val) {
    uint8_t tx[NJ][DGRAM], rx[NJ][DGRAM];
    fill_nop(tx);
    tx[j][0] = reg & 0x7F;
    chain_xfer(tx, rx);  // request
    fill_nop(tx);
    tx[j][0] = reg & 0x7F;
    chain_xfer(tx, rx);  // reply comes now
    *val = (uint32_t)rx[j][1] << 24 | (uint32_t)rx[j][2] << 16 | (uint32_t)rx[j][3] << 8 | rx[j][4];
    return 0;
}

void tmc_spi_init(void) {
    spi_init(spi0, TMC_SPI_HZ);
    spi_set_format(spi0, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);  // TMC5160 = SPI mode 3
    gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
    gpio_init(PIN_CS);
    gpio_put(PIN_CS, 1);
    gpio_set_dir(PIN_CS, GPIO_OUT);
}
