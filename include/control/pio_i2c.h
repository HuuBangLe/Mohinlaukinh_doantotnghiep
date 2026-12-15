#ifndef PIO_I2C_H
#define PIO_I2C_H

#include "hardware/pio.h"
#include <stdbool.h>
#include <stdint.h>

void pio_i2c_init(PIO pio, uint sm, uint pin_sda, uint pin_scl);
int pio_i2c_write_blocking(PIO pio, uint sm, uint8_t addr, const uint8_t *txbuf, uint len, bool nostop);
int pio_i2c_read_blocking(PIO pio, uint sm, uint8_t addr, uint8_t *rxbuf, uint len, bool nostop);
int pio_i2c_read_blocking_ex(PIO pio, uint sm, uint8_t addr, uint8_t *rxbuf, uint len, bool nostop, bool is_repstart);
#endif // PIO_I2C_H