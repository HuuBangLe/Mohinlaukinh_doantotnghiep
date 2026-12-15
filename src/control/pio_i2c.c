#include "pio_i2c.h"
#include "i2c.pio.h"
#include "pico/stdlib.h"

enum {
    I2C_SC0_SD0 = 0,
    I2C_SC0_SD1,
    I2C_SC1_SD0,
    I2C_SC1_SD1
};

static const uint16_t set_scl_sda_instructions[] = {
    0xf780, // 0: set pindirs, 0 side 0 [7] -> SCL=0, SDA=0
    0xf781, // 1: set pindirs, 1 side 0 [7] -> SCL=0, SDA=1
    0xff80, // 2: set pindirs, 0 side 1 [7] -> SCL=1, SDA=0
    0xff81  // 3: set pindirs, 1 side 1 [7] -> SCL=1, SDA=1
};

static bool pio_i2c_check_error(PIO pio, uint sm) {
    return pio_interrupt_get(pio, sm);
}

static void pio_i2c_resume_after_error(PIO pio, uint sm) {
    pio_sm_drain_tx_fifo(pio, sm);
    pio_sm_exec(pio, sm, (pio->sm[sm].execctrl & PIO_SM0_EXECCTRL_WRAP_BOTTOM_BITS) >> PIO_SM0_EXECCTRL_WRAP_BOTTOM_LSB);
    pio_interrupt_clear(pio, sm);
}

static bool pio_i2c_put_or_err(PIO pio, uint sm, uint16_t data) {
    absolute_time_t timeout = make_timeout_time_ms(5);
    while (pio_sm_is_tx_fifo_full(pio, sm)) {
        if (pio_i2c_check_error(pio, sm) || time_reached(timeout)) return false;
    }
    if (pio_i2c_check_error(pio, sm)) return false;
    *(io_rw_16 *)&pio->txf[sm] = data;
    return true;
}

static void pio_i2c_start(PIO pio, uint sm) {
    pio_i2c_put_or_err(pio, sm, 1u << 10);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC1_SD0]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC0_SD0]);
}

static void pio_i2c_stop(PIO pio, uint sm) {
    pio_i2c_put_or_err(pio, sm, 2u << 10);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC0_SD0]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC1_SD0]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC1_SD1]);
}

static void pio_i2c_repstart(PIO pio, uint sm) {
    pio_i2c_put_or_err(pio, sm, 3u << 10); // Thực thi 4 lệnh (X = 3)
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC0_SD1]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC1_SD1]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC1_SD0]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_instructions[I2C_SC0_SD0]);
}

static bool pio_i2c_wait_idle(PIO pio, uint sm) {
    absolute_time_t timeout = make_timeout_time_ms(5);
    pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);
    while (!(pio->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm)))) {
        if (pio_i2c_check_error(pio, sm) || time_reached(timeout)) return false;
    }
    return true;
}

void pio_i2c_init(PIO pio, uint sm, uint pin_sda, uint pin_scl) {
    uint offset = pio_add_program(pio, &i2c_program);
    i2c_program_init(pio, sm, offset, pin_sda, pin_scl);
}

int pio_i2c_write_blocking(PIO pio, uint sm, uint8_t addr, const uint8_t *txbuf, uint len, bool nostop) {
    int err = 0;
    pio_i2c_start(pio, sm);
    pio_i2c_put_or_err(pio, sm, (addr << 2) | 1u);

    for (uint i = 0; i < len; i++) {
        pio_i2c_put_or_err(pio, sm, (txbuf[i] << 1) | 1u);
    }
    if (!nostop) {
        pio_i2c_stop(pio, sm);
    }

    if (!pio_i2c_wait_idle(pio, sm) || pio_i2c_check_error(pio, sm)) {
        err = -1;
        pio_i2c_resume_after_error(pio, sm);
        pio_i2c_stop(pio, sm);
        pio_i2c_wait_idle(pio, sm);
    }
    return err ? err : (int)len;
}

int pio_i2c_read_blocking_ex(PIO pio, uint sm, uint8_t addr, uint8_t *rxbuf, uint len, bool nostop, bool is_repstart) {
    int err = 0;
    if (is_repstart) {
        pio_i2c_repstart(pio, sm);
    } else {
        pio_i2c_start(pio, sm);
    }
    pio_i2c_put_or_err(pio, sm, (addr << 2) | 3u); // Địa chỉ + Read (1) + Check ACK (1)

    for (uint i = 0; i < len; i++) {
        bool last = (i == len - 1);
        uint16_t word = (0xFFu << 1);
        if (last) {
            word |= (1u << 9) | 1u;   // final (bit 9) + NACK (bit 0)
        }
        pio_i2c_put_or_err(pio, sm, word);
    }
    
    if (!nostop) {
        pio_i2c_stop(pio, sm);
    }

    absolute_time_t timeout = make_timeout_time_ms(15);
    for (uint i = 0; i < len; i++) {
        while (pio_sm_is_rx_fifo_empty(pio, sm)) {
            if (pio_i2c_check_error(pio, sm) || time_reached(timeout)) {
                err = -1;
                break;
            }
        }
        if (err) break;
        rxbuf[i] = (uint8_t)pio_sm_get(pio, sm);
    }

    if (!pio_i2c_wait_idle(pio, sm) || err || pio_i2c_check_error(pio, sm)) {
        err = -1;
        pio_i2c_resume_after_error(pio, sm);
        pio_i2c_stop(pio, sm);
        pio_i2c_wait_idle(pio, sm);
    }
    return err ? err : (int)len;
}

int pio_i2c_read_blocking(PIO pio, uint sm, uint8_t addr, uint8_t *rxbuf, uint len, bool nostop) {
    return pio_i2c_read_blocking_ex(pio, sm, addr, rxbuf, len, nostop, false);
}