#ifndef PRESSURE_SENSOR_H
#define PRESSURE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"

// Địa chỉ I2C 7-bit cố định của MS5837
#define MS5837_I2C_ADDR         0x76

// Cấu hình độ phân giải
typedef enum {
    MS5837_OSR_256  = 0x00,
    MS5837_OSR_512  = 0x02,
    MS5837_OSR_1024 = 0x04,
    MS5837_OSR_2048 = 0x06,
    MS5837_OSR_4096 = 0x08,
    MS5837_OSR_8192 = 0x0A
} ms5837_osr_t;

// Hàm này khởi tạo cảm biến ms5837
bool ms5837_init(i2c_inst_t *i2c_inst, uint sda_pin, uint scl_pin, ms5837_osr_t osr);
/*địa chỉ i2c và độ phân giải cho cảm biến*/

// Hàm này ghi đọc và tính toán giá trị áp suất, nhiệt độ
bool ms5837_update(void);

// Hàm này lấy giá trị áp suất khí quyển 
float ms5837_get_pressure_mbar(void);

// Hàm này lấy giá trị nhiệt độ
float ms5837_get_temperature_c(void);

void ms5837_deinit(void);

#endif