#ifndef IMU_BMI088_H
#define IMU_BMI088_H

#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"

#define BMI088_ACCEL_ADDR   0x18
#define BMI088_GYRO_ADDR    0x68

typedef struct {
    float x;
    float y;
    float z;
} Giatoc_t;

typedef struct {
    float x;
    float y;
    float z;
} Vantocgoc_t;

/**
 * @brief Khởi tạo I2C và cấu hình hoạt động cho BMI088 (Accel: ±6g, Gyro: ±2000 dps, ODR: 100Hz)
 * @param i2c_inst Khối I2C phần cứng (i2c0 hoặc i2c1)
 * @param sda_pin Chân GPIO cho đường SDA
 * @param scl_pin Chân GPIO cho đường SCL
 * @param accel_i2c_addr Địa chỉ I2C của Accelerometer (mặc định 0x18 khi AD0 nối GND)
 * @param gyro_i2c_addr Địa chỉ I2C của Gyroscope (mặc định 0x68 khi AD0 nối GND)
 * @return true nếu khởi tạo và cấu hình thành công
 */
bool i2c_imu_prepare(i2c_inst_t *i2c_inst, uint8_t sda_pin, uint8_t scl_pin, uint8_t accel_i2c_addr, uint8_t gyro_i2c_addr);

/**
 * @brief Đọc giá trị gia tốc 3 trục (đơn vị: g)
 * @return Giatoc_t chứa dữ liệu x, y, z (trả về NAN nếu có lỗi đọc I2C)
 */
Giatoc_t imu_read_accel_all(void);

/**
 * @brief Đọc giá trị vận tốc góc 3 trục (đơn vị: độ/giây - dps)
 * @return Vantocgoc_t chứa dữ liệu x, y, z (trả về NAN nếu có lỗi đọc I2C)
 */
Vantocgoc_t imu_read_gyro_all(void);

#endif // IMU_BMI088_H