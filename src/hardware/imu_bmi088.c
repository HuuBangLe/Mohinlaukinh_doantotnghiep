#include "imu_bmi088.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "pico/stdlib.h"
#include "hardware/i2c.h"

#include "bmi08x.h"
#include "bmi08_defs.h"

static struct bmi08_dev bmi088 = {0};

#define BAUDRATE_I2C_KHZ    100

static i2c_inst_t *imu_i2c = NULL;
static uint8_t accel_addr = 0;
static uint8_t gyro_addr = 0;
static bool initialized = false;

static BMI08_INTF_RET_TYPE imu_read(uint8_t reg, uint8_t *data, uint32_t len, void *userdata) {
    if (userdata == NULL || data == NULL || len == 0 || imu_i2c == NULL) {
        return PICO_ERROR_GENERIC;
    }

    uint8_t dev_addr = *(uint8_t *)userdata;
    absolute_time_t timeout = make_timeout_time_us(30000);

    // Ghi địa chỉ thanh ghi cần đọc
    int ret = i2c_write_blocking_until(imu_i2c, dev_addr, &reg, 1, true, timeout);
    if (ret != 1) {
        return PICO_ERROR_GENERIC;
    }

    // Đọc dữ liệu thực tế và so sánh với đúng số byte yêu cầu
    ret = i2c_read_blocking_until(imu_i2c, dev_addr, data, (size_t)len, false, timeout);
    if (ret != (int)len) {
        return PICO_ERROR_GENERIC;
    }

    return BMI08_INTF_RET_SUCCESS;
}

static BMI08_INTF_RET_TYPE imu_write(uint8_t reg, const uint8_t *data, uint32_t len, void *userdata) {
    if (userdata == NULL || (data == NULL && len > 0) || imu_i2c == NULL) {
        return PICO_ERROR_GENERIC;
    }

    uint8_t dev_addr = *(uint8_t *)userdata;
    uint8_t buffer[len + 1];
    buffer[0] = reg;
    for (uint32_t i = 0; i < len; i++) {
        buffer[i + 1] = data[i];
    }

    absolute_time_t timeout = make_timeout_time_us(30000);
    int ret = i2c_write_blocking_until(imu_i2c, dev_addr, buffer, len + 1, false, timeout);
    if (ret != (int)(len + 1)) {
        return PICO_ERROR_GENERIC;
    }

    // Thời gian trễ bắt buộc khi can thiệp vào thanh ghi nguồn của Accelerometer
    if (dev_addr == accel_addr && (reg == 0x7C || reg == 0x7D)) {
        sleep_ms(10);
    }

    return BMI08_INTF_RET_SUCCESS;
}

static void imu_delay(uint32_t period_us, void *userdata) {
    (void)userdata;
    sleep_us(period_us);
}

bool i2c_imu_prepare(i2c_inst_t *i2c_inst, uint8_t sda_pin, uint8_t scl_pin, uint8_t accel_i2c_addr, uint8_t gyro_i2c_addr) {
    if (initialized || i2c_inst == NULL) return false;

    imu_i2c = i2c_inst;
    accel_addr = accel_i2c_addr;
    gyro_addr = gyro_i2c_addr;

    // 1. Cấu hình phần cứng I2C
    i2c_init(imu_i2c, BAUDRATE_I2C_KHZ * 1000);
    gpio_set_function(sda_pin, GPIO_FUNC_I2C);
    gpio_set_function(scl_pin, GPIO_FUNC_I2C);
    gpio_pull_up(sda_pin);
    gpio_pull_up(scl_pin);

    // 2. Đánh thức Accelerometer trước để sẵn sàng nhận lệnh
    uint8_t wake_cmd[2] = {0x7D, 0x04}; // ACC_PWR_CTRL = Active (0x04)
    i2c_write_blocking(imu_i2c, accel_addr, wake_cmd, 2, false);
    sleep_ms(50); // Chờ 50ms cho mạch đo ổn định

    // 3. Khởi tạo cấu trúc dữ liệu cho thư viện Bosch
    bmi088 = (struct bmi08_dev){0};
    bmi088.intf = BMI08_I2C_INTF;
    bmi088.variant = BMI088_VARIANT;
    bmi088.intf_ptr_accel = &accel_addr;
    bmi088.intf_ptr_gyro = &gyro_addr;
    bmi088.read = imu_read;
    bmi088.write = imu_write;
    bmi088.delay_us = imu_delay;
    bmi088.read_write_len = 32;

    if (bmi08xa_init(&bmi088) != BMI08_OK) {
        goto fail;
    }

    if (bmi08g_init(&bmi088) != BMI08_OK) {
        goto fail;
    }

    // 4. Cấu hình chế độ nguồn
    bmi088.accel_cfg.power = BMI08_ACCEL_PM_ACTIVE;
    if (bmi08a_set_power_mode(&bmi088) != BMI08_OK) {
        goto fail;
    }
    sleep_ms(20);

    bmi088.gyro_cfg.power = BMI08_GYRO_PM_NORMAL;
    if (bmi08g_set_power_mode(&bmi088) != BMI08_OK) {
        goto fail;
    }
    sleep_ms(20);

    // 5. Cấu hình dải đo và tần số lấy mẫu (ODR)
    bmi088.accel_cfg.odr = BMI08_ACCEL_ODR_100_HZ;
    bmi088.accel_cfg.bw = BMI08_ACCEL_BW_NORMAL;
    bmi088.accel_cfg.range = BMI088_ACCEL_RANGE_6G;

    bmi088.gyro_cfg.odr = BMI08_GYRO_BW_12_ODR_100_HZ;
    bmi088.gyro_cfg.bw = BMI08_GYRO_BW_12_ODR_100_HZ;
    bmi088.gyro_cfg.range = BMI08_GYRO_RANGE_2000_DPS;

    if (bmi08xa_set_meas_conf(&bmi088) != BMI08_OK) goto fail;
    if (bmi08g_set_meas_conf(&bmi088) != BMI08_OK) goto fail;

    sleep_ms(30);
    initialized = true;
    return true;

fail:
    initialized = false;
    i2c_deinit(imu_i2c);
    imu_i2c = NULL;
    bmi088 = (struct bmi08_dev){0};
    return false;
}

Giatoc_t imu_read_accel_all(void) {
    if (!initialized) return (Giatoc_t){NAN, NAN, NAN};

    struct bmi08_sensor_data data = {0};
    if (bmi08a_get_data(&data, &bmi088) != BMI08_OK) {
        return (Giatoc_t){NAN, NAN, NAN};
    }

    // Thang đo ±6g: 1g = 32768 / 6 = 5461 LSB/g
    Giatoc_t accel;
    accel.x = ((float)data.x * 6.0f) / 32768.0f;
    accel.y = ((float)data.y * 6.0f) / 32768.0f;
    accel.z = ((float)data.z * 6.0f) / 32768.0f;
    return accel;
}

Vantocgoc_t imu_read_gyro_all(void) {
    if (!initialized) return (Vantocgoc_t){NAN, NAN, NAN};

    struct bmi08_sensor_data data = {0};
    if (bmi08g_get_data(&data, &bmi088) != BMI08_OK) {
        return (Vantocgoc_t){NAN, NAN, NAN};
    }

    // Thang đo ±2000 dps: độ nhạy 16.384 LSB / (deg/s)
    Vantocgoc_t gyro;
    gyro.x = (float)data.x / 16.384f;
    gyro.y = (float)data.y / 16.384f;
    gyro.z = (float)data.z / 16.384f;
    return gyro;
}