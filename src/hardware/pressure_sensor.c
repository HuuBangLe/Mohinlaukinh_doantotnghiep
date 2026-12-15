#include "pressure_sensor.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define baurate_i2c_kHz 400
#define MS5837_CMD_RESET        0x1E
#define MS5837_CMD_PROM_READ    0xA0
#define MS5837_CMD_ADC_READ     0x00

// Lệnh cơ sở chuyển đổi ADC (D1: Áp suất, D2: Nhiệt độ)
#define MS5837_CMD_CONVERT_D1   0x40
#define MS5837_CMD_CONVERT_D2   0x50

static ms5837_osr_t current_osr = MS5837_OSR_4096;
static i2c_inst_t *press_i2c = NULL;
static bool initialized = false; // biến xem đã khoier tạo chưa
static uint8_t ms5837_adr = 0; // Địa chỉ thanh ghi của module gia tốc

// Biến lưu kết quả sau khi bù trừ bậc 2
static float g_pressure_mbar = NAN;
static float g_temperature_c = NAN;
// Mảng lưu trữ 8 từ nhớ PROM:

// C[0]: CRC + Factory | C[1]..C[6]: Hệ số hiệu chuẩn | C[7]: Dùng cho CR
static uint16_t C[8] = {0};

// Hàm kiểm tra CRC-4 chuẩn của hãng MS5837
static uint8_t ms5837_crc4(uint16_t n_prom[]) {
    int cnt;
    unsigned int n_rem = 0;
    unsigned char n_bit;

    // Lưu lại từ n_prom[0] gốc và tạm xóa 4-bit CRC đầu để tính toán
    uint16_t n_prom_orig = n_prom[0];
    n_prom[0] = ((n_prom[0]) & 0x0FFF);
    n_prom[7] = 0; // Giá trị bổ sung đặt bằng 0

    for (cnt = 0; cnt < 16; cnt++) {
        if (cnt % 2 == 1) {
            n_rem ^= (unsigned short)((n_prom[cnt >> 1]) & 0x00FF);
        } else {
            n_rem ^= (unsigned short)(n_prom[cnt >> 1] >> 8);
        }

        for (n_bit = 8; n_bit > 0; n_bit--) {
            if (n_rem & (0x8000)) {
                n_rem = (n_rem << 1) ^ 0x3000;
            } else {
                n_rem = (n_rem << 1);
            }
        }
    }

    n_rem = ((n_rem >> 12) & 0x000F);
    n_prom[0] = n_prom_orig; // Phục hồi lại giá trị gốc

    return (uint8_t)(n_rem ^ 0x00);
}
// Lấy thời gian trễ tối đa (ms) cần thiết để ADC chuyển đổi xong theo OSR (Datasheet trang 2)
static uint32_t ms5837_get_conversion_delay_ms(ms5837_osr_t osr) {
    switch (osr) {
        case MS5837_OSR_256:  return 1;  // Tối đa 0.56 ms]
        case MS5837_OSR_512:  return 2;  // Tối đa 1.10 ms
        case MS5837_OSR_1024: return 3;  // Tối đa 2.17 ms
        case MS5837_OSR_2048: return 5;  // Tối đa 4.32 ms
        case MS5837_OSR_4096: return 9;  // Tối đa 8.61 ms
        case MS5837_OSR_8192: return 18; // Tối đa 17.20 ms
        default: return 9;
    }
}

// Hàm gửi lệnh chuyển đổi và đọc giá trị 24-bit từ ADC
static bool ms5837_read_adc(uint8_t cmd, uint32_t *result) {

    // Gửi lệnh kích hoạt ADC chuyển đổi (D1 hoặc D2)
    int ret = i2c_write_blocking(press_i2c, MS5837_I2C_ADDR, &cmd, 1, false);
    if (ret != 1) return false;

    // Chờ phần cứng ADC thực hiện chuyển đổi
    sleep_ms(ms5837_get_conversion_delay_ms(current_osr));

    // Gửi lệnh yêu cầu đọc kết quả ADC (0x00)
    uint8_t read_cmd = MS5837_CMD_ADC_READ;
    ret = i2c_write_blocking(press_i2c, MS5837_I2C_ADDR, &read_cmd, 1, true);
    if (ret != 1) return false;

    // Nhận 3 byte dữ liệu trả về từ cảm biến
    uint8_t buffer[3];
    ret = i2c_read_blocking(press_i2c, MS5837_I2C_ADDR, buffer, 3, false);
    if (ret != 3) return false;

    // Ghép 3 byte
    *result = ((uint32_t)buffer[0] << 16) | ((uint32_t)buffer[1] << 8) | buffer[2];
    return true;
}

bool ms5837_init(i2c_inst_t *i2c_inst, uint sda_pin, uint scl_pin, ms5837_osr_t osr) {

    if (initialized || i2c_inst == NULL) return false;

    press_i2c = i2c_inst;
    current_osr = osr;

    // 1. Cấu hình chân GPIO sang chế độ I2C
    gpio_set_function(sda_pin, GPIO_FUNC_I2C);
    gpio_set_function(scl_pin, GPIO_FUNC_I2C);
    gpio_pull_up(sda_pin);
    gpio_pull_up(scl_pin);

    // tần số i2c
    i2c_init(press_i2c, baurate_i2c_kHz * 1000);

    // Gửi lệnh Reset để nạp dữ liệu PROM vào thanh ghi nội bộ của cảm biến
    uint8_t reset_cmd = MS5837_CMD_RESET;
    int ret = i2c_write_blocking(press_i2c, MS5837_I2C_ADDR, &reset_cmd, 1, false);
    /*Hàm ghi i2c chờ chặn nghĩa là khi làm xong nhiệm vụ nó mới đi tới câu lệnh tiếp theo dc*/
    if (ret != 1) {
        // Cảm biến không phản hồi xung ACK
        printf("[MS5837] Khong the gui lenh RESET den cam bien MS5837\r\n");
        return false;
    }

    sleep_ms(10); // Datasheet khuyến nghị

    //Đọc 7 từ nhớ PROM (Từ địa chỉ 0 đến 6, mỗi từ 16-bit MSB-first)
    for (uint8_t i = 0; i < 7; i++) {

        uint8_t prom_cmd = MS5837_CMD_PROM_READ + (i << 1);
        /*CRC + Factory, C1-C6 tương, hs C7 đương 0xA0 -> 0xAE, các bit cố định là 1 0 1 0 Ad2 Ad1 Ad0 0
        3 bit Ad2,1,0 tạo thành 8 tổ hợp, PROM chỉ nhận các bit chẵn <=> 0xA0,0xA2...*/
        
        // Ghi lệnh đọc các thông số hiệu chỉnh của nsx C1-C6 ở PROM
        ret = i2c_write_blocking(press_i2c, MS5837_I2C_ADDR, &prom_cmd, 1, true);
        if (ret != 1) return false;

        // Đọc 2 byte dữ liệu trả về vì cảm biến chỉ có thể trả vê 2 byte mỗi lần
        uint8_t data_1byte[2];
        ret = i2c_read_blocking(press_i2c, MS5837_I2C_ADDR, data_1byte, 2, false);
        if (ret != 2) {
            return false;
        }

        // Ghép 2 byte thành số nguyên 16-bit (MSB trước, LSB sau)
        C[i] = ((uint16_t)data_1byte[0] << 8) | data_1byte[1];
    }

    //Kiểm tra tính toàn vẹn của dữ liệu hiệu chuẩn bằng thuật toán CRC-4 datasheet
    uint8_t crc_read = (C[0] >> 12) & 0x0F; // 4 bit đầu của C[0] là mã CRC lưu từ nhà máy
    uint8_t crc_calc = ms5837_crc4(C);

    if (crc_calc != crc_read) return false; // lỗi

    initialized = true;
    return true;

}

bool ms5837_update(void) {

    if (!initialized) return false;

    uint32_t D1_raw = 0; // Giá trị thô của Áp suất (24-bit)
    uint32_t D2_raw = 0; // Giá trị thô của Nhiệt độ (24-bit)

    // Đọc áp suất thô D1
    if (!ms5837_read_adc(MS5837_CMD_CONVERT_D1 + current_osr, &D1_raw)) {
        return false;
    }

    // Đọc nhiệt độ thô D2
    if (!ms5837_read_adc(MS5837_CMD_CONVERT_D2 + current_osr, &D2_raw)) {
        return false;
    }

    // ---------------- THUẬT TOÁN BÙ NHIỆT BẬC 1 (Datasheet trang 7) ----------------
    // dT = D2 - C5 * 2^8
    int32_t dT = (int32_t)D2_raw - ((int32_t)C[5] << 8);

    // TEMP = 2000 + dT * C6 / 2^23 (Đơn vị: 0.01 độ C)
    int32_t TEMP = 2000 + (int32_t)(((int64_t)dT * (int64_t)C[6]) >> 23);

    // OFF = C2 * 2^17 + (C4 * dT) / 2^6
    int64_t OFF = ((int64_t)C[2] << 17) + (((int64_t)C[4] * (int64_t)dT) >> 6);
    // SENS = C1 * 2^16 + (C3 * dT) / 2^7
    int64_t SENS = ((int64_t)C[1] << 16) + (((int64_t)C[3] * (int64_t)dT) >> 7);

    // ---------------- THUẬT TOÁN BÙ NHIỆT BẬC 2 (Datasheet trang 8) ----------------
    int64_t Ti = 0;
    int64_t OFFi = 0;
    int64_t SENSi = 0;

    // Kiểm tra vùng nhiệt độ thấp (< 20°C, tương đương TEMP < 2000)
    if (TEMP < 2000) {
        // Ti = 11 * dT^2 / 2^35
        Ti = (11 * ((int64_t)dT * (int64_t)dT)) >> 35;

        int64_t temp_diff = (int64_t)TEMP - 2000;
        int64_t temp_diff_sq = temp_diff * temp_diff;

        // OFFi = 31 * (TEMP - 2000)^2 / 2^3
        OFFi = (31 * temp_diff_sq) >> 3;

        // SENSi = 63 * (TEMP - 2000)^2 / 2^5
        SENSi = (63 * temp_diff_sq) >> 5;
    }

    int64_t OFF2 = OFF - OFFi;
    int64_t SENS2 = SENS - SENSi;

    // TEMP2 = (TEMP - Ti) / 100 [°C]
    int32_t TEMP2 = TEMP - (int32_t)Ti;
    g_temperature_c = (float)TEMP2 / 100.0f;

    // P = ((D1 * SENS2 / 2^21 - OFF2) / 2^15) / 100 [mbar]
    int64_t P2 = (((((int64_t)D1_raw * SENS2) >> 21) - OFF2) >> 15);
    g_pressure_mbar = (float)P2 / 100.0f;

    return true;
}

// Lấy giá trị áp suất của lần cập nhật thành công gần nhất, đơn vị mbar.
float ms5837_get_pressure_mbar(void)
{
    return g_pressure_mbar;
}

// Lấy giá trị nhiệt độ của lần cập nhật thành công gần nhất, đơn vị °C.
float ms5837_get_temperature_c(void)
{
    return g_temperature_c;
}

void ms5837_deinit(void) {
    initialized = false;
}