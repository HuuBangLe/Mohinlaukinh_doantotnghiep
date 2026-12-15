#ifndef BOOT_MANAGER_H
#define BOOT_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"

// Chân đèn và còi truyền từ main.c
typedef struct {
    uint pin_led_yellow; // Đèn vàng: Chờ lệnh
    uint pin_led_red;    // Đèn đỏ: Lỗi phần cứng hoặc áp suất
    uint pin_buzzer;     // Còi báo động
    uint pin_start;
} boot_pins_t;

// Trạng thái khởi tạo các module từ main.c
typedef struct {
    bool imu_ok;
    bool pressure_ok;
    bool uart_ok;
} boot_modules_status_t;

/**
 * @brief Khởi tạo các chân GPIO cho LED và còi
 */
void boot_manager_init_pins(const boot_pins_t *pins);

/**
 * @brief Kiểm tra phần cứng: nếu có module lỗi -> Đỏ đèn, hú còi, khóa cứng.
 */
void boot_manager_verify_hardware(const boot_pins_t *pins, const boot_modules_status_t *status);

/**
 * @brief Chờ nhấn giữ nút từ tay cầm, bật quạt hút và kiểm tra độ chênh áp so với p_atm_mbar.
 * @param pins Cấu hình chân đèn/còi
 * @param p_atm_mbar Áp suất khí quyển mốc đo từ main.c (đơn vị: mbar)
 * @param hold_ms Thời gian yêu cầu giữ nút (ms)
 * @param target_delta_kpa Ngưỡng chênh áp âm cần đạt (ví dụ: -30.0f kPa)
 * @param btn_pressed Con trỏ hàm kiểm tra nút bấm từ tay cầm (qua NRF24)
 * @param start_vac Con trỏ hàm bật quạt hút
 * @param get_p Con trỏ hàm đọc áp suất buồng hút hiện tại (mbar)
 * @return true nếu buồng hút đạt độ chênh áp an toàn (Bật đèn XANH).
 */
bool boot_manager_arm_vacuum_system (
    const boot_pins_t *pins,
    float p_atm_mbar,
    uint32_t hold_ms,
    float target_delta_kpa,
    void (*start_vac)(void),
    float (*get_p)(void)
);

#endif // BOOT_MANAGER_H