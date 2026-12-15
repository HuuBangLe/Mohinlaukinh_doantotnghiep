#ifndef LIMIT_SWITCH_H
#define LIMIT_SWITCH_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"

// Kiểu con trỏ hàm callback khẩn cấp khi chạm mép
typedef void (*edge_emergency_callback_t)(uint8_t switch_id);

// Khởi tạo 4 chân GPIO và đăng ký hàm callback khẩn cấp
void limit_switch_init(const uint8_t pins[4], edge_emergency_callback_t on_touch);

// Gọi bên trong hàm ngắt GPIO toàn cục của main.c
void limit_switch_handle_irq(uint gpio, uint32_t events);

// Đọc trực tiếp mức logic chân GPIO: trả về true nếu có bất kỳ công tắc nào đang bị đè (mức 0)
bool limit_switch_is_touched(void);

uint8_t limit_switch_get_mask(void);

#endif // LIMIT_SWITCH_H