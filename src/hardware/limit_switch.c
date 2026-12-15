#include "limit_switch.h"
#include "hardware/gpio.h"

#define DEBOUNCE_DELAY_US 20000 // Khử rung 20ms

static uint8_t s_pins[4];
static edge_emergency_callback_t s_callback = NULL;
static volatile uint32_t s_last_time[4] = {0, 0, 0, 0};

void limit_switch_init(const uint8_t pins[4], edge_emergency_callback_t on_touch) {
    s_callback = on_touch;
    uint32_t now = time_us_32();

    for (uint8_t i = 0; i < 4; i++) {
        s_pins[i] = pins[i];
        s_last_time[i] = now - DEBOUNCE_DELAY_US;

        gpio_init(s_pins[i]);
        gpio_set_dir(s_pins[i], GPIO_IN);
        gpio_pull_up(s_pins[i]);
    }
}

void limit_switch_handle_irq(uint gpio, uint32_t events) {
    (void)events; // Tránh cảnh báo unused parameter
    uint32_t now = time_us_32();

    for (uint8_t i = 0; i < 4; i++) {
        if (gpio == s_pins[i]) {
            if ((now - s_last_time[i]) > DEBOUNCE_DELAY_US) {
                s_last_time[i] = now;
                if (s_callback != NULL) {
                    s_callback(i); // Báo ngay ID công tắc chạm mép cho main
                }
            }
            break;
        }
    }
}

bool limit_switch_is_touched(void) {
    for (uint8_t i = 0; i < 4; i++) {
        if (gpio_get(s_pins[i]) == 0) {
            return true;
        }
    }
    return false;
}

uint8_t limit_switch_get_mask(void) {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 4; i++) {
        // Công tắc đè xuống kéo GND (mức 0) -> tích cực mức 1 trong bitmask
        if (gpio_get(s_pins[i]) == 0) {
            mask |= (1 << i);
        }
    }
    return mask;
}