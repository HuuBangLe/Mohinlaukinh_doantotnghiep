#include "robot_init.h"
#include <stdio.h>
#include <math.h>

static void set_indicators(const boot_pins_t *p, bool y, bool r, bool bz) {
    gpio_put(p->pin_led_yellow, y);
    gpio_put(p->pin_led_red,    r);
    gpio_put(p->pin_buzzer,     bz);
}

static void lock_system_error(const boot_pins_t *p, const char *msg) {
    
    set_indicators(p, false, true, true); // Đèn ĐỎ + CÒI
    printf("\r\n[FATAL] %s\r\n[LOCK] He thong bi khoa. Tat nguon de khoi dong lai.\r\n", msg);
    while (1) tight_loop_contents(); // vòng lặp vô tận
}

void boot_manager_init_pins(const boot_pins_t *p) {
    // 1. Khởi tạo nút bấm vật lý trên robot (kéo trở Pull-up nội: nhấn = mức 0)
    gpio_init(p->pin_start);
    gpio_set_dir(p->pin_start, GPIO_IN);
    gpio_pull_up(p->pin_start);

    // 2. Khởi tạo các chân LED và còi ngõ ra
    const uint out_pins[] = {p->pin_led_yellow, p->pin_led_red, p->pin_buzzer};
    for (int i = 0; i < 3; i++) {
        gpio_init(out_pins[i]);
        gpio_set_dir(out_pins[i], GPIO_OUT);
    }
    set_indicators(p, false, false, false);
}

void boot_manager_verify_hardware(const boot_pins_t *p, const boot_modules_status_t *s) {
    const struct { bool ok; const char *name; } checks[] = {
        {s->imu_ok,        "IMU BMI088"},
        {s->pressure_ok,   "Ap suat"},
        {s->uart_ok,        "UART_piZero"},
    };

    bool has_err = false;
    for (int i = 0; i < 3; i++) {
        if (!checks[i].ok) {
            printf(" [!] Loi module: %s\r\n", checks[i].name);
            has_err = true;
        }
    }

    if (has_err) lock_system_error(p, "Khoi tao phan cung that bai!");
    printf("[BOOT] Kiem tra phan cung 100%% OK!\r\n");
}

bool boot_manager_arm_vacuum_system(
    const boot_pins_t *p, float p_air_kpa, uint32_t hold_ms_target, float target_delta_kpa,
    void (*start_vac)(void), float (*get_p)(void)
) {
    set_indicators(p, true, false, false); // Bật đèn VÀNG (Chờ người dùng ấn giữ nút)

    // 1. Kiểm tra trạng thái nhấn giữ nút trực tiếp từ chân GPIO của Pico
    uint32_t t_press = 0;
    while (1) {
        bool is_pressed = (gpio_get(p->pin_start) == 0);

        if (is_pressed) {
            if (!t_press) {
                t_press = to_ms_since_boot(get_absolute_time());
            } else if (to_ms_since_boot(get_absolute_time()) - t_press >= 500) {
                break;
            }
        } else {
            t_press = 0;
        }
        sleep_ms(10);
    }

    // 2. Kích hoạt động cơ quạt hút
    printf("[VACUUM] Kich hoat dong co quat hut...\r\n");
    start_vac();

    // 3. Theo dõi áp suất buồng chân không trong 3.5 giây (đơn vị: kPa)
    uint32_t t_start = to_ms_since_boot(get_absolute_time());
    while (to_ms_since_boot(get_absolute_time()) - t_start < hold_ms_target) {
        float p_now = get_p();
        if (!isnan(p_now)) {
            float delta_p_kpa = p_now - p_air_kpa;
            if (delta_p_kpa <= target_delta_kpa) {
                set_indicators(p, false, false, false); // Tắt hết đèn - ARM thành công
                printf("[ARMED] Bam kinh dat yeu cau (Delta: %.2f kPa). Cho phep bat dau dieu khien!\r\n", delta_p_kpa);
                return true;
            }
        }
        sleep_ms(50);
    }

    lock_system_error(p, "Hut chan khong that bai! Ap suat am khong dat yeu cau.");
    return false;
}