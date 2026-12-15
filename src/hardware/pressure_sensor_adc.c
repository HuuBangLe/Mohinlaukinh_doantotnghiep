#include "pressure_sensor_adc.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "pico/types.h"

#define DEFAULT_VREF            3.3f
#define EMA_ALPHA               0.25f   // Hệ số làm mượt EMA khi bật lọc
#define V_ZERO_KPA              3.00f   // Điện áp thực tế tại 0 kPa (V)
#define SLOPE_KPA_PER_V         (100.0f / V_ZERO_KPA) // 33.3333 kPa/V

static uint s_adc_channel = 0;
static float s_vref = DEFAULT_VREF;
static float s_v_offset = 0.0f;         // Độ lệch điện áp (V_adc - V_thuc_te)
static bool s_filter_enabled = false;
static uint16_t s_sample_count = 1;
static uint32_t s_sample_delay_us = 0;

// Biến trạng thái bộ lọc Median-3 và EMA
static float s_med_buf[3] = { NAN, NAN, NAN };
static uint8_t s_med_idx = 0;
static float s_filtered_kpa = NAN;
static bool s_initialized = false;

// Hàm lọc trung vị 3 điểm triệt tiêu gai nhiễu xung nhọn tức thời
static inline float median3(float a, float b, float c) {
    if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    return c;
}

bool pressure_sensor_init(uint adc_gpio, float vref_actual, float v_offset,
                          uint8_t enable_filter, uint16_t sample_count, uint32_t sample_delay_us) {
    if (adc_gpio < 26 || adc_gpio > 28) return false;

    s_adc_channel = adc_gpio - 26;
    s_vref = (vref_actual > 0.0f) ? vref_actual : DEFAULT_VREF;
    s_v_offset = v_offset;
    s_filter_enabled = (enable_filter == 1);

    if (s_filter_enabled) {
        s_sample_count = (sample_count > 0) ? sample_count : 1;
        s_sample_delay_us = sample_delay_us;
    } else {
        s_sample_count = 1;
        s_sample_delay_us = 0;
    }

    // Reset trạng thái các bộ lọc
    s_med_buf[0] = NAN;
    s_med_buf[1] = NAN;
    s_med_buf[2] = NAN;
    s_med_idx = 0;
    s_filtered_kpa = NAN;

    adc_init();
    adc_gpio_init(adc_gpio);
    s_initialized = true;
    return true;
}

float pressure_sensor_read_kpa(void) {
    if (!s_initialized) return NAN;

    adc_select_input(s_adc_channel);
    (void)adc_read(); // Bỏ 1 mẫu đầu sau khi chuyển kênh ADC

    float raw_val = 0.0f;

    if (s_filter_enabled && s_sample_count > 1) {
        uint32_t sum = 0;
        for (uint16_t i = 0; i < s_sample_count; i++) {
            sum += adc_read();
            if (s_sample_delay_us > 0 && i < s_sample_count - 1) {
                sleep_us(s_sample_delay_us);
            }
        }
        raw_val = (float)sum / (float)s_sample_count;
    } else {
        raw_val = (float)adc_read();
    }

    // Tính điện áp ADC và trừ đi độ chênh lệch thực tế so với đồng hồ
    float voltage = ((raw_val / 4095.0f) * s_vref) - s_v_offset;
    if (voltage < 0.0f) voltage = 0.0f;

    // Quy đổi tuyến tính: 3.00V -> 0.0 kPa, 0.00V -> -100.0 kPa
    float kpa = (voltage - V_ZERO_KPA) * SLOPE_KPA_PER_V;

    if (kpa < -100.0f) kpa = -100.0f;
    if (kpa > 10.0f)   kpa = 10.0f;

    // Nếu tắt lọc -> trả về kết quả trực tiếp ngay lập tức
    if (!s_filter_enabled) {
        return kpa;
    }

    // TẦNG 1: Lọc trung vị 3 mẫu (Median-3) loại bỏ xung nhiễu đột biến
    s_med_buf[s_med_idx] = kpa;
    s_med_idx = (s_med_idx + 1) % 3;

    float med_kpa = kpa;
    if (!isnan(s_med_buf[0]) && !isnan(s_med_buf[1]) && !isnan(s_med_buf[2])) {
        med_kpa = median3(s_med_buf[0], s_med_buf[1], s_med_buf[2]);
    }

    // TẦNG 2: Lọc thông thấp EMA làm mượt gợn sóng nhỏ
    if (isnan(s_filtered_kpa)) {
        s_filtered_kpa = med_kpa;
    } else {
        s_filtered_kpa = (EMA_ALPHA * med_kpa) + ((1.0f - EMA_ALPHA) * s_filtered_kpa);
    }

    return s_filtered_kpa;
}