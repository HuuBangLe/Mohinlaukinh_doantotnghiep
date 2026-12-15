#ifndef PRESSURE_SENSOR_ADC_H
#define PRESSURE_SENSOR_ADC_H

#include <stdint.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "pico/types.h"

/**
 * @brief Khởi tạo cảm biến áp suất chân không (-100 kPa đến 0 kPa)
 * @param adc_gpio        Chân GPIO nối ngõ ra analog (GP26, GP27 hoặc GP28)
 * @param vref_actual     Điện áp tham chiếu thực tế đo được (VD: 3.30f). Truyền <= 0 để mặc định 3.3V.
 * @param v_offset        Độ lệch điện áp (V_adc - V_thuc_te) (VD: 0.13f).
 * @param enable_filter   1: Bật lọc nhiễu (Oversampling + EMA) | 0: Tắt lọc (đọc trực tiếp)
 * @param sample_count    Số lần lấy mẫu trung bình mỗi lần đọc (VD: 8). Bỏ qua nếu enable_filter = 0.
 * @param sample_delay_us Thời gian trễ giữa các lần lấy mẫu (µs) (VD: 300). Truyền 0 nếu không trễ.
 */
bool pressure_sensor_init(uint adc_gpio, float vref_actual, float v_offset,
                          uint8_t enable_filter, uint16_t sample_count, uint32_t sample_delay_us);

/**
 * @brief Đọc áp suất hiện tại (đơn vị kPa, dải -100.0 đến 0.0 kPa)
 */
float pressure_sensor_read_kpa(void);

#endif // PRESSURE_SENSOR_ADC_H