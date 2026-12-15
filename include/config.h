#ifndef PIN_CONFIG_H
#define PIN_CONFIG_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "robot_init.h"

// =============================================================================
// 1. CẤU HÌNH CHÂN GIAO DIỆN NGƯỜI DÙNG & TÍN HIỆU AN TOÀN HỆ THỐNG
// =============================================================================
#define PIN_UNUSED                  255
#define PIN_START                   0       // GP0: Nút nhấn bắt đầu làm việc
#define PIN_LED_RED                 1       // GP1: LED đỏ báo lỗi/cảnh báo
#define PIN_LED_YELLOW              2       // GP2: LED vàng báo trạng thái
#define PIN_BUZZER                  28      // GP28: Còi báo động
#define PIN_PI_ZERO_READY           19      // GP19: Chân báo sẵn sàng từ Pi Zero (Active-Low)

// Cụm 4 công tắc hành trình mép kính
#define PIN_LSW_1                   3       // GP3: Công tắc góc/mép 1
#define PIN_LSW_2                   4       // GP4: Công tắc góc/mép 2
#define PIN_LSW_3                   5       // GP5: Công tắc góc/mép 3
#define PIN_LSW_4                   6       // GP6: Công tắc góc/mép 4
#define LIMIT_SWITCH_PINS           { PIN_LSW_1, PIN_LSW_2, PIN_LSW_3, PIN_LSW_4 }

// =============================================================================
// 2. CẤU HÌNH ĐỘNG CƠ QUẠT HÚT & BÁNH XÍCH (PWM + ENCODER)
// =============================================================================
// Quạt hút áp suất âm
#define PIN_PWM_PUMP                7       // GP7: Tín hiệu xung PWM điều khiển quạt hút
#define VACUUM_PWM_FREQ_HZ          25000   // 25 kHz cho quạt hút
#define VACUUM_POLE_PAIRS           4       // Số cặp cực (tạm chưa dùng)
#define GIOI_HAN_DUOI_PWM_PUMP      40.0f   // Giới hạn sàn công suất quạt hút (%)

// Cụm động cơ di chuyển - Bánh xích Trái
#define PIN_PWM_FORWARD_LEFT        8       // GP8: Quay thuận
#define PIN_PWM_REVERSE_LEFT        9       // GP9: Quay nghịch
#define PIN_ENC_A_LEFT              10      // GP10: Kênh A Encoder
#define PIN_ENC_B_LEFT              12      // GP12: Kênh B Encoder

// Cụm động cơ di chuyển - Bánh xích Phải
#define PIN_PWM_FORWARD_RIGHT       15      // GP15: Quay thuận
#define PIN_PWM_REVERSE_RIGHT       14      // GP14: Quay nghịch
#define PIN_ENC_A_RIGHT             11      // GP11: Kênh A Encoder
#define PIN_ENC_B_RIGHT             13      // GP13: Kênh B Encoder

// Thông số chung truyền động bánh xích
#define MOTOR_PWM_FREQ_HZ           20000   // 20 kHz cho động cơ di chuyển
#define ENCODER_PPR_LEFT            756.0f  // Số xung/vòng sau hộp số trái
#define ENCODER_PPR_RIGHT           756.0f  // Số xung/vòng sau hộp số phải

// =============================================================================
// 3. CẤU HÌNH CẢM BIẾN ÁP SUẤT ADC (CHÂN KHÔNG BUỒNG HÚT)
// =============================================================================
#define PIN_PRESSURE_ADC            27      // GP27: Ngõ vào ADC1 đọc cảm biến áp suất
#define PRESSURE_VREF_ACTUAL        3.30f   // Điện áp tham chiếu thực tế của Pico (V)
#define PRESSURE_V_OFFSET           0.13f   // Độ lệch điện áp (V_Pico_đọc - V_đồng_hồ) (V)
#define PRESSURE_V_ZERO_KPA         3.00f   // Điện áp thực tế của cảm biến tại 0 kPa (V)
#define PRESSURE_SLOPE_KPA_PER_V    33.334f  // Độ dốc quy đổi (kPa/V)
#define PRESSURE_FILTER_ENABLE      1       // 1: Bật lọc nhiễu (Oversampling + EMA) | 0: Tắt
#define PRESSURE_SAMPLE_COUNT       8       // Số mẫu trung bình mỗi lần đọc
#define PRESSURE_SAMPLE_DELAY_US    300     // Thời gian trễ giữa các lần lấy mẫu (µs)

// =============================================================================
// 4. CẤU HÌNH GIAO TIẾP (I2C IMU & UART PI ZERO)
// =============================================================================
// I2C0: IMU BMI088
#define PIN_BMI088_SDA              20      // GP20: I2C0 SDA
#define PIN_BMI088_SCL              21      // GP21: I2C0 SCL
#define BMI088_ACCEL_ADDR           0x18    // Địa chỉ module gia tốc
#define BMI088_GYRO_ADDR            0x68    // Địa chỉ module vận tốc góc

// UART0: Giao tiếp với Waveshare RP2040-PiZero
#define UART_PIZERO_ID              uart0   // Kênh UART0
#define UART_PIZERO_BAUD            115200  // Tốc độ baud
#define PIN_PICO_UART_TX            16      // GP16: Pico UART0 TX
#define PIN_PICO_UART_RX            17      // GP17: Pico UART0 RX

// =============================================================================
// 5. THÔNG SỐ BỘ ĐIỀU KHIỂN PID
// =============================================================================
#define SAMPLE_TIME_PID_S           0.02f   // Chu kỳ tính toán PID (giây = 20ms)
#define SAMPLE_TIME_PID_MS          20      // Chu kỳ tính toán PID (ms)

// PID bánh trái
#define KP_LEFT                     80.0f
#define KI_LEFT                     245.0f
#define KD_LEFT                     0.1f

// PID bánh phải
#define KP_RIGHT                    80.0f
#define KI_RIGHT                    245.0f
#define KD_RIGHT                    0.1f

// PID quạt hút
#define KP_PUMP                     0.1f
#define KI_PUMP                     0.1f
#define KD_PUMP                     0.1f

// =============================================================================
// 6. CHU KỲ VÒNG LẶP & NGƯỠNG AN TOÀN VẬN HÀNH
// =============================================================================
#define CONTROL_LOOP_DT_MS          20      // Chu kỳ tính toán vận hành (50Hz)
#define TIME_READ_PRESSURE          20      // Chu kỳ đọc áp suất buồng hút (ms)
#define TIME_READ_IMU               50      // Chu kỳ đọc cảm biến góc IMU (ms)
#define TELEMETRY_INTERVAL_MS       50      // Chu kỳ gửi telemetry về Pi Zero (ms)
#define RF_WATCHDOG_TIMEOUT_MS      500     // Quá 500ms mất tín hiệu -> Dừng khẩn cấp

// Các ngưỡng áp suất chân không (số âm, đơn vị kPa)
#define VACUUM_HOLD_BTN_MS          1500    // Thời gian nhấn giữ nút Arming (ms)
#define VACUUM_TARGET_DELTA_KPA     -12.0f  // Áp suất mục tiêu bộ PID duy trì (kPa)
#define VACUUM_WARN_KPA             -9.0f   // Ngưỡng cảnh báo hở nhẹ -> Dừng chạy, tăng quạt 100%
#define VACUUM_CRITICAL_KPA         -8.0f   // Ngưỡng nguy hiểm sắp rơi -> Phanh cứng, quạt 100%, hú còi

// =============================================================================
// 7. ĐỊNH NGHĨA STRUCT DỮ LIỆU & BIẾN DÙNG CHUNG
// =============================================================================
// Cấu trúc telemetry trạng thái hệ thống
typedef struct {
    float p_atm_mbar_now;   // Áp suất khí quyển mốc (mbar)
    float chamber_p_kpa;    // Chênh áp buồng hút so với khí quyển (kPa, số âm)
    bool  is_vacuum_safe;   // Cờ an toàn buồng hút
    float tilt_pitch;       // Độ nghiêng Pitch IMU (độ)
    float tilt_roll;        // Độ nghiêng Roll IMU (độ)
    bool  is_edge_hit;      // Chạm công tắc hành trình
    bool  emergency_stop;   // Cờ dừng khẩn cấp
} RobotTelemetryState_t;

// Cấu trúc dữ liệu chia sẻ giữa 2 Core (Core 0 <-> Core 1)
typedef struct {
    // 1. Tín hiệu nhận từ tay cầm
    volatile int8_t  joy_x;
    volatile int8_t  joy_y;
    volatile bool    btn_emergency;
    volatile bool    btn_pump_off;
    volatile bool    btn_pump_water;
    volatile bool    is_connected;
    volatile uint8_t pump_pwm;

    // 2. Trạng thái cảm biến đo đạc
    volatile float   p_atm_mbar_now;
    volatile float   chamber_p_kpa;
    volatile float   tilt_pitch;
    volatile float   tilt_roll;
    volatile bool    is_edge_hit;

    // 3. Vận tốc đặt và vận tốc thực tế (RPM)
    volatile float   set_rpm_trai;
    volatile float   set_rpm_phai;
    volatile float   act_rpm_trai;
    volatile float   act_rpm_phai;

    // 4. Cờ an toàn hệ thống
    volatile bool    vacuum_safe;
    volatile bool    emergency_stop;
    volatile bool    pi_zero_ready;
    volatile bool    manual_pump_mode;
    volatile uint8_t manual_pump_pwm;
    volatile uint8_t max_linear_pct;
    volatile bool    btn_pivot;
    volatile int8_t  motor_trim;
} SharedControlData_t;

extern SharedControlData_t data_shared;
extern const boot_pins_t den_coi_nut;

#endif // PIN_CONFIG_H