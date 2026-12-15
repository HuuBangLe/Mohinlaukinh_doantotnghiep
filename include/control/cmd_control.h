#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#define IDENTIFICATION_BYTE   0xAA
#define VUNGCHETTREN          5
#define VUNGCHETDUOI         -5

// GÓI LỆNH TỪ TAY CẦM GỬI ĐẾN ROBOT (9 BYTE)
typedef struct {
    uint8_t identi;            // 0xAA
    int8_t  joy_x;             // -100 đến +100
    int8_t  joy_y;             // -100 đến +100

    uint8_t btn_emergency    : 1;
    uint8_t btn_pump_off     : 1;
    uint8_t btn_pump_water   : 1;
    uint8_t btn_clean_motor  : 1;
    uint8_t manual_pump_mode : 1; // 1: Buồng hút chạy PWM tay (0: Auto PID)
    uint8_t manual_clean_mode: 1; // 1: Chổi lau chạy PWM tay (0: Mặc định 100% Max PWM)
    uint8_t btn_log_start    : 1;
    uint8_t btn_pivot        : 1; // 1: Đang giữ nút B2 -> Cho phép xoay tại chỗ

    uint8_t manual_pump_pwm;   // PWM đặt cho buồng hút (0 - 100%)
    uint8_t manual_clean_pwm;  // PWM đặt cho chổi lau (0 - 100%)
    uint8_t max_linear_pct;    // Giới hạn tốc độ tối đa (10 - 100%)
    int8_t  motor_trim;        // Hiệu chỉnh lệch 2 bánh (-30 đến +30%)
    uint8_t packet_id;
} __attribute__((packed)) RemoteCommand_t;

// GÓI PHẢN HỒI TỪ ROBOT VỀ TAY CẦM (27 BYTE - Khớp 100% với Tay cầm)
typedef struct {
    uint8_t identi;            // 0xAA
    float   chamber_p_kpa;     // Áp suất buồng hút (kPa)
    float   tilt_pitch;        // Góc nghiêng Pitch (độ)
    float   tilt_roll;         // Góc nghiêng Roll (độ)
    float   clean_rpm;         // Tốc độ quay thực tế của cây lau (RPM)
    float   track_left_rpm;    // RPM thực tế bánh xích Trái
    float   track_right_rpm;   // RPM thực tế bánh xích Phải
    uint8_t pump_pwm_pct;      // Mức PWM hiện tại của buồng hút (0 - 100%)

    uint8_t is_vacuum_safe   : 1;
    uint8_t is_edge_hit      : 1;
    uint8_t reserved         : 6;
} __attribute__((packed)) RobotFeedback_t;

typedef struct {
    float left_target;
    float right_target;
} TrackVelocity_t;

void protocol_create_command(
    RemoteCommand_t *cmd, int8_t joy_x, int8_t joy_y,
    bool btn_emergency, bool btn_pump_off, bool btn_pump_water,
    bool btn_clean_motor, bool manual_pump_mode, bool manual_clean_mode,
    bool btn_log_start, bool btn_pivot,
    uint8_t manual_pump_pwm, uint8_t manual_clean_pwm,
    uint8_t max_linear_pct, int8_t motor_trim,
    uint8_t packet_id
);
bool protocol_validate_command(const RemoteCommand_t *cmd);

void protocol_create_feedback(
    RobotFeedback_t *fb, float chamber_p_kpa, float tilt_pitch, float tilt_roll,
    float clean_rpm, float track_left_rpm, float track_right_rpm,
    uint8_t pump_pwm_pct, bool is_vacuum_safe, bool is_edge_hit
);
bool protocol_validate_feedback(const RobotFeedback_t *fb);

TrackVelocity_t dieukhien_visai_robot(
    int8_t joy_x, int8_t joy_y,
    uint8_t max_linear_pct, bool allow_pivot, int8_t motor_trim
);

#endif // PROTOCOL_H