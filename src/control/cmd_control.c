#include "cmd_control.h"
#include <math.h>
#include <stdlib.h>

void protocol_create_command(
    RemoteCommand_t *cmd, int8_t joy_x, int8_t joy_y,
    bool btn_emergency, bool btn_pump_off, bool btn_pump_water,
    bool btn_clean_motor, bool manual_pump_mode, bool manual_clean_mode,
    bool btn_log_start, bool btn_pivot,
    uint8_t manual_pump_pwm, uint8_t manual_clean_pwm,
    uint8_t max_linear_pct, int8_t motor_trim,
    uint8_t packet_id
) {
    if (cmd == 0) return;
    cmd->identi            = IDENTIFICATION_BYTE;
    cmd->joy_x             = joy_x;
    cmd->joy_y             = joy_y;
    cmd->btn_emergency     = btn_emergency ? 1 : 0;
    cmd->btn_pump_off      = btn_pump_off ? 1 : 0;
    cmd->btn_pump_water    = btn_pump_water ? 1 : 0;
    cmd->btn_clean_motor   = btn_clean_motor ? 1 : 0;
    cmd->manual_pump_mode  = manual_pump_mode ? 1 : 0;
    cmd->manual_clean_mode = manual_clean_mode ? 1 : 0;
    cmd->btn_log_start     = btn_log_start ? 1 : 0;
    cmd->btn_pivot         = btn_pivot ? 1 : 0;
    cmd->manual_pump_pwm   = (manual_pump_pwm > 100) ? 100 : manual_pump_pwm;
    cmd->manual_clean_pwm  = (manual_clean_pwm > 100) ? 100 : manual_clean_pwm;
    cmd->max_linear_pct    = (max_linear_pct > 100) ? 100 : max_linear_pct;
    cmd->motor_trim        = (motor_trim < -30) ? -30 : ((motor_trim > 30) ? 30 : motor_trim);
    cmd->packet_id         = packet_id;
}

bool protocol_validate_command(const RemoteCommand_t *cmd) {
    if (cmd == 0) return false;
    return (cmd->identi == IDENTIFICATION_BYTE);
}

void protocol_create_feedback(
    RobotFeedback_t *fb, float chamber_p_kpa, float tilt_pitch, float tilt_roll,
    float clean_rpm, float track_left_rpm, float track_right_rpm,
    uint8_t pump_pwm_pct, bool is_vacuum_safe, bool is_edge_hit
) {
    if (fb == 0) return;
    fb->identi          = IDENTIFICATION_BYTE;
    fb->chamber_p_kpa   = chamber_p_kpa;
    fb->tilt_pitch      = tilt_pitch;
    fb->tilt_roll       = tilt_roll;
    fb->clean_rpm       = clean_rpm;
    fb->track_left_rpm  = track_left_rpm;
    fb->track_right_rpm = track_right_rpm;
    fb->pump_pwm_pct    = (pump_pwm_pct > 100) ? 100 : pump_pwm_pct;
    fb->is_vacuum_safe  = is_vacuum_safe ? 1 : 0;
    fb->is_edge_hit     = is_edge_hit ? 1 : 0;
    fb->reserved        = 0;
}

bool protocol_validate_feedback(const RobotFeedback_t *fb) {
    if (fb == 0) return false;
    return (fb->identi == IDENTIFICATION_BYTE);
}

TrackVelocity_t dieukhien_visai_robot(
    int8_t joy_x, int8_t joy_y,
    uint8_t max_linear_pct, bool allow_pivot, int8_t motor_trim
) {
    TrackVelocity_t vantoc = {0.0f, 0.0f};
    if (joy_x > VUNGCHETDUOI && joy_x < VUNGCHETTREN) joy_x = 0;
    if (joy_y > VUNGCHETDUOI && joy_y < VUNGCHETTREN) joy_y = 0;

    float limit   = (float)((max_linear_pct > 100) ? 100 : max_linear_pct) / 100.0f;
    float forward = ((float)joy_y / 100.0f) * limit;
    float turn    = ((float)joy_x / 100.0f) * limit;

    float left  = 0.0f;
    float right = 0.0f;

    if (allow_pivot) {
        // ĐANG GIỮ NÚT B2 -> CHO PHÉP XOAY TẠI CHỖ (2 bánh ngược chiều, giới hạn 65% cho an toàn)
        float pivot_turn = turn * 0.65f;
        left  = forward + pivot_turn;
        right = forward - pivot_turn;
    } else {
        // KHÔNG GIỮ B2 -> RẼ THƯỜNG (Không đảo chiều bánh bên trong)
        if (joy_y == 0 && joy_x != 0) {
            // Chỉ gạt ngang cần rẽ: 1 bánh chạy, 1 bánh đứng yên (0%)
            if (joy_x > 0) {
                left  = fabsf(turn);
                right = 0.0f;
            } else {
                left  = 0.0f;
                right = fabsf(turn);
            }
        } else {
            // Đang tiến hoặc lùi kết hợp rẽ: hãm bánh trong, không cho quay ngược
            left  = forward + turn;
            right = forward - turn;
            if (forward > 0.0f) {
                if (left  < 0.0f) left  = 0.0f;
                if (right < 0.0f) right = 0.0f;
            } else if (forward < 0.0f) {
                if (left  > 0.0f) left  = 0.0f;
                if (right > 0.0f) right = 0.0f;
            }
        }
    }

    // Chuẩn hóa tỷ lệ nếu vượt quá limit
    float max_component = fmaxf(fabsf(left), fabsf(right));
    if (max_component > limit && max_component > 0.0001f) {
        float scale = limit / max_component;
        left  *= scale;
        right *= scale;
    }

    // HIỆU CHỈNH CÂN BẰNG TỐC ĐỘ 2 BÁNH (MOTOR TRIM: -30% .. +30%)
    // trim > 0: giảm bớt bánh phải | trim < 0: giảm bớt bánh trái
    if (motor_trim > 0) {
        right *= (1.0f - (float)motor_trim * 0.01f);
    } else if (motor_trim < 0) {
        left  *= (1.0f - (float)(-motor_trim) * 0.01f);
    }

    vantoc.left_target  = left;
    vantoc.right_target = right;
    return vantoc;
}