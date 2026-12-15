#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float Kp, Ki, Kd;
    float OutMin, OutMax;
    // integral và đạo hàm được giới hạn theo đơn vị đầu ra PID.
    float integral;
    float lastInput;
    float dt;
    float integralLimit;
    float derivativeLimit;
    bool hasLastInput;
} PID_t;

// Hàm này gọi để Khởi tạo PID với các thông số Kp, Ki, Kd và thời gian lấy mẫu
void PID_Init(PID_t *pid, float Kp, float Ki, float Kd, float sampleTimeS);

// Hàm này tính toán PID và trả về giá trị đầu ra
float PID_Compute(PID_t *pid, float setvalue, float returnvalue);

// Hàm này reset PID, đặt lại các giá trị tích phân và đầu vào trước đó
void PID_reset(PID_t *pid);

// Hàm thiết lập giới hạn đầu ra (OutMin, OutMax) cho bộ điều khiển
void PID_SetOutputLimits(PID_t *pid, float out_min, float out_max);

#endif