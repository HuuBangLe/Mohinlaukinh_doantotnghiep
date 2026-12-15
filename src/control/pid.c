#include "control/pid.h"
#include <math.h>
// Hàm này giới hạn giá trị trong khoảng min và max
static float clamp(float value, float min, float max)
{
	if (value < min)
		return min;
	if (value > max)
		return max;
	return value;
}
// Hàm này khởi tạo các giá trị ban đầu của PID,  Kp, Ki, Kd và thời gian lấy mẫu 
void PID_Init(PID_t *pid, float Kp, float Ki, float Kd, float sampleTimeS)
{
	if (pid == 0)
		return;

	pid->Kp = Kp;
	pid->Ki = Ki;
	pid->Kd = Kd;
    // Thiết lập giá trị đầu ra tối thiểu và tối đa
	pid->OutMin = 0.0f;
	pid->OutMax = 100.0f;
    // Thiết lập giá trị tích phân và đạo hàm tối đa
	pid->integral = 0.0f;
	pid->lastInput = 0.0f;
    // Thiết lập thời gian lấy mẫu, nếu thời gian lấy mẫu <= 0 thì đặt về 0
	pid->dt = sampleTimeS > 0.0f ? sampleTimeS : 0.0f;
	pid->integralLimit = 100.0f;
	pid->derivativeLimit = 100.0f;
	pid->hasLastInput = false;
}
// Hàm này tính toán giá trị đầu ra của PID dựa trên giá trị đặt và giá trị trả về
float PID_Compute(PID_t *pid, float setvalue, float measurement)
{
    // Kiểm tra các điều kiện hợp lệ, nếu không hợp lệ thì trả về 0.0f
	if (pid == 0 || pid->dt <= 0.0f || pid->OutMin > pid->OutMax)
		return 0.0f;
    // out = Kp * error + Ki * integral + Kd * derivative
	float error = setvalue - measurement; // Sai số
	float integralDelta = pid->Ki * error * pid->dt; // Tích phân
	float nextIntegral = pid->integral + integralDelta; // Đầu ra tích phân tiếp theo
	float derivative = 0.0f; // Đạo hàm

    // Giới hạn giá trị tích phân nếu có giới hạn

	if (pid->integralLimit >= 0.0f)
		nextIntegral = clamp(nextIntegral,
							 -pid->integralLimit,
							 pid->integralLimit);
    // Tính đạo hàm nếu có giá trị đầu vào trước đó
	if (pid->hasLastInput)
	{
		derivative = -pid->Kd * (measurement - pid->lastInput) / pid->dt;
		if (pid->derivativeLimit >= 0.0f)
			derivative = clamp(derivative,
							   -pid->derivativeLimit,
							   pid->derivativeLimit);
	}
    // Tính giá trị đầu ra của PID
	float output = pid->Kp * error + nextIntegral + derivative;

	if ((output > pid->OutMax && integralDelta > 0.0f) ||
		(output < pid->OutMin && integralDelta < 0.0f))
	{
		nextIntegral = pid->integral;
		output = pid->Kp * error + nextIntegral + derivative;
	}

	pid->integral = nextIntegral;
	pid->lastInput = measurement;
	pid->hasLastInput = true;

	return clamp(output, pid->OutMin, pid->OutMax);
}
// Thiết lập giới hạn ngõ ra tường minh
void PID_SetOutputLimits(PID_t *pid, float out_min, float out_max)
{
    if (pid == 0 || out_min >= out_max)
        return;

    pid->OutMin = out_min;
    pid->OutMax = out_max;

    // Giới hạn tích phân tương thích với dải ngõ ra
    float max_limit = fmaxf(fabsf(out_min), fabsf(out_max));
    pid->integralLimit = max_limit;

    // Kẹp lại tích phân nếu đang vượt quá dải mới
    pid->integral = clamp(pid->integral, -pid->integralLimit, pid->integralLimit);
}

// Hàm này reset PID
void PID_reset(PID_t *pid)
{
	if (pid == 0)
		return;

	pid->integral = 0.0f;
	pid->lastInput = 0.0f;
	pid->hasLastInput = false;
}
