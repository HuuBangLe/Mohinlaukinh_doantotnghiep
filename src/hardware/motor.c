#include "hardware/motor.h"
#include <math.h>
#include "hardware/pwm.h"
#include "hardware/clocks.h"

#define PWM_WRAP_VAL 999U
#define PIN_UNUSED 255
static bool configure_pwm_pin(uint pin, uint32_t freq_hz, uint *slice_out, uint *chan_out) {
    if (pin > 28) return false;

    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin);
    uint chan = pwm_gpio_to_channel(pin);

    uint32_t sys_clk = clock_get_hz(clk_sys);
    float div = (float)sys_clk / ((float)freq_hz * (PWM_WRAP_VAL + 1U));
    if (div < 1.0f || div > 255.9375f) return false;

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, div);
    pwm_config_set_wrap(&cfg, PWM_WRAP_VAL);
    pwm_init(slice, &cfg, true);
    pwm_set_chan_level(slice, chan, 0);

    *slice_out = slice;
    *chan_out = chan;
    return true;
}

bool motor_hbridge_init(Motor_HBridge_t *motor, uint8_t pin_fwd, uint8_t pin_rev, uint32_t frequency_hz) {
    if (motor == NULL || frequency_hz == 0) return false;

    motor->pin_fwd = pin_fwd;
    motor->pin_rev = pin_rev;
    motor->frequency_hz = frequency_hz;
    motor->duty_cycle = 0.0f;

    if (!configure_pwm_pin(pin_fwd, frequency_hz, &motor->slice_fwd, &motor->chan_fwd)) return false;
    if (!configure_pwm_pin(pin_rev, frequency_hz, &motor->slice_rev, &motor->chan_rev)) return false;

    motor_hbridge_stop(motor);
    return true;
}

void motor_set_speed(Motor_HBridge_t *motor, float duty_cycle) {
    if (motor == NULL) return;

    if (duty_cycle > 100.0f) duty_cycle = 100.0f;
    if (duty_cycle < -100.0f) duty_cycle = -100.0f;

    motor->duty_cycle = duty_cycle;
    uint16_t pwm_level = (uint16_t)(roundf(fabsf(duty_cycle) * 10.0f));
    if (pwm_level > (PWM_WRAP_VAL + 1U)) {
        pwm_level = PWM_WRAP_VAL + 1U;
    }

    if (duty_cycle > 0.0f) {
        pwm_set_chan_level(motor->slice_rev, motor->chan_rev, 0);
        pwm_set_chan_level(motor->slice_fwd, motor->chan_fwd, pwm_level);
    } else if (duty_cycle < 0.0f) {
        pwm_set_chan_level(motor->slice_fwd, motor->chan_fwd, 0);
        pwm_set_chan_level(motor->slice_rev, motor->chan_rev, pwm_level);
    } else {
        motor_hbridge_stop(motor);
    }
}

void motor_hbridge_stop(Motor_HBridge_t *motor) {
    if (motor == NULL) return;
    motor->duty_cycle = 0.0f;
    pwm_set_chan_level(motor->slice_fwd, motor->chan_fwd, 0);
    pwm_set_chan_level(motor->slice_rev, motor->chan_rev, 0);
}

void motor_hbridge_brake(Motor_HBridge_t *motor) {
    if (motor == NULL) return;
    motor->duty_cycle = 0.0f;
    pwm_set_chan_level(motor->slice_fwd, motor->chan_fwd, PWM_WRAP_VAL + 1U);
    pwm_set_chan_level(motor->slice_rev, motor->chan_rev, PWM_WRAP_VAL + 1U);
}

bool vacuum_motor_init(Vacuum_Motor_t *vac, uint8_t pin_pwm, uint32_t pwm_freq_hz, uint8_t pin_fg, uint8_t pole_pairs) {
    if (vac == NULL || pin_pwm > 28) {
        return false;
    }

    vac->pin_pwm = pin_pwm;
    vac->current_rpm = 0.0f;

    // 1. Cấu hình chân xuất xung PWM
    if (!configure_pwm_pin(pin_pwm, pwm_freq_hz, &vac->slice_pwm, &vac->chan_pwm)) {
        return false;
    }

    // 2. Kiểm tra nếu có dùng chân FG thì mới cấu hình bộ đếm PWM
    if (pin_fg != PIN_UNUSED && pin_fg <= 28) {
        // RP2040 chỉ đếm xung ngõ vào trên kênh B (các chân GPIO lẻ: 1, 3, 5, 7,...)
        if (pin_fg % 2 == 0 || pole_pairs == 0) {
            return false;
        }

        vac->pin_fg = pin_fg;
        vac->pole_pairs = pole_pairs;
        vac->last_time_us = time_us_32();

        vac->slice_fg = (uint8_t)pwm_gpio_to_slice_num(pin_fg);
        gpio_set_function(pin_fg, GPIO_FUNC_PWM);
        gpio_pull_up(pin_fg);

        pwm_config cfg_fg = pwm_get_default_config();
        pwm_config_set_clkdiv_mode(&cfg_fg, PWM_DIV_B_RISING);
        pwm_config_set_wrap(&cfg_fg, 0xFFFF);
        pwm_init(vac->slice_fg, &cfg_fg, true);
        pwm_set_counter(vac->slice_fg, 0);
    } else {
        vac->pin_fg = PIN_UNUSED;
        vac->pole_pairs = 0;
    }

    vacuum_stop(vac);
    return true;
}

void vacuum_set_power(Vacuum_Motor_t *vac, float duty_percent) {
    if (vac == NULL) return;
    if (duty_percent < 0.0f) duty_percent = 0.0f;
    if (duty_percent > 100.0f) duty_percent = 100.0f;

    uint16_t level = (uint16_t)(roundf(duty_percent * 10.0f));
    if (level > (PWM_WRAP_VAL + 1U)) {
        level = PWM_WRAP_VAL + 1U;
    }

    pwm_set_chan_level(vac->slice_pwm, vac->chan_pwm, level);
}

void vacuum_stop(Vacuum_Motor_t *vac) {
    if (vac == NULL) return;
    pwm_set_chan_level(vac->slice_pwm, vac->chan_pwm, 0);
}

float vacuum_get_rpm(Vacuum_Motor_t *vac) {
    if (vac == NULL || vac->pole_pairs == 0) return 0.0f;

    uint32_t now = time_us_32();
    uint32_t dt_us = now - vac->last_time_us;
    if (dt_us < 5000) return vac->current_rpm;

    uint16_t pulses = pwm_get_counter(vac->slice_fg);
    pwm_set_counter(vac->slice_fg, 0);
    vac->last_time_us = now;

    vac->current_rpm = ((float)pulses * 60000000.0f) / ((float)dt_us * (float)vac->pole_pairs);
    return vac->current_rpm;
}

uint32_t vacuum_get_fg_frequency(Vacuum_Motor_t *vac) {
    if (vac == NULL || vac->pole_pairs == 0) return 0;
    return (uint32_t)roundf((vac->current_rpm * (float)vac->pole_pairs) / 60.0f);
}
