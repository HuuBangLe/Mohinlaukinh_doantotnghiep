#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"

typedef struct {
    uint8_t pin_fwd;
    uint8_t pin_rev;
    uint slice_fwd;
    uint chan_fwd;
    uint slice_rev;
    uint chan_rev;
    uint32_t frequency_hz;
    float duty_cycle;
} Motor_HBridge_t;

bool motor_hbridge_init(Motor_HBridge_t *motor, uint8_t pin_fwd, uint8_t pin_rev, uint32_t frequency_hz);
void motor_set_speed(Motor_HBridge_t *motor, float duty_cycle);
void motor_hbridge_stop(Motor_HBridge_t *motor);
void motor_hbridge_brake(Motor_HBridge_t *motor);

typedef struct {
    uint8_t pin_pwm;
    uint slice_pwm;
    uint chan_pwm;

    uint8_t pin_fg;
    uint8_t slice_fg;
    uint8_t pole_pairs;
    uint32_t last_time_us;
    float current_rpm;
} Vacuum_Motor_t;

bool vacuum_motor_init(Vacuum_Motor_t *vac, uint8_t pin_pwm, uint32_t pwm_freq_hz, uint8_t pin_fg, uint8_t pole_pairs);
void vacuum_set_power(Vacuum_Motor_t *vac, float duty_percent);
void vacuum_stop(Vacuum_Motor_t *vac);
float vacuum_get_rpm(Vacuum_Motor_t *vac);
uint32_t vacuum_get_fg_frequency(Vacuum_Motor_t *vac);

#endif // MOTOR_H