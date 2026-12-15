#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/adc.h"
#include "hardware/watchdog.h"
#include "hardware/structs/watchdog.h"

#include "config.h"
#include "cmd_control.h"
#include "uart_pizero.h"
#include "encoder.h"
#include "imu_bmi088.h"
#include "limit_switch.h"
#include "motor.h"
#include "pid.h"
#include "pressure_sensor_adc.h"
#include "robot_init.h"

#define PIN_PWM_CLEAN           18
#define CLEAN_PWM_FREQ_HZ       20000
#define MAGIC_SCRATCH_ACTIVE    0x5A5A5A5A
#define VACUUM_SETPOINT_KPA     -7.5f
#define VACUUM_SAFE_LIMIT_KPA   -6.5f
#define MAX_TRACK_RPM           42.0f

SharedControlData_t data_shared = {0};

const boot_pins_t den_coi_nut = {
    .pin_led_yellow = PIN_LED_YELLOW,
    .pin_led_red    = PIN_LED_RED,
    .pin_buzzer     = PIN_BUZZER,
    .pin_start      = PIN_START
};

static Motor_HBridge_t motor_trai;
static Motor_HBridge_t motor_phai;
static Vacuum_Motor_t  quat_hut;
static Encoder_t       enc_trai;
static Encoder_t       enc_phai;

static PID_t pid_trai;
static PID_t pid_phai;
static PID_t pid_pump;

static uint slice_clean;
static uint chan_clean;
static uint32_t wrap_clean;

static volatile bool system_stop_flag = false;
static volatile bool clean_btn_state = false;
static volatile bool clean_manual_mode = false;
static volatile uint8_t clean_manual_pwm = 100;

static void clean_motor_init(void) {
    gpio_set_function(PIN_PWM_CLEAN, GPIO_FUNC_PWM);
    slice_clean = pwm_gpio_to_slice_num(PIN_PWM_CLEAN);
    chan_clean = pwm_gpio_to_channel(PIN_PWM_CLEAN);

    uint32_t clk = 125000000;
    uint32_t div = 1;
    wrap_clean = (clk / CLEAN_PWM_FREQ_HZ) - 1;
    while (wrap_clean > 65535) {
        div++;
        wrap_clean = (clk / (CLEAN_PWM_FREQ_HZ * div)) - 1;
    }

    pwm_set_clkdiv(slice_clean, (float)div);
    pwm_set_wrap(slice_clean, wrap_clean);
    pwm_set_chan_level(slice_clean, chan_clean, 0);
    pwm_set_enabled(slice_clean, true);
}

static void clean_motor_set_pwm(float duty_pct) {
    if (duty_pct < 0.0f) duty_pct = 0.0f;
    if (duty_pct > 100.0f) duty_pct = 100.0f;
    uint32_t level = (uint32_t)((duty_pct / 100.0f) * (float)wrap_clean);
    pwm_set_chan_level(slice_clean, chan_clean, level);
}

static void gpio_global_irq_handler(uint gpio, uint32_t events) {
    encoder_handle_irq(gpio, events);
    limit_switch_handle_irq(gpio, events);
}

static void on_edge_touched(uint8_t switch_id) {
    (void)switch_id;
    data_shared.is_edge_hit = true;
    motor_hbridge_brake(&motor_trai);
    motor_hbridge_brake(&motor_phai);
    clean_motor_set_pwm(0.0f);
}

static void khoi_tao_ngoai_vi_chung(void) {
    boot_manager_init_pins(&den_coi_nut);

    gpio_init(PIN_PI_ZERO_READY);
    gpio_set_dir(PIN_PI_ZERO_READY, GPIO_IN);
    gpio_pull_up(PIN_PI_ZERO_READY);

    motor_hbridge_init(&motor_trai, PIN_PWM_FORWARD_LEFT, PIN_PWM_REVERSE_LEFT, MOTOR_PWM_FREQ_HZ);
    motor_hbridge_init(&motor_phai, PIN_PWM_FORWARD_RIGHT, PIN_PWM_REVERSE_RIGHT, MOTOR_PWM_FREQ_HZ);
    motor_hbridge_stop(&motor_trai);
    motor_hbridge_stop(&motor_phai);

    vacuum_motor_init(&quat_hut, PIN_PWM_PUMP, VACUUM_PWM_FREQ_HZ, PIN_UNUSED, VACUUM_POLE_PAIRS);
    clean_motor_init();
    clean_motor_set_pwm(0.0f);

    Encoder_init(&enc_trai, PIN_ENC_A_LEFT, ENCODER_PPR_LEFT);
    Encoder_init(&enc_phai, PIN_ENC_A_RIGHT, ENCODER_PPR_RIGHT);

    const uint8_t lsw_pins[4] = LIMIT_SWITCH_PINS;
    limit_switch_init(lsw_pins, on_edge_touched);

    gpio_set_irq_enabled_with_callback(PIN_ENC_A_LEFT, GPIO_IRQ_EDGE_RISE, true, &gpio_global_irq_handler);
    gpio_set_irq_enabled(PIN_ENC_A_RIGHT, GPIO_IRQ_EDGE_RISE, true);
    for (int i = 0; i < 4; i++) {
        gpio_set_irq_enabled(lsw_pins[i], GPIO_IRQ_EDGE_FALL, true);
    }

    PID_Init(&pid_trai, KP_LEFT, KI_LEFT, KD_LEFT, SAMPLE_TIME_PID_S);
    PID_SetOutputLimits(&pid_trai, -100.0f, 100.0f);

    PID_Init(&pid_phai, KP_RIGHT, KI_RIGHT, KD_RIGHT, SAMPLE_TIME_PID_S);
    PID_SetOutputLimits(&pid_phai, -100.0f, 100.0f);

    PID_Init(&pid_pump, 3.5f, 12.0f, 0.2f, SAMPLE_TIME_PID_S);
    PID_SetOutputLimits(&pid_pump, GIOI_HAN_DUOI_PWM_PUMP, 100.0f);
}

static void thuc_hien_tu_hanh_thu_hoi(void) {
    clean_motor_set_pwm(0.0f);
    gpio_put(PIN_LED_YELLOW, 1);

    uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    gpio_put(PIN_BUZZER, ((now_ms / 250) % 2) == 0);

    float goc_lech = data_shared.tilt_roll;

    if (fabsf(goc_lech) > 5.0f) {
        float toc_do_xoay = (goc_lech > 0.0f) ? 14.0f : -14.0f;
        float out_l = PID_Compute(&pid_trai, toc_do_xoay, data_shared.act_rpm_trai);
        float out_r = PID_Compute(&pid_phai, -toc_do_xoay, data_shared.act_rpm_phai);
        motor_set_speed(&motor_trai, out_l);
        motor_set_speed(&motor_phai, out_r);
        return;
    }

    if (limit_switch_is_touched() || data_shared.is_edge_hit) {
        data_shared.is_edge_hit = true;
        motor_hbridge_brake(&motor_trai);
        motor_hbridge_brake(&motor_phai);
        PID_reset(&pid_trai);
        PID_reset(&pid_phai);
        return;
    }

    float v_xuong = -12.0f;
    float bu_huong = goc_lech * 0.6f;
    float out_l = PID_Compute(&pid_trai, v_xuong + bu_huong, data_shared.act_rpm_trai);
    float out_r = PID_Compute(&pid_phai, v_xuong - bu_huong, data_shared.act_rpm_phai);
    motor_set_speed(&motor_trai, out_l);
    motor_set_speed(&motor_phai, out_r);
}

static void core1_entry(void) {
    absolute_time_t next_wake = get_absolute_time();

    while (true) {
        next_wake = delayed_by_ms(next_wake, CONTROL_LOOP_DT_MS);

        float p_kpa = pressure_sensor_read_kpa();
        bool edge_now = limit_switch_is_touched();
        float rpm_l = Encoder_to_rpm(&enc_trai, SAMPLE_TIME_PID_S);
        float rpm_r = Encoder_to_rpm(&enc_phai, SAMPLE_TIME_PID_S);

        data_shared.chamber_p_kpa = p_kpa;
        data_shared.is_edge_hit   = edge_now;
        data_shared.act_rpm_trai  = rpm_l;
        data_shared.act_rpm_phai  = rpm_r;

        if (system_stop_flag || data_shared.emergency_stop) {
            motor_hbridge_stop(&motor_trai);
            motor_hbridge_stop(&motor_phai);
            clean_motor_set_pwm(0.0f);
            vacuum_stop(&quat_hut);
            data_shared.pump_pwm = 0;
            break;
        }

        if (p_kpa > VACUUM_SAFE_LIMIT_KPA) {
            data_shared.vacuum_safe = false;
            motor_hbridge_brake(&motor_trai);
            motor_hbridge_brake(&motor_phai);
            clean_motor_set_pwm(0.0f);
            vacuum_set_power(&quat_hut, 100.0f);
            data_shared.pump_pwm = 100;
            gpio_put(PIN_LED_RED, 1);
            gpio_put(PIN_BUZZER, 1);
            PID_reset(&pid_trai);
            PID_reset(&pid_phai);
        } else {
            data_shared.vacuum_safe = true;
            gpio_put(PIN_LED_RED, 0);

            float pwm_quat_cmd = 0.0f;
            if (data_shared.manual_pump_mode) {
                pwm_quat_cmd = (float)data_shared.manual_pump_pwm;
                if (pwm_quat_cmd < GIOI_HAN_DUOI_PWM_PUMP) {
                    pwm_quat_cmd = GIOI_HAN_DUOI_PWM_PUMP;
                }
            } else {
                pwm_quat_cmd = PID_Compute(&pid_pump, -VACUUM_SETPOINT_KPA, -p_kpa);
            }
            vacuum_set_power(&quat_hut, pwm_quat_cmd);
            data_shared.pump_pwm = (uint8_t)pwm_quat_cmd;

            if (!data_shared.is_connected) {
                thuc_hien_tu_hanh_thu_hoi();
            } else {
                gpio_put(PIN_LED_YELLOW, 0);
                gpio_put(PIN_BUZZER, 0);

                if (clean_btn_state) {
                    float pwm_choi = clean_manual_mode ? (float)clean_manual_pwm : 100.0f;
                    clean_motor_set_pwm(pwm_choi);
                } else {
                    clean_motor_set_pwm(0.0f);
                }

                TrackVelocity_t van_toc = dieukhien_visai_robot(data_shared.joy_x, data_shared.joy_y);
                float target_l = van_toc.left_target * MAX_TRACK_RPM;
                float target_r = van_toc.right_target * MAX_TRACK_RPM;

                if (edge_now && (target_l > 0.0f || target_r > 0.0f)) {
                    target_l = 0.0f;
                    target_r = 0.0f;
                }

                data_shared.set_rpm_trai = target_l;
                data_shared.set_rpm_phai = target_r;

                if (fabsf(target_l) < 0.5f && fabsf(target_r) < 0.5f) {
                    motor_hbridge_brake(&motor_trai);
                    motor_hbridge_brake(&motor_phai);
                    PID_reset(&pid_trai);
                    PID_reset(&pid_phai);
                } else {
                    float out_l = PID_Compute(&pid_trai, target_l, rpm_l);
                    float out_r = PID_Compute(&pid_phai, target_r, rpm_r);
                    motor_set_speed(&motor_trai, out_l);
                    motor_set_speed(&motor_phai, out_r);
                }
            }
        }

        sleep_until(next_wake);
    }
}

static void core0_loop(void) {
    RemoteCommand_t rx_cmd;
    RobotFeedback_t tx_fb;

    uint32_t last_rf_ms   = to_ms_since_boot(get_absolute_time());
    uint32_t last_50ms    = last_rf_ms;
    uint32_t hold_stop_ms = 0;

    while (true) {
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());

        if (uart_comm_receive_command(&rx_cmd)) {
            last_rf_ms = now_ms;
            data_shared.is_connected     = true;
            data_shared.joy_x            = rx_cmd.joy_x;
            data_shared.joy_y            = rx_cmd.joy_y;
            data_shared.btn_emergency    = rx_cmd.btn_emergency;
            data_shared.btn_pump_off     = rx_cmd.btn_pump_off;
            data_shared.btn_pump_water   = rx_cmd.btn_pump_water;
            data_shared.manual_pump_mode = rx_cmd.manual_pump_mode;
            data_shared.manual_pump_pwm  = rx_cmd.manual_pump_pwm;

            clean_btn_state   = rx_cmd.btn_clean_motor;
            clean_manual_mode = rx_cmd.manual_clean_mode;
            clean_manual_pwm  = rx_cmd.manual_clean_pwm;

            if (rx_cmd.btn_emergency) {
                data_shared.emergency_stop = true;
                system_stop_flag = true;
            }
        } else {
            if ((now_ms - last_rf_ms) > RF_WATCHDOG_TIMEOUT_MS) {
                data_shared.is_connected = false;
                clean_btn_state = false;
            }
        }

        bool robot_dung_an_toan = (fabsf(data_shared.act_rpm_trai) < 1.0f) &&
                                  (fabsf(data_shared.act_rpm_phai) < 1.0f);

        if (data_shared.btn_pump_off && robot_dung_an_toan) {
            if (hold_stop_ms == 0) {
                hold_stop_ms = now_ms;
            } else if ((now_ms - hold_stop_ms) >= 2000) {
                system_stop_flag = true;
                watchdog_hw->scratch[0] = 0;
                sleep_ms(50);
                vacuum_stop(&quat_hut);
                clean_motor_set_pwm(0.0f);
                gpio_put(PIN_LED_YELLOW, 0);
                gpio_put(PIN_LED_RED, 0);
                gpio_put(PIN_BUZZER, 0);
                while (true) {
                    tight_loop_contents();
                }
            }
        } else {
            hold_stop_ms = 0;
        }

        if ((now_ms - last_50ms) >= TIME_READ_IMU) {
            last_50ms = now_ms;

            Giatoc_t acc = imu_read_accel_all();
            if (!isnan(acc.x) && !isnan(acc.y) && !isnan(acc.z)) {
                float pitch = atan2f(-acc.x, sqrtf(acc.y * acc.y + acc.z * acc.z)) * (180.0f / (float)M_PI);
                float roll  = atan2f(acc.y, acc.z) * (180.0f / (float)M_PI);
                data_shared.tilt_pitch = pitch;
                data_shared.tilt_roll  = roll;
            }

            float clean_rpm_est = clean_btn_state ? (clean_manual_mode ? (float)clean_manual_pwm * 1.5f : 150.0f) : 0.0f;

            protocol_create_feedback(
                &tx_fb,
                data_shared.chamber_p_kpa,
                data_shared.tilt_pitch,
                data_shared.tilt_roll,
                clean_rpm_est,
                data_shared.pump_pwm,
                data_shared.vacuum_safe,
                data_shared.is_edge_hit
            );
            uart_comm_send_feedback(&tx_fb);
        }

        sleep_ms(1);
    }
}

int main(void) {
    stdio_init_all();

    bool is_hot_reset = (watchdog_hw->scratch[0] == MAGIC_SCRATCH_ACTIVE);

    khoi_tao_ngoai_vi_chung();
    uart_comm_init(UART_PIZERO_ID, UART_PIZERO_BAUD, PIN_PICO_UART_TX, PIN_PICO_UART_RX);

    bool imu_ok = i2c_imu_prepare(i2c0, PIN_BMI088_SDA, PIN_BMI088_SCL, BMI088_ACCEL_ADDR, BMI088_GYRO_ADDR);
    bool press_ok = pressure_sensor_init(
        PIN_PRESSURE_ADC,
        PRESSURE_VREF_ACTUAL,
        PRESSURE_V_OFFSET,
        PRESSURE_FILTER_ENABLE,
        PRESSURE_SAMPLE_COUNT,
        PRESSURE_SAMPLE_DELAY_US
    );

    if (is_hot_reset) {
        vacuum_set_power(&quat_hut, 65.0f);
        data_shared.pump_pwm = 65;
        system_stop_flag = false;

        RemoteCommand_t test_cmd;
        uint32_t t0 = to_ms_since_boot(get_absolute_time());
        bool got_rf = false;
        while ((to_ms_since_boot(get_absolute_time()) - t0) < 300) {
            if (uart_comm_receive_command(&test_cmd)) {
                got_rf = true;
                break;
            }
            sleep_ms(5);
        }
        data_shared.is_connected = got_rf;
    } else {
        vacuum_set_power(&quat_hut, 0.0f);
        data_shared.pump_pwm = 0;

        while (true) {
            bool pizero_ok = (gpio_get(PIN_PI_ZERO_READY) == 0);
            if (imu_ok && press_ok && pizero_ok) {
                gpio_put(PIN_LED_RED, 0);
                gpio_put(PIN_BUZZER, 0);
                break;
            }
            gpio_put(PIN_LED_RED, 1);
            gpio_put(PIN_BUZZER, 1);
            sleep_ms(200);
            gpio_put(PIN_BUZZER, 0);
            sleep_ms(200);
        }

        gpio_put(PIN_LED_YELLOW, 1);
        while (gpio_get(PIN_START) != 0) {
            sleep_ms(10);
        }

        float pwm_moi = 45.0f;
        while (true) {
            vacuum_set_power(&quat_hut, pwm_moi);
            data_shared.pump_pwm = (uint8_t)pwm_moi;
            float p_now = pressure_sensor_read_kpa();
            data_shared.chamber_p_kpa = p_now;

            if (p_now <= VACUUM_TARGET_DELTA_KPA) {
                break;
            }
            if (pwm_moi < 100.0f) {
                pwm_moi += 1.5f;
            }
            sleep_ms(20);
        }

        vacuum_set_power(&quat_hut, 52.0f);
        data_shared.pump_pwm = 52;
        watchdog_hw->scratch[0] = MAGIC_SCRATCH_ACTIVE;
        data_shared.is_connected = true;
        system_stop_flag = false;
        gpio_put(PIN_LED_YELLOW, 0);
    }

    multicore_launch_core1(core1_entry);
    core0_loop();

    return 0;
}