#pragma once
#include "driver/ledc.h"
#include "esp_err.h"

// GPIO mapping and PWM routines from the course motor_teleop example.
namespace {
// Motor GPIO
#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15


// LEDC
constexpr ledc_mode_t MOTOR_LEDC_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t MOTOR_LEDC_TIMER = LEDC_TIMER_0;
constexpr ledc_timer_bit_t MOTOR_PWM_RESOLUTION = LEDC_TIMER_8_BIT;
constexpr uint32_t MOTOR_PWM_FREQUENCY = 5000;


constexpr ledc_channel_t FR_IN1_CH = LEDC_CHANNEL_0;
constexpr ledc_channel_t FR_IN2_CH = LEDC_CHANNEL_1;
constexpr ledc_channel_t FL_IN1_CH = LEDC_CHANNEL_2;
constexpr ledc_channel_t FL_IN2_CH = LEDC_CHANNEL_3;
constexpr ledc_channel_t RR_IN1_CH = LEDC_CHANNEL_4;
constexpr ledc_channel_t RR_IN2_CH = LEDC_CHANNEL_5;
constexpr ledc_channel_t RL_IN1_CH = LEDC_CHANNEL_6;
constexpr ledc_channel_t RL_IN2_CH = LEDC_CHANNEL_7;


void set_pwm(ledc_channel_t channel, uint32_t duty) {
    if (duty > 255) {
        duty = 255;
    }

    ESP_ERROR_CHECK(
        ledc_set_duty(
            MOTOR_LEDC_MODE,
            channel,
            duty));

    ESP_ERROR_CHECK(
        ledc_update_duty(
            MOTOR_LEDC_MODE,
            channel));
}


void set_motor(ledc_channel_t in1, ledc_channel_t in2, int speed) {
    set_pwm(in1, 0);
    set_pwm(in2, 0);

    if (speed > 0) {
        set_pwm(in1, static_cast<uint32_t>(speed));
    }
    else if (speed < 0) {
        set_pwm(in2, static_cast<uint32_t>(-speed));
    }
}


void set_left_motors(int speed) {
    set_motor(FL_IN1_CH, FL_IN2_CH, speed);
    set_motor(RL_IN1_CH, RL_IN2_CH, speed);
}


void set_right_motors(int speed) {
    set_motor(FR_IN1_CH, FR_IN2_CH, speed);
    set_motor(RR_IN1_CH, RR_IN2_CH, speed);
}


void drive(int left_speed, int right_speed) {
    set_left_motors(left_speed);
    set_right_motors(right_speed);
}


void stop_motors() {
    drive(0, 0);
}


void motor_init() {
    ledc_timer_config_t timer_config = {};

    timer_config.speed_mode = MOTOR_LEDC_MODE;
    timer_config.timer_num = MOTOR_LEDC_TIMER;
    timer_config.duty_resolution = MOTOR_PWM_RESOLUTION;
    timer_config.freq_hz = MOTOR_PWM_FREQUENCY;
    timer_config.clk_cfg = LEDC_AUTO_CLK;

    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    struct MotorChannel {
        int gpio;
        ledc_channel_t channel;
    };


    const MotorChannel motor_channels[] = {
        {FR_IN1, FR_IN1_CH},
        {FR_IN2, FR_IN2_CH},
        {FL_IN1, FL_IN1_CH},
        {FL_IN2, FL_IN2_CH},
        {RR_IN1, RR_IN1_CH},
        {RR_IN2, RR_IN2_CH},
        {RL_IN1, RL_IN1_CH},
        {RL_IN2, RL_IN2_CH}
    };


    for (const auto &motor : motor_channels) {
        ledc_channel_config_t config = {};

        config.gpio_num = motor.gpio;
        config.speed_mode = MOTOR_LEDC_MODE;
        config.channel = motor.channel;
        config.intr_type = LEDC_INTR_DISABLE;
        config.timer_sel = MOTOR_LEDC_TIMER;
        config.duty = 0;
        config.hpoint = 0;

        ESP_ERROR_CHECK(ledc_channel_config(&config));
    }
}


}  // namespace
