#include "motor.h"
#include "pwm_arduino.h"
#include "config.h"

bool Motor::init()
{
    /* Pastikan skala PWM_MAX sesuai ARR timer CubeMX sebelum menyalakan PWM */
    ok_ = (htim_ != nullptr) && ((__HAL_TIM_GET_AUTORELOAD(htim_) + 1U) == (uint32_t)PWM_MAX);
    stop();
    if (!ok_) { return false; }
    HAL_TIM_PWM_Start(htim_, chR_);
    HAL_TIM_PWM_Start(htim_, chL_);
    return true;
}

void Motor::drive(int16_t pwm)
{
    if (!ok_) { return; }
    if (pwm > PWM_MAX)  { pwm = PWM_MAX; }
    if (pwm < -PWM_MAX) { pwm = -PWM_MAX; }

    uint32_t chFwd = reverse_ ? chL_ : chR_;
    uint32_t chBwd = reverse_ ? chR_ : chL_;

    if (pwm > 0) {
        analogWrite(htim_, chBwd, 0);
        analogWrite(htim_, chFwd, (uint16_t)pwm);
    } else if (pwm < 0) {
        analogWrite(htim_, chFwd, 0);
        analogWrite(htim_, chBwd, (uint16_t)(-pwm));
    } else {
        stop();
    }
}

void Motor::stop()
{
    analogWrite(htim_, chR_, 0);
    analogWrite(htim_, chL_, 0);
}

void Motor::testChannel(bool rpwm, uint16_t pwm)
{
    stop();
    if (!ok_) { return; }
    analogWrite(htim_, rpwm ? chR_ : chL_, pwm);
}
