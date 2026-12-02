#include "motor.h"
#include "pwm_arduino.h"
#include "config.h"

void Motor::init()
{
    HAL_TIM_PWM_Start(htim_, chR_);
    HAL_TIM_PWM_Start(htim_, chL_);
    stop();
}

void Motor::drive(int16_t pwm)
{
    if (pwm > PWM_MAX)  { pwm = PWM_MAX; }
    if (pwm < -PWM_MAX) { pwm = -PWM_MAX; }

    uint32_t chFwd = reverse_ ? chL_ : chR_;     /* kanal "maju"   */
    uint32_t chBwd = reverse_ ? chR_ : chL_;     /* kanal "mundur" */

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
    analogWrite(htim_, rpwm ? chR_ : chL_, pwm);
}
