#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

/** Satu motor DC + driver BTS7960: RPWM = maju, LPWM = mundur. */
class Motor {
public:
    Motor(TIM_HandleTypeDef *htim, uint32_t chR, uint32_t chL, bool reverse)
        : htim_(htim), chR_(chR), chL_(chL), reverse_(reverse), ok_(false) {}

    bool init();                 /* false jika ARR + 1 != PWM_MAX (PWM tidak di-start) */
    void drive(int16_t pwm);     /* -PWM_MAX..+PWM_MAX : + maju, - mundur, 0 stop */
    void stop();
    void testChannel(bool rpwm, uint16_t pwm);   /* tes: hanya SATU kanal fisik (abaikan reverse) */

private:
    TIM_HandleTypeDef *htim_;
    uint32_t chR_, chL_;
    bool     reverse_;
    bool     ok_;
};

#endif
