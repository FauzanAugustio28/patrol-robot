/**
 * pwm_arduino.h - analogWrite() untuk timer STM32 (HAL), resolusi asli timer.
 *   analogWrite(&htim3, TIM_CHANNEL_1, 2040);   // 0..4080 (ARR+1), 2040 = 50 %
 * Nilai langsung dipakai sebagai compare timer dan dibatasi ke ARR+1.
 */
#ifndef PWM_ARDUINO_H
#define PWM_ARDUINO_H

#include "main.h"

static inline void analogWrite(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t value)
{
    if (!htim) { return; }
    uint32_t top = __HAL_TIM_GET_AUTORELOAD(htim) + 1U;     /* 4080 */
    uint32_t cmp = value;                                    /* 0..4080 */
    if (cmp > top) { cmp = top; }
    __HAL_TIM_SET_COMPARE(htim, channel, cmp);
}

#endif
