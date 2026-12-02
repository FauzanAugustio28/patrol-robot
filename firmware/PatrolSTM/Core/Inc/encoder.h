#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

/**
 * Encoder quadrature x4.
 *  initHw(): pakai timer mode encoder yang sudah di-setup CubeMX (TIM1 / TIM8)
 *  initSw(): decode software dari interrupt EXTI (pin sudah di-setup CubeMX)
 */
class Encoder {
public:
    Encoder() : htim_(nullptr), port_(nullptr), pinA_(0), pinB_(0), invert_(false),
                sw_(false), total_(0), last16_(0), swCount_(0), prev_(0) {}

    void initHw(TIM_HandleTypeDef *htim, bool invert);
    void initSw(GPIO_TypeDef *port, uint16_t pinA, uint16_t pinB, bool invert);

    int32_t count();             /* total hitungan bertanda; panggil rutin */

    void onEdge();               /* dipanggil dari ISR EXTI */
    static void dispatchExti(uint16_t pin);

private:
    TIM_HandleTypeDef *htim_;
    GPIO_TypeDef *port_;
    uint16_t pinA_, pinB_;
    bool     invert_, sw_;
    int32_t  total_;
    uint16_t last16_;
    volatile int32_t swCount_;
    uint8_t  prev_;
};

#endif
