#include "encoder.h"

/* index = (prev << 2) | cur ; state = (A << 1) | B ; A mendahului B -> +1 */
static const int8_t kQuadTable[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

static Encoder *g_swEnc[4];
static uint8_t  g_swEncCount = 0;

void Encoder::initHw(TIM_HandleTypeDef *htim, bool invert)
{
    htim_ = htim; invert_ = invert; sw_ = false;
    total_ = 0;
    last16_ = 0;
    if (htim_) {
        __HAL_TIM_SET_COUNTER(htim_, 0);
        HAL_TIM_Encoder_Start(htim_, TIM_CHANNEL_ALL);
    }
}

void Encoder::initSw(GPIO_TypeDef *port, uint16_t pinA, uint16_t pinB, bool invert)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    port_ = port; pinA_ = pinA; pinB_ = pinB; invert_ = invert; sw_ = true;
    prev_ = (uint8_t)(((port->IDR & pinA) ? 2U : 0U) | ((port->IDR & pinB) ? 1U : 0U));
    swCount_ = 0;
    if (g_swEncCount < 4U) { g_swEnc[g_swEncCount++] = this; }
    __DMB();
    if (!primask) { __enable_irq(); }
}

int32_t Encoder::count()
{
    int32_t c;
    if (sw_) {
        c = swCount_;
    } else if (htim_) {
        const uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(htim_);
        const int16_t  d   = (int16_t)(uint16_t)(now - last16_);   /* tahan overflow 16-bit */
        last16_ = now;
        total_ += d;
        c = total_;
    } else {
        c = 0;
    }
    return invert_ ? -c : c;
}

void Encoder::onEdge()
{
    const uint8_t cur = (uint8_t)(((port_->IDR & pinA_) ? 2U : 0U) | ((port_->IDR & pinB_) ? 1U : 0U));
    swCount_ += kQuadTable[((uint8_t)(prev_ << 2)) | cur];
    prev_ = cur;
}

void Encoder::dispatchExti(uint16_t pin)
{
    for (uint8_t i = 0; i < g_swEncCount; i++) {
        Encoder *e = g_swEnc[i];
        if (pin == e->pinA_ || pin == e->pinB_) { e->onEdge(); }
    }
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    Encoder::dispatchExti(GPIO_Pin);
}
