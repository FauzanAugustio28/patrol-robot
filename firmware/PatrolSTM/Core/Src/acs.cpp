/*
 * acs.cpp
 *
 *  Created on: Nov 11, 2026
 *      Author: august
 */

#include "acs.h"
#include "config.h"

static const uint32_t kChannel[Acs::CH_COUNT] = { 12U, 13U };   /* PC2 = IN12, PC3 = IN13 */
static const bool     kInvert[Acs::CH_COUNT]  = { ACS1_INVERT, ACS2_INVERT };

void Acs::init()
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    GPIO_InitTypeDef g{};
    g.Pin  = GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);

    /* Clock ADC = PCLK2 / 4 = 21 MHz (batas 36 MHz) */
    ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;

    ADC1->CR1   = 0U;                                   /* 12 bit, tanpa scan */
    ADC1->CR2   = 0U;                                   /* single conversion, data rata kanan */
    ADC1->SQR1  = 0U;                                   /* 1 konversi per urutan */
    ADC1->SMPR1 = (6U << (3U * (12U - 10U))) |          /* 144 siklus: sumber ~ kOhm masih akurat */
                  (6U << (3U * (13U - 10U)));
    ADC1->CR2  |= ADC_CR2_ADON;
    HAL_Delay(2);                                       /* waktu stabil ADC */
    ready_ = true;
}

uint16_t Acs::readOnce(uint32_t channel)
{
    ADC1->SQR3 = channel;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t guard = 100000U;
    while (((ADC1->SR & ADC_SR_EOC) == 0U) && (--guard > 0U)) { }
    return (uint16_t)(ADC1->DR & 0x0FFFU);              /* membaca DR menghapus flag EOC */
}

float Acs::readAverage(uint32_t channel, uint32_t samples)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < samples; i++) { sum += readOnce(channel); }
    return (float)sum / (float)samples;
}

void Acs::calibrateZero()
{
    if (!ready_) { return; }
    for (int i = 0; i < CH_COUNT; i++) {
        zeroRaw_[i] = readAverage(kChannel[i], ACS_CAL_SAMPLES);
        filtRaw_[i] = zeroRaw_[i];
        raw_[i]     = (uint16_t)(zeroRaw_[i] + 0.5f);
    }
}

void Acs::update(uint32_t now)
{
    if (!ready_ || (now - tLast_) < ACS_PERIOD_MS) { return; }
    tLast_ = now;
    for (int i = 0; i < CH_COUNT; i++) {
        float avg   = readAverage(kChannel[i], ACS_SAMPLES);   /* rata-rata menekan riak PWM 20 kHz */
        filtRaw_[i] += ACS_FILTER_ALPHA * (avg - filtRaw_[i]);
        raw_[i]      = (uint16_t)(filtRaw_[i] + 0.5f);
    }
}

float Acs::amps(int ch) const
{
    if (ch < 0 || ch >= CH_COUNT) { return 0.0f; }
    float mv = (filtRaw_[ch] - zeroRaw_[ch]) * (ACS_VREF_MV / 4095.0f) * ACS_DIV_RATIO;
    float a  = mv / ACS_SENS_MV_PER_A;
    return kInvert[ch] ? -a : a;
}

int16_t Acs::centiAmps(int ch) const
{
    if (ch < 0 || ch >= CH_COUNT) { return 0; }
    float c = amps(ch) * 100.0f;
    if (c >  32000.0f) { c =  32000.0f; }
    if (c < -32000.0f) { c = -32000.0f; }
    return (int16_t)(c + (c >= 0.0f ? 0.5f : -0.5f));
}
