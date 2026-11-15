#ifndef ACS_H
#define ACS_H

#include "main.h"

/**
 * Sensor arus ACS758LCB-050B (dua modul), dibaca ADC1 langsung lewat register
 * Arus positif = mengalir IP+ -> IP- (tegangan output naik di atas offset).
 */
class Acs {
public:
    enum { CH_COUNT = 2 };

    Acs() : ready_(false), tLast_(0) {
        for (int i = 0; i < CH_COUNT; i++) { zeroRaw_[i] = 2048.0f; filtRaw_[i] = 2048.0f; raw_[i] = 0; }
    }

    void init();                 /* aktifkan ADC1, PC2/PC3 mode analog */
    void calibrateZero();        /* panggil saat motor DIAM: simpan offset arus nol */
    void update(uint32_t now);   /* baca rutin tiap ACS_PERIOD_MS (dipanggil dari app_loop) */

    bool     isReady() const        { return ready_; }
    uint16_t raw(int ch) const      { return raw_[ch]; }            /* rata-rata ADC 0..4095 */
    float    amps(int ch) const;                                    /* ampere, bertanda */
    int16_t  centiAmps(int ch) const;                               /* ampere x100, untuk telemetri */

private:
    uint16_t readOnce(uint32_t channel);
    float    readAverage(uint32_t channel, uint32_t samples);

    bool     ready_;
    uint32_t tLast_;
    float    zeroRaw_[CH_COUNT];     /* ADC saat arus nol */
    float    filtRaw_[CH_COUNT];     /* ADC setelah filter */
    uint16_t raw_[CH_COUNT];
};

#endif
