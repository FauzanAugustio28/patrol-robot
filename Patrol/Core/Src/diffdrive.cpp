#include "diffdrive.h"
#include "config.h"

static int16_t absi(int16_t x) { return x < 0 ? (int16_t)-x : x; }

void DiffDrive::setVelocity(int16_t v, int16_t w)
{
    int16_t l = (int16_t)(v - w);
    int16_t r = (int16_t)(v + w);
    int16_t m = absi(l) > absi(r) ? absi(l) : absi(r);
    if (m > PWM_MAX) {                       /* skala agar rasio belok tetap */
        l = (int16_t)((l * PWM_MAX) / m);
        r = (int16_t)((r * PWM_MAX) / m);
    }
    leftTgt_  = l;
    rightTgt_ = r;
}

void DiffDrive::stop()
{
    leftTgt_ = 0;
    rightTgt_ = 0;
}

void DiffDrive::stopNow()
{
    leftTgt_ = rightTgt_ = leftCur_ = rightCur_ = 0;
    fl_->stop(); rl_->stop(); fr_->stop(); rr_->stop();
}

void DiffDrive::update(uint32_t nowMs)
{
    (void)nowMs;

    leftCur_  = leftTgt_;
    rightCur_ = rightTgt_;

    fl_->drive(leftCur_);
    rl_->drive(leftCur_);
    fr_->drive(rightCur_);
    rr_->drive(rightCur_);
}
