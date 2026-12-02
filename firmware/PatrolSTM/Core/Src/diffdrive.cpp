#include "diffdrive.h"
#include "config.h"

static int32_t abs32(int32_t x) { return x < 0 ? -x : x; }

void DiffDrive::setVelocity(int16_t v, int16_t w)
{
    int32_t l = (int32_t)v - (int32_t)w;
    int32_t r = (int32_t)v + (int32_t)w;
    const int32_t m = abs32(l) > abs32(r) ? abs32(l) : abs32(r);
    if (m > PWM_MAX) {                       /* skala agar rasio belok tetap */
        l = (l * PWM_MAX) / m;
        r = (r * PWM_MAX) / m;
    }
    leftTgt_  = (int16_t)l;
    rightTgt_ = (int16_t)r;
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
