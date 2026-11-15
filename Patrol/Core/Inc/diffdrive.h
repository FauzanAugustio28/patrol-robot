#ifndef DIFFDRIVE_H
#define DIFFDRIVE_H

#include "motor.h"

/**
 * Kinematik differential drive 4 roda (skid steer)
 *   kiri  (FL, RL) = v - w
 *   kanan (FR, RR) = v + w
 * v : maju(+)/mundur(-)   w : putar kiri(+)/kanan(-)
 */
class DiffDrive {
public:
    DiffDrive(Motor *fl, Motor *rl, Motor *fr, Motor *rr)
        : fl_(fl), rl_(rl), fr_(fr), rr_(rr),
          leftTgt_(0), rightTgt_(0), leftCur_(0), rightCur_(0), tRamp_(0) {}

    void setVelocity(int16_t v, int16_t w);
    void stop();                          /* target 0 (dengan ramp) */
    void stopNow();                       /* langsung 0 tanpa ramp  */
    void update(uint32_t nowMs);

    int16_t leftTarget()  const { return leftTgt_; }
    int16_t rightTarget() const { return rightTgt_; }
    int16_t leftOut()     const { return leftCur_; }
    int16_t rightOut()    const { return rightCur_; }

private:
    Motor *fl_, *rl_, *fr_, *rr_;
    int16_t leftTgt_, rightTgt_, leftCur_, rightCur_;
    uint32_t tRamp_;
};

#endif
