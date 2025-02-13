#ifndef SPEEDCONTROL_H
#define SPEEDCONTROL_H

#include "mbed.h"
#include "encoder.h"
#include "motorcontrol.h"

class speedcontrol {
    private:
    float e1, e2, speed, kp, duty, corr;
    Encoder encoder();
    Motor buggy();

    public:
    e1 = encoder.getVelocity() - speed;
    corr = e1;
    if (e1 + 0.5 < 0) {
        corr = 0;
    }
    if (e1 + 0.5 > 1) {
        corr = 1;
    }
    buggy.right_motor(kp*corr);
    e2 = e1;
}

#endif
