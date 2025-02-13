#ifndef SPEEDCONTROL_H
#define SPEEDCONTROL_H

#include "mbed.h"
#include "encoder.h"
#include "motorcontrol.h"

class speedcontrol: public motor {
    private:

    float e1, e2, speed, kp, duty, corr;
    InterruptIn pulseA_r, pulseB_r, pulseA_l, pulseB_l;
    Encoder encode_r(pulseA_r, pulseB_r), encoder_l(pulseA_l, pulseB_l);
    
    public:

    speedcontrol(PinName right_direction, PinName right_mode, PinName right_PWM, PinName left_direction, PinName left_mode, PinName left_PWM, PinName enable_pin) 
    : motor(right_direction, right_mode, right_PWM, left_direction, left_mode, left_PWM, enable_pin){}

    
    e1 = encoder_r.getVelocity() - speed;
    corr = e1 + 0.5;
    if (e1 + 0.5 < 0) {
        corr = 0;
    }
    if (e1 + 0.5 > 1) {
        corr = 1;
    }
    right_motor(kp*corr);
    e2 = e1;
}

#endif
