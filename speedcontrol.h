#ifndef SPEEDCONTROL_H
#define SPEEDCONTROL_H

#include "mbed.h"
#include "encoder.h"
#include "sensorinput.h"

class PID_control{
    private:
    sensor& right;
    sensor& left;
    Ticker ticker;
    float correction_value, previous_corr, kp, ki, kd, current_error, prev_error;


       void calculateCorrection(){
        current_error = right.getcurrentSample() - left.getcurrentSample();
        correction_value = (kp * current_error) + (kd * (current_error - prev_error));
        prev_error = current_error;
        previous_corr = correction_value;
    }
    protected:
    public:
    PID_control(sensor& right_middle, sensor& left_middle)
    : right(right_middle), left(left_middle){
        ticker.attach(callback(this, &PID_control :: calculateCorrection), 1/250);
        kp = 0.3; // remember to change value
        ki = 0.3; // remember to change value
        kd = 0.3; // remember to change value
        prev_error = 0;
        previous_corr = 0;
    }

    float takeValue(){
        return correction_value;
    }


};
#endif