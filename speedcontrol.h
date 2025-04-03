#ifndef SPEEDCONTROL_H
#define SPEEDCONTROL_H

#include "mbed.h"
#include "encoder.h"
#include "sensorinput.h"
#define MAXINTEGRAL 2.5

class PID_control{
    private:
    sensor& right;
    sensor& left;
    sensor& far_r;
    sensor& far_l;
    Ticker ticker;
    float correction_value, previous_corr, kp, ki, kd, current_error, prev_error, dt, alpha;
    float derivative, filtered_derivative, integral;


       void calculateCorrection(){
        current_error = right.getcurrentSample() * 0.8 - left.getcurrentSample() * 1.2;
        // float current_err2 = far_r.getcurrentSample() * 0.8 - far_l.getcurrentSample() * 1.2;
        integral += current_error * dt;

        if (integral > MAXINTEGRAL){
            integral = MAXINTEGRAL;
        }else if (integral < -MAXINTEGRAL){
            integral = -MAXINTEGRAL;
        }

        derivative = (current_error - prev_error) / dt;
        filtered_derivative = alpha * filtered_derivative + (1 - alpha) * derivative;

        correction_value = (kp * current_error) + (kd * filtered_derivative) + (ki * integral);
        if (far_l.getcurrentSample() >= 0.2) {
            correction_value -= 2;// the value used to be 1.5, however, the left-turning seems not good as the right one
        }
        if (far_r.getcurrentSample() >= 0.2){
            correction_value += 1.5;
        }

        prev_error = current_error;
        previous_corr = correction_value;
    }

    protected:
    public:
    PID_control(sensor& right_middle, sensor& left_middle, sensor& far_right, sensor& far_left)
    : right(right_middle), left(left_middle), far_r(far_right), far_l(far_left){
        dt = 1.0/750;
        kp = 1.95; // remember to change  2.1
        ki = 0.0; // remember to change value 0.0
        kd = 0.0002; // remember to change value 0.0001
        prev_error = 0;
        previous_corr = 0;
        integral = 0;
        alpha = 0.85;
        ticker.attach(callback(this, &PID_control :: calculateCorrection), dt);
    }

    float takeValue(){
        return correction_value;
    }

    //Functions for use in bluetooth header
    float check_kp(void) {return kp;}
    float check_ki(void) {return ki;}
    float check_kd(void) {return kd;}
    void edit_kp(float new_kp) {kp = new_kp;}
    void edit_ki(float new_ki) {ki = new_ki;}
    void edit_kd(float new_kd) {kd = new_kd;}



};
#endif