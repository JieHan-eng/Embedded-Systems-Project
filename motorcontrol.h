#ifndef MOTORCONTROL_H
#define MOTORCONTROL_H

#include "mbed.h"
#include "encoder.h"
#include <cstdlib>

class motor {
    public:
    // Constructor
    motor(PinName right_mode, PinName direction1, PinName right_PWM, PinName direction2, PinName left_mode, PinName left_PWM, PinName enable_pin, Encoder& encode_right, Encoder& encode_left): 
     mode_right(right_mode), dir_r (direction1), PWM_right(right_PWM), mode_left(left_mode), dir_l(direction2), PWM_left(left_PWM), enable(enable_pin), encoder_r(encode_right), encoder_l(encode_left){
        // Initialise the period to 0.001 seconds
        PWM_right.period(0.00004f);
        PWM_left.period(0.00004f);
        // Initialise the motors to be in bipolar mode
        mode_right = 0;
        mode_left = 0;
        dir_l = 1;
        dir_r = 1;

        // set enable pin
        enable = 1;
        e1 = 0;
        e2 = 0;
        kp = 1.1;
        kd = 0.3;
        ki = 0.3;
        corr1 = 0;
        corr2 = 0;
    }

    void forward(){ // moving forwards member function
        // Set duty to 20%, so motors go forwards
        target_pulse_l = encoder_r.getPulse() + 800;
        target_pulse_r = encoder_l.getPulse() + 800;
        while (encoder_r.getPulse() < target_pulse_l && encoder_l.getPulse() < target_pulse_r) {
            PWM_left.write(0.7f);
            PWM_right.write(0.7f);
        }
        stop();
    } 

    void reverse(int seconds){ // moving backwards member function
        // Set duty to 80%, so motors go backwards
        PWM_right.write(0.3f);
        PWM_left.write(0.3f);
        wait_us(seconds*1000);
        stop();
    } 

    void turn_left(){ //point turn member function
        target_pulse_l = encoder_r.getPulse() + 600;
        while (encoder_r.getPulse() < target_pulse_l) {
            PWM_left.write(0.5f);
            PWM_right.write(0.7f);
        }
        stop();
    }

    void turn_right(){ //point turn member function
        target_pulse_r = encoder_l.getPulse() + 600;
        while (encoder_l.getPulse() < target_pulse_r) {
            PWM_left.write(0.7f);
            PWM_right.write(0.5f);
        }
        stop();
    }

    void point_turn(){
        target_pulse_l = encoder_r.getPulse() + 730;
        target_pulse_r = encoder_l.getPulse() - 730;
        while (encoder_l.getPulse() > target_pulse_r && encoder_r.getPulse() < target_pulse_l){
            PWM_left.write(0.3f);
            PWM_right.write(0.7f);
        }
        stop();
    }
    void right_motor(float duty_cycle){ // member function to control right motor using potentiometer
    PWM_right.write(duty_cycle);
    }

    void left_motor(float duty_cycle){ // member function to control left motor using potentiometer
    PWM_left.write(duty_cycle);
    }

    void stop(){
        // Set duty cycle to 50%, supplying no power to the motors and letting it slow down until it stops
        mode_left = 1;
        mode_right = 1;
        int dir1, dir2;
        dir1 = encoder_l.direction();
        dir2 = encoder_r.direction();
        while (abs(encoder_l.getWheelRPM()) > 5 || abs(encoder_r.getWheelRPM()) > 5){
            PWM_left.write(0.5f - 0.1*encoder_l.direction());
            PWM_right.write(0.5f - 0.1*encoder_r.direction());
        }
        mode_left = 0;
        mode_right = 0;
        PWM_left.write(0);
        PWM_right.write(0);
    }

    void feedback_right(float speed){
        e1_old = e1;
        e1 = speed - encoder_r.getLinearVelocity();
        corr1 = ((e1 * kp - kd * (e1 - e1_old))/(10.2));
        if(corr1 > 1){
            corr1 = 1;
        }
        if(corr1 < 0){
            corr1 = 0;
        }
        if (speed > 0){
            dir_r = 1;
        }else{
            dir_r = 0;
        }

        PWM_left.write(corr1);
        }

    void feedback_left(float speed){
        e2_old = e2;
        e2 = speed - encoder_l.getLinearVelocity();
        corr2 = ((e2 * kp - kd * (e2 - e2_old))/(10.2));
        if(corr2 > 1){
            corr2 = 1;
        }
        if(corr2 < 0){
            corr2 = 0;
        }
        if (speed > 0){
            dir_l = 0;
        }else{
            dir_l = 1;
        }

        PWM_right.write(corr2);
        }

    void pid_correction(float r_s, float l_s){
        PWM_right.write(r_s);
        PWM_left.write(l_s);
    }

    protected:

    private:
    volatile int previous_pulse_l, target_pulse_l, previous_pulse_r, target_pulse_r;
    // right motor characteristics
    PwmOut PWM_right;
    DigitalOut mode_right;
    DigitalOut dir_r;
    // left motor characteristics
    PwmOut PWM_left;
    DigitalOut mode_left;
    DigitalOut dir_l;
    // Enable pin
    DigitalOut enable;
    Encoder& encoder_r; 
    Encoder& encoder_l;
    float kp, kd, ki, e1, e2, e1_old, e2_old, corr1, corr2;
};

#endif