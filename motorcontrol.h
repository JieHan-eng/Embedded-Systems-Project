#ifndef MOTORCONTROL_H
#define MOTORCONTROL_H

#include "mbed.h"
#include "encoder.h"
#include <cstdlib>

class motor {
    public:
    // Constructor
    motor(PinName right_mode, PinName right_PWM, PinName left_mode, PinName left_PWM, PinName enable_pin, Encoder& encode_right, Encoder& encode_left): 
     mode_right(right_mode), PWM_right(right_PWM), mode_left(left_mode), PWM_left(left_PWM), enable(enable_pin), encoder_r(encode_right), encoder_l(encode_left){
        // Initialise the period to 0.001 seconds
        PWM_right.period(0.00004f);
        PWM_left.period(0.00004f);
        // Initialise the motors to be in bipolar mode
        mode_right = 0;
        mode_left = 0;
        
        // set enable pin
        enable = 1;
        e1 = 0;
        e2 = 0;
        kp = 0.25;
        kd = 0.3;
        ki = 0.005;
        corr1 = 0;
        corr2 = 0;
        integral_1 = 0;
        integral_2 = 0;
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
        while (abs(encoder_l.getWheelRPM()) > 5 || abs(encoder_r.getWheelRPM()) > 5){
            PWM_left.write(0.5f - 0.1*encoder_l.direction());
            PWM_right.write(0.5f - 0.1*encoder_r.direction());
        }
        mode_left = 0;
        mode_right = 0;
        PWM_left.write(0);
        PWM_right.write(0);
    }

    float feedback_right(float speed){
        float dt = 0.2;
        e1 = speed - encoder_r.getLinearVelocity();
        integral_1 += integral_1 * dt;
        corr1 = e1 * kp + integral_1 * ki + 0.5;
        if (corr1 <= 0){
            corr1 = 0;
        }else if(corr1 >= 1){
            corr1 = 1;
        }
        PWM_right.write(corr1);
        return corr1;
        }

    float feedback_left(float speed){
        float dt = 0.2;
        e2 = speed - encoder_l.getLinearVelocity();
        integral_2 += integral_2 * dt;
        corr2 = e2 * kp + integral_2 * ki + 0.5;
        if (corr2 <= 0){
            corr2 = 0;
        }else if(corr2 >= 1){
            corr2 = 1;
        }
        PWM_left.write(corr2);
        return corr2;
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
    // left motor characteristics
    PwmOut PWM_left;
    DigitalOut mode_left;
    // Enable pin
    DigitalOut enable;
    Encoder& encoder_r; 
    Encoder& encoder_l;
    float kp, kd, ki, e1, e2, corr1, corr2, integral_1, integral_2;
};

#endif