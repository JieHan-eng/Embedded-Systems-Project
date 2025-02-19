#ifndef MOTORCONTROL_H
#define MOTORCONTROL_H

#include "mbed.h"
#include "encoder.h"

class motor {
    public:
    // Constructor
    motor(PinName right_direction, PinName right_mode, PinName right_PWM, PinName left_direction, PinName left_mode, PinName left_PWM, PinName enable_pin, PinName PulseA_right, PinName PulseB_right, PinName PulseA_left, PinName PulseB_left): 
    direction_right(right_direction), mode_right(right_mode), PWM_right(right_PWM), direction_left(left_direction), mode_left(left_mode), PWM_left(left_PWM), enable(enable_pin), encoder_r(PulseA_right, PulseB_right, 1), encoder_l(PulseA_left, PulseB_left, 0){
        // Initialise the period to 0.001 seconds
        PWM_right.period(0.00005f);
        PWM_left.period(0.00005f);
        // Initialise the motors to be in bipolar mode
        mode_right = 1;
        mode_left = 1;
        // set direction
        direction_right = 1;
        direction_left = 1;
        // set enable pin
        enable = 1;
    }

    void forward(){ // moving forwards member function
        // Set duty to 20%, so motors go forwards
        target_pulse_l = encoder_r.getPulse() + 1086;
        target_pulse_r = encoder_l.getPulse() + 1086;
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
        wait_ms(seconds);
        stop();
    } 

    void turn_left(){ //point turn member function
        target_pulse_l = encoder_r.getPulse() + 700;
        while (encoder_r.getPulse() < target_pulse_l) {
            PWM_left.write(0.5f);
            PWM_right.write(0.7f);
        }
        stop();
    }

    void turn_right(){ //point turn member function
        target_pulse_r = encoder_l.getPulse() + 700;
        while (encoder_l.getPulse() < target_pulse_r) {
            PWM_left.write(0.7f);
            PWM_right.write(0.5f);
        }
        stop();
    }

    void point_turn(){
        target_pulse_l = encoder_r.getPulse() + 700;
        target_pulse_r = encoder_l.getPulse() - 700;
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
        int dir1, dir2;
        dir1 = encoder_l.direction();
        dir2 = encoder_r.direction();
        while (abs(encoder_l.getWheelRPM()) > 5 || abs(encoder_r.getWheelRPM()) > 5){
            PWM_left.write(0.5f - 0.1*encoder_l.direction());
            PWM_right.write(0.5f - 0.1*encoder_r.direction());
        }
        PWM_left.write(0.5f);
        PWM_right.write(0.5f);
    }

    int Left_pulse(){
        return encoder_l.getPulse();
    }

    int Right_pulse(){
        return encoder_r.getPulse();
    }

    float Left_RPM(){
        return encoder_l.getWheelRPM();
    }

    float Right_RPM(){
        return encoder_r.getWheelRPM();
    }

    void resetter(){
        encoder_l.reset();
        encoder_r.reset();
    }

    protected:

    private:
    volatile int previous_pulse_l, target_pulse_l, previous_pulse_r, target_pulse_r;
    // right motor characteristics
    PwmOut PWM_right;
    DigitalOut mode_right, direction_right;

    // left motor characteristics
    PwmOut PWM_left;
    DigitalOut mode_left, direction_left;

    // Enable pin
    DigitalOut enable;
    Encoder encoder_r; 
    Encoder encoder_l;
    float e1, e2, corr1, corr2;
};

#endif
