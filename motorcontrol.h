#ifndef MOTORCONTROL_H
#define MOTORCONTROL_H

#include "mbed.h"

class motor{
    public:
    // Constructor
    motor(PinName right_direction, PinName right_mode, PinName right_PWM, PinName left_direction, PinName left_mode, PinName left_PWM, PinName enable_pin): 
    direction_right(right_direction), mode_right(right_mode), PWM_right(right_PWM), direction_left(left_direction), mode_left(left_mode), PWM_left(left_PWM), enable(enable_pin){
        // Initialise the period to 0.001 seconds
        PWM_right.period(0.00005f);
        PWM_left.period(0.00005f);
        // Initialise the motors to be in bipolar mode
        mode_right = 1;
        mode_left = 1;
        //set direction of motors
        direction_left = 1;
        direction_right = 1;
        // set enable pin
        enable = 1;
    }

    void forward(int seconds){ // moving forwards member function
        // Set duty to 20%, so motors go forwards
        PWM_right.write(0.8f);
        PWM_left.write(0.2f);
        wait_ms(seconds);
        stop();
    } 

    void reverse(int seconds){ // moving backwards member function
        // Set duty to 80%, so motors go backwards
        PWM_right.write(0.2f);
        PWM_left.write(0.8f);
        wait_ms(seconds);
        stop();
    } 

    void turn_left(int seconds){ //point turn member function
        //set duty cycle of left motor to 20%, going forwards
        PWM_left.write(0.2f);
        // set duty cycle of right motor to 80%, going backwards
        PWM_right.write(0.20f);
        wait_ms(seconds);
        stop();
    }

    void turn_right(int seconds){ //point turn member function
        //set duty cycle of left motor to 80%, going backwards
        PWM_left.write(0.80f);
        // set duty cycle of right motor to 20%, going forwards
        PWM_right.write(0.80f);
        wait_ms(seconds);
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
        PWM_right.write(0.5f);
        PWM_left.write(0.5f);
    }

    protected:

    private:
    // right motor characteristics
    PwmOut PWM_right;
    DigitalOut mode_right, direction_right;

    // left motor characteristics
    PwmOut PWM_left;
    DigitalOut mode_left, direction_left;

    // Enable pin
    DigitalOut enable;

};

#endif
