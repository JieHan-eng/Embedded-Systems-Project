#ifndef MOTORCONTROL_H
#define MOTORCONTROL_H

#include "mbed.h"
#include "encoder.h"
#include <cstdlib>

class motor {
    public:
    // Constructor
    motor(PinName left_mode, PinName left_PWM, PinName right_mode, PinName right_PWM, PinName enable_pin, Encoder& encode_left, Encoder& encode_right): 
     mode_left(left_mode), PWM_left(left_PWM), mode_right(right_mode), PWM_right(right_PWM), enable(enable_pin), encoder_l(encode_left), encoder_r(encode_right){
        // Initialise the period to 0.001 seconds
        PWM_right.period(0.00004f);
        PWM_left.period(0.00004f);
        // Initialise the motors to be in bipolar mode
        mode_right = 1;
        mode_left = 1;
        
        // set enable pin
        enable = 1;
        e1_prev = 0;
        e2_prev = 0;
        kp = 1.4;
        kd = 0.0005;
        ki = 0.6;
        integral_1 = 0;
        integral_2 = 0;
        filtered_derivative = 0;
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
        while (abs(encoder_l.getWheelRPM()) > 5 || abs(encoder_r.getWheelRPM()) > 5){
            PWM_left.write(0.5f - 0.1*encoder_l.direction());
            PWM_right.write(0.5f - 0.1*encoder_r.direction());
        }
        PWM_left.write(0.5f);
        PWM_right.write(0.5f);
    }

    float feedback_right(float speed){
    float dt = 0.005;
    const float MAX_INTEGRAL = 5.5f;  // Tune this limit as necessary
    
    
    // Calculate error: desired speed minus actual measured speed
    e1 = speed - encoder_r.getLinearVelocity();

    // Update the integral term correctly (accumulate error)
    integral_1 += e1 * dt * 50;
    

    if (integral_1 > MAX_INTEGRAL) {
        integral_1 = MAX_INTEGRAL;
    } else if (integral_1 < -MAX_INTEGRAL) {
        integral_1 = -MAX_INTEGRAL;
}
    if (sign(speed) != sign(speed_prev)){
        integral_1 = 0;
    }

    // Define a deadband threshold
    float deadband_threshold = 0.1f; // adjust this value as needed
    if (fabs(e1) < deadband_threshold) {
        e1 = 0.0f;  // ignore small errors
    }

    float alpha = 0.85;
    float derivative = (e1 - e1_prev) / dt;
    if (fabs(e1 - e1_prev) > 0.1){
        derivative = 0;
    }
    filtered_derivative = alpha * filtered_derivative + (1 - alpha) * derivative;

    corr1 = (e1 * kp) + (integral_1 * ki) + (filtered_derivative * kd);

    float duty = (corr1 + 3.3) / 6.6;

    // Limit the duty to the range [0, 1]
    if (duty < 0.0f) {
        duty = 0.0f;
    } else if(duty > 1.0f) {
        duty = 1.0f;
    }

    // Write the corrected PWM value
    PWM_right.write(duty);
    e1_prev = e1;
    speed_prev = speed;
    return integral_1;
}

float feedback_left(float speed){
    float dt = 0.2;
    e2 = speed - encoder_l.getLinearVelocity();

    const float MAX_INTEGRAL = 2.5f;  // Tune this limit as necessary

    if (integral_2 > MAX_INTEGRAL) {
        integral_2 = MAX_INTEGRAL;
    } else if (integral_2 < -MAX_INTEGRAL) {
        integral_2 = -MAX_INTEGRAL;
}

    // Define a deadband threshold
    float deadband_threshold = 0.02f; // adjust this value as needed
    if (fabs(e2) <= deadband_threshold) {
        e2 = 0.0f;
    }

    integral_2 += e2 * dt;
    corr2 = e2 * kp + integral_2 * ki + 0.5f;

    if (corr2 < 0.0f) {
        corr2 = 0.0f;
    } else if(corr2 > 1.0f) {
        corr2 = 1.0f;
    }
    
    PWM_left.write(corr2);
    return corr2;
}


    void pid_correction(float r_s, float l_s){
        PWM_right.write(r_s);
        PWM_left.write(l_s);
    }

    //Functions for use in bluetooth header
    float check_kp(void) {return kp;}
    float check_ki(void) {return ki;}
    float check_kd(void) {return kd;}
    void edit_kp(float new_kp) {kp = new_kp;}
    void edit_ki(float new_ki) {ki = new_ki;}
    void edit_kd(float new_kd) {kd = new_kd;}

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
    float kp, kd, ki, e1, e2, corr1, corr2, integral_1, integral_2, e1_prev, e2_prev, filtered_derivative, speed_prev;

    int sign(float x){
        if (x > 0){
            return 1;
        }
        else if (x < 0){
            return -1;
        }
        else{
            return 0;
        }
    }
};

#endif