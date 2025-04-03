#ifndef MOTORCONTROL_H
#define MOTORCONTROL_H

#include "mbed.h"
#include "encoder.h"
#include <cstdlib>
#include "speedcontrol.h"
#define MAX_INTEGRAL 4.5

class motor {
    public:
    // Constructor
    motor(PinName left_mode, PinName left_PWM, PinName right_mode, PinName right_PWM, PinName enable_pin, Encoder& encode_left, Encoder& encode_right, PID_control& controller): 
     mode_left(left_mode), PWM_left(left_PWM), mode_right(right_mode), PWM_right(right_PWM), enable(enable_pin), encoder_l(encode_left), encoder_r(encode_right), control(controller){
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
        kp = 0.89; //0.86
        kd = 0.02; //0.012
        ki = 0.45; //0.45
        integral_1 = 0;
        integral_2 = 0;
        filtered_derivative_1 = 0;
        filtered_derivative_2 = 0;
        prev_speed_l = 0;
        prev_speed_r = 0;
        prev_corr_1 = 0;
        prev_corr_2 = 0;
        right_motor(0.5f);
        left_motor(0.5f);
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
        PWM_left.write(0.25f);
        PWM_right.write(0.65f);
    }

    void right_motor(float duty_cycle){ // member function to control right motor using potentiometer
    PWM_right.write(duty_cycle);
    }

    void left_motor(float duty_cycle){ // member function to control left motor using potentiometer
    PWM_left.write(duty_cycle);
    }

    void stop(){
        // Set duty cycle to 50%, supplying no power to the motors and letting it slow down until it stops
        // while (abs(encoder_l.getWheelRPM()) > 5 || abs(encoder_r.getWheelRPM()) > 5){
        //     PWM_left.write(0.5f - 0.1*encoder_l.direction());
        //     PWM_right.write(0.5f - 0.1*encoder_r.direction());
        // }
        PWM_left.write(0.5f);
        PWM_right.write(0.5f);
    }

    float feedback_right(float speed){
        
        // Calculate error: desired speed minus actual measured speed
        e1 = speed - encoder_r.getLinearVelocity();

        // Update the integral term correctly (accumulate error)
        if (fabs(e1) > 0.05){
            integral_1 += e1 * 0.3;
        }
        

        if (integral_1 > MAX_INTEGRAL) {
            integral_1 = MAX_INTEGRAL;
        } else if (integral_1 < -MAX_INTEGRAL) {
            integral_1 = -MAX_INTEGRAL;
        }

        float alpha = 0.9;
        float derivative = (e1 - e1_prev);
        // if (fabs(e1 - e1_prev) > 0.1){
        //     derivative = 0;
        // }
        filtered_derivative_1 = alpha * filtered_derivative_1 + (1 - alpha) * derivative;

        if (sign(speed) != sign(speed_prev_1)){
            integral_1 = 0;
            prev_corr_1 = 0;
            filtered_derivative_1 = 0;
        }

        // Define a deadband threshold
        float deadband_threshold = 0.1f; // adjust this value as needed
        if (fabs(e1) < deadband_threshold) {
            e1 = 0.0f;  // ignore small errors
        }

        float feedforward = 0;
        if (fabs(e1) > 0.15) {  
            feedforward = 0.02 * speed;  // Much smaller gain than before   
        }  
        if (fabs(speed) < fabs(encoder_r.getLinearVelocity())){
            integral_1 *= 0.8;
        }
        // if (fabs(speed - encoder_r.getLinearVelocity()) < 0.12){
        //     feedforward = 0;
        // }
        if (sign(speed) != sign(speed_prev_1)){
            feedforward += 0.1 * sign(speed);
        }

        float decel_factor = 1.0;
        if (fabs(speed) < fabs(encoder_r.getLinearVelocity())) {  
            decel_factor = 1.2;  // Increase responsiveness when slowing down  
        }
        
        float kd_adjusted = kd;
        if (speed < 0 && fabs(e1 - e1_prev) > 0.08) {  
            kd_adjusted *= 0.7;  // Only dampen strong oscillations  
        }  

        corr1 = (e1 * kp * decel_factor) + (integral_1 * ki) + (filtered_derivative_1 * kd_adjusted) + prev_corr_1 + feedforward;

        float duty = (corr1 + 3.3) / 6.6;

        // Limit the duty to the range [0, 1]
        if (duty < 0.0f) {
            duty = 0.0f;
        } else if(duty > 1.0f) {
            duty = 1.0f;
        }

        // if (fabs(duty - 0.5) < 0.08) {  
        //     duty = 0.5 + 0.08 * sign(duty - 0.5);  
        // }

        // Write the corrected PWM value
        PWM_right.write(duty);
        e1_prev = e1;
        speed_prev_1 = speed;
        alpha = 0.75;
        prev_corr_1 = alpha * prev_corr_1 + (1 - alpha) * corr1;
        return integral_1;
    }

    float feedback_left(float speed){
        
        // Calculate error: desired speed minus actual measured speed
        e2 = speed - encoder_l.getLinearVelocity();

        // Update the integral term correctly (accumulate error)
        if (fabs(e2) > 0.1){
            integral_2 += e2 * 0.3;
        }

        if (integral_2 > MAX_INTEGRAL) {
            integral_2 = MAX_INTEGRAL;
        } else if (integral_2 < -MAX_INTEGRAL) {
            integral_2 = -MAX_INTEGRAL;
        }

        float alpha = 0.9;
        float derivative = (e2 - e2_prev);
        // if (fabs(e2 - e2_prev) > 0.1){
        //     derivative = 0;
        // }
        filtered_derivative_2 = alpha * filtered_derivative_2 + (1 - alpha) * derivative;
        
        if (sign(speed) != sign(speed_prev_2)){
            integral_2 = 0;
            prev_corr_2 = 0;
            filtered_derivative_2 = 0;
        }

        // Define a deadband threshold
        float deadband_threshold = 0.1f; // adjust this value as needed
        if (fabs(e2) < deadband_threshold) {
            e2 = 0.0f;  // ignore small errors
        }

        float feedforward = 0;
        if (fabs(e2) > 0.15) {  
            feedforward = 0.02 * speed;  // Much smaller gain than before  
        }  
        if (fabs(speed) < fabs(encoder_l.getLinearVelocity())){
            integral_2 *= 0.8;
        }
        // if (fabs(speed - encoder_l.getLinearVelocity()) < 0.12){
        //     feedforward = 0;
        // }
        if (sign(speed) != sign(speed_prev_2)){
            feedforward += 0.1 * sign(speed);
        }

        float decel_factor = 1.0;
        if (fabs(speed - encoder_l.getLinearVelocity()) < 0.1) {  
            decel_factor = 1.3;  // Increase responsiveness when slowing down  
        }

        float kd_adjusted = kd;
        if (speed < 0 && fabs(e2 - e2_prev) > 0.08) {  
            kd_adjusted *= 0.7;  // Only dampen strong oscillations  
        }  

        corr2 = (e2 * kp * decel_factor) + (integral_2 * ki) + (filtered_derivative_2 * kd_adjusted) + prev_corr_2 + feedforward;

        float duty = (corr2 + 3.3) / 6.6;

        // Limit the duty to the range [0, 1]
        if (duty < 0.0f) {
            duty = 0.0f;
        } else if(duty > 1.0f) {
            duty = 1.0f;
        }

        // if (fabs(duty - 0.5) < 0.08) {  
        //     duty = 0.5 + 0.08 * sign(duty - 0.5);  
        // }
        
        // Write the corrected PWM value
        PWM_left.write(duty);
        e2_prev = e2;
        speed_prev_2 = speed;
        alpha = 0.75;
        prev_corr_2 = alpha * prev_corr_2 + (1 - alpha) * corr2;
        return integral_2;
    }


    void steering(float speed){
        static float previousSpeedLeft = 0.0f;
        static float previousSpeedRight = 0.0f;
        
        float correction = control.takeValue();
        float speed1 = speed + 0.5 * correction;//try to make a coefficient of the correction to reduce it
        float speed2 = speed - 0.5 * correction;
    
        // Calculate acceleration (rate of change) for both wheels
        float accLeft = fabs(encoder_l.getLinearVelocity() - previousSpeedLeft);
        float accRight = fabs(encoder_r.getLinearVelocity() - previousSpeedRight);
    
        // Update previous speed values for the next iteration
        previousSpeedLeft = encoder_l.getLinearVelocity();
        previousSpeedRight = encoder_r.getLinearVelocity();
    
        // Define a small acceleration threshold (tune this value as needed)
        float accelerationThreshold = 0.01f;
    
        // Only consider applying slope correction when the speed is stable (i.e., low acceleration)
        bool stable_up = (accLeft < accelerationThreshold && accRight < accelerationThreshold);
        bool stable_down = (accLeft < accelerationThreshold && accRight < accelerationThreshold);

        bool isSlope_up = false;
        bool isSlope_down = false;

        if (stable_up){
        isSlope_up = (0.5 - encoder_l.getLinearVelocity() > 0.1 && 
                        0.5 - encoder_r.getLinearVelocity() > 0.1 &&
                        fabs(encoder_l.getLinearVelocity() - encoder_r.getLinearVelocity()) < 0.15 &&
                        encoder_l.getLinearVelocity() > 0);
        }
        if (stable_down){
            isSlope_down = (0.5 - encoder_l.getLinearVelocity() < 0.1 && 
                        0.5 - encoder_r.getLinearVelocity() < 0.1 &&
                        fabs(encoder_l.getLinearVelocity() - encoder_r.getLinearVelocity()) < 0.15 &&
                        encoder_l.getLinearVelocity() > 0);
        }

           if (!isSlope_up || !isSlope_down){
            PWM_left.write((correction+1.5)/(3) + 0.2);
            PWM_right.write((-correction+1.5)/(3) + 0.2);  
         }
            

           else if (isSlope_up){
            PWM_left.write((correction+1.5)/(3) + 0.3);//
            PWM_right.write((-correction+1.5)/(3) + 0.3);//;feedback_right(0.6);
            }

           else if (isSlope_down){
            PWM_left.write((correction+1.5)/(3) + 0.1);//
            PWM_right.write((-correction+1.5)/(3) + 0.1);//;feedback_right(0.6);
            }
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
    float kp, kd, ki, e1, e2, corr1, corr2, integral_1, integral_2, e1_prev, e2_prev, filtered_derivative_1, filtered_derivative_2, speed_prev_1, speed_prev_2;
    float prev_speed_l, prev_speed_r, prev_corr_1, prev_corr_2;
    PID_control& control;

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