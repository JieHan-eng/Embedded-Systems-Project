#include "mbed.h"                      
#include "C12832.h"            //Imports the library for the LCD screen
#include "potentiometer.h" 
#include "motorcontrol.h"
#include "encoder.h"
#include "sensorinput.h"
#include "LED.h"
#include "sensorinput.h"
#include "speedcontrol.h"


C12832 lcd(D11, D13, D12, D7, D10); //Creates an LCD Object from the LCD library 


// declare serial pin
Serial hm10(PA_11, PA_12);

//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
// main code for TD2
int main() {
    // declare variables for bluetooth connection
    char c;
    hm10.baud(9600);
    // delcare sensors
    IR_LED irled(PB_12);
    // remember to change pins
    //DigitalIn s1(PC_2);
    sensor s0(A5, 500, irled);
    sensor s1(PC_2, 500, irled); // Left middle sensor (from the top)
    sensor s2(PB_1, 500, irled); // Far left sensor
    sensor s3(PC_4, 500, irled); // Right middle sensor
    sensor s4(PC_3, 500, irled); // Centre sensor
    sensor s5(PC_5, 500, irled); // Far right sensor

    // declare interruptins for the joystick button
    InterruptIn centre(D4);
    InterruptIn down(A3);
    InterruptIn up(A2);


    // declare LED
    LED redLED(D5), blueLED(D8), greenLED(D9);

    // declare potentiometer objects
    SamplingPotentiometer leftHand(A1, 3.3, 100); // Left potentiometer
    SamplingPotentiometer rightHand(A0, 3.3, 100); // Right potentiometer

    // declare variables
    const float value = 1.0f;
    float left_speed, right_speed;
    float left_value, right_value;

    //Create encoder object
    Encoder encoder_left(PA_13, PA_14, 0);
    Encoder encoder_right(PB_2, PB_15, 1);

    // declare buggy object
    motor buggy(PC_12, PC_8, PC_10, PC_9, PC_11, encoder_right, encoder_left);
    buggy.right_motor(0.5f);
    buggy.left_motor(0.5f);

    // adjust motor speed
    PID_control pid(s3,s1);

    float base_speed = 0.6;//remember to change the value
    /* >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
    while(1){
        float correction = pid.takeValue();  // Get correction from PID

        // Adjust motor speeds based on correction
        float left_motor_speed = base_speed + correction;
        float right_motor_speed = base_speed - correction;

        // Ensure left motor speed is within [0.2, 1.0]
        if (left_motor_speed > 1.0) {
            left_motor_speed = 1.0;
        } else if (left_motor_speed < 0.2) {
            left_motor_speed = 0.2;
        }

        // Ensure right motor speed is within [0.2, 1.0]
        if (right_motor_speed > 1.0) {
            right_motor_speed = 1.0;
        } else if (right_motor_speed < 0.2) {
            right_motor_speed = 0.2;
        }

        // Apply speed to motors
        buggy.pid_correction(right_motor_speed, left_motor_speed);

        wait_us(5000);  // Small delay to stabilize readings
    }
    */ //>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    while(1){
        left_value = leftHand.getCurrentSampleNorm();
        right_value = rightHand.getCurrentSampleNorm();
        left_speed = (left_value - 0) * (2.55+2.55) / (1) -2.55;
        right_speed = (right_value - 0) * (2.55+2.55) / (1) -2.55;
        buggy.feedback_left(left_speed);
        buggy.feedback_right(right_speed);
    }
}
