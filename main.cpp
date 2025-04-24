#include "mbed.h"                      
#include "C12832.h"            //Imports the library for the LCD screen
#include "potentiometer.h" 
#include "motorcontrol.h"
#include "encoder.h"
#include "sensorinput.h"
#include "LED.h"
#include "bluetooth.h"
#include "speedcontrol.h"

C12832 lcd(D11, D13, D12, D7, D10); //Creates an LCD Object from the LCD library 

// declare variables for bluetooth connection
char c;
// delcare sensor and IR LED pins
IR_LED irled(PB_12);

// remember to change pins
sensor s0(A5, 1000, irled);   // Dummy object for functionality
sensor s1(PC_2, 1000, irled); // Left middle sensor (from the top)
sensor s2(PB_1, 1000, irled); // Far left sensor
sensor s3(PC_4, 1000, irled); // Right middle sensor
sensor s4(PC_3, 1000, irled); // Centre sensor
sensor s5(PC_5, 1000, irled); // Far right sensor

// PID Controller Setup for Line Following
PID_control line_follow(s3, s1, s5, s2);

// declare interruptins for the joystick button
InterruptIn centre(D4);
InterruptIn down(A3);
InterruptIn up(A2);

// declare LED
LED redLED(D5), blueLED(D8), greenLED(D9);

// declare potentiometer objects
SamplingPotentiometer leftHand(A0, 3.3, 100); // Left potentiometer
SamplingPotentiometer rightHand(A1, 3.3, 100); // Right potentiometer

// declare variables
const float value = 1.0f;
float left_duty, right_duty;
float left_speed, right_speed;
float correction_line;
//Create encoder object
Encoder encoder_left(PA_13, PA_14, 0);
Encoder encoder_right(PB_2, PB_15, 1);

// declare buggy object
motor buggy(PC_12, PC_8, PC_10, PC_9, PC_11, encoder_left, encoder_right, line_follow);
Bluetooth bt_controller(PA_11, PA_12, 9600, buggy, line_follow); //Bluetooth HM10 controller
// volatile flag and timer for end of line
volatile int stop_flag = 0;
Timer stopper; 
void updateSteering() {
    if (bt_controller.point_turn() == 1){
        buggy.point_turn();
        if (s2.getcurrentSample() > 0.17){
        bt_controller.reset_point();
        buggy.steering(0);
        }

    }
    else{
        buggy.steering(1);
    }
}

int main() {
    float dt = 1.0/250;
    Ticker line_follower;
    int* pointTurnPtr = bt_controller.getPointTurnPtr();
    //line_follower.attach(&updateSteering, dt);
    while(1){
        // //multiply voltage value to find duty cycle
        //  left_duty = leftHand.getCurrentSampleNorm();
        //  right_duty = rightHand.getCurrentSampleNorm();
 
 
        //   // calculate real speed of both motors
        //  left_speed = (left_duty) * (5.1) - 2.55;
        //  right_speed = (right_duty) * (5.1) - 2.55;
 
        //   // call functions to control the speed and eliminate differences
        //   right_duty = buggy.feedback_right(right_speed);
        //   left_duty = buggy.feedback_left(left_speed);
 
        //   lcd.locate(0, 0);
        //   lcd.printf("Real_speed: %+.2f   %+.2f\n", right_speed, left_speed);
 
        //   lcd.locate(0, 10);
        //   lcd.printf("PID: %1.2f   %1.2f   %1.2f\n", buggy.check_kp(), left_duty, right_duty);
 
        //   lcd.locate(0,20);
        //   lcd.printf("Velocity: %1.2f    %1.2f\n", encoder_right.getLinearVelocity(), encoder_left.getLinearVelocity());
        // lcd.locate(0, 0);
        //lcd.printf("%.4f %.4f %.4f %.4f %.4f", s1.getcurrentSample(), s2.getcurrentSample(), s3.getcurrentSample(), s4.getcurrentSample(), s5.getcurrentSample());
        // if (s4.getcurrentSample() < 0.1 && s1.getcurrentSample() < 0.1 && s2.getcurrentSample() < 0.1 && s3.getcurrentSample() < 0.1 && s5.getcurrentSample() < 0.1){
        //     line_follower.detach();
        //     buggy.left_motor(0.5f);
        //     buggy.right_motor(0.5f);
        // }
        // if(bt_controller.attach_ticker() == 1) {
        //     line_follower.attach(&updateSteering, dt);
        //     bt_controller.reset_ticker_flag();
        // }
        // if(bt_controller.detach_ticker() == 1) {
        //     line_follower.detach();
        //     bt_controller.reset_detacher_flag();
        //     buggy.left_motor(0.5f);
        //     buggy.right_motor(0.5f);
        // }
        // if (*pointTurnPtr == 0 && s4.getcurrentSample() < 0.1 && s1.getcurrentSample() < 0.1 && s2.getcurrentSample() < 0.1 && s3.getcurrentSample() < 0.1 && s5.getcurrentSample() < 0.1 && stopper.read() == 0){
        //     stopper.start(); 
        // }

        // if (*pointTurnPtr == 0 && s4.getcurrentSample() > 0.1 || s1.getcurrentSample() > 0.1 || s2.getcurrentSample() > 0.1 || s3.getcurrentSample() > 0.1 || s5.getcurrentSample() > 0.1){
        //     stopper.reset();
        //     stopper.stop();
        // }
            
        // if(stopper.read() >= 0.01 && *pointTurnPtr == 0 && (s4.getcurrentSample() < 0.1 && s1.getcurrentSample() < 0.1 && s2.getcurrentSample() < 0.1 && s3.getcurrentSample() < 0.1 && s5.getcurrentSample() < 0.1)){
        //     line_follower.detach();
        //     buggy.left_motor(0.5f);
        //     buggy.right_motor(0.5f);
        //     stopper.reset();
        //     stopper.stop();
        // }
    }
}

