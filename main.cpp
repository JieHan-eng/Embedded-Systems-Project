#include "mbed.h"                      
#include "C12832.h"            //Imports the library for the LCD screen
#include "potentiometer.h" 
#include "motorcontrol.h"
#include "encoder.h"
#include "sensorinput.h"
#include "LED.h"
#include "bluetooth.h"

C12832 lcd(D11, D13, D12, D7, D10); //Creates an LCD Object from the LCD library 


// declare serial pin
//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
// main code for TD2
int main() {
    // declare variables for bluetooth connection
    char c;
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
    float left_duty, right_duty;
    float left_value, right_value;
    float left_speed, right_speed;

    // Initialise the left and right duty cycle to 0
    left_duty = 0;
    right_duty = 0;

    //Create encoder object
    Encoder encoder_left(PA_13, PA_14, 0);
    Encoder encoder_right(PB_2, PB_15, 1);

    // declare buggy object
    motor buggy(PC_12, PC_8, PC_10, PC_9, PC_11, encoder_left, encoder_right);
    Bluetooth bt_controller(PA_11, PA_12, 9600, buggy); //Bluetooth HM10 controller
    // buggy.right_motor(0.5f);
    // buggy.left_motor(0.5f);
    int display_counter = 0;

    while(1){
         // state to read potentiometer values and displaying duty cycle
        
 
         // multiply voltage value to find duty cycle
        //  left_duty = leftHand.getCurrentSampleNorm();
        //  right_duty = rightHand.getCurrentSampleNorm();

 
         // control the motor speeds using potentiometer
        //  buggy.left_motor(left_duty);
        //  buggy.right_motor(right_duty);

         // calculate real speed of both motors
        //  left_speed = (left_duty) * (5.1) - 2.55;
        //  right_speed = (right_duty) * (5.1) - 2.55;
         left_speed = 0;
         right_speed = 2;
 
         // insert encoder code here
         display_counter++;
         if(display_counter >= 5) {
         display_counter = 0;
         lcd.cls();  // Clear the display to remove previous values

         lcd.locate(0, 0);
         lcd.printf("Real_speed: %+.2f   %+.2f\n", right_speed, left_speed);
 
         lcd.locate(0, 10);
         lcd.printf("PID: %1.2f   %1.2f   %1.2f\n", buggy.check_kp(), buggy.check_ki(), buggy.check_kd());
 
         lcd.locate(0,20);
         lcd.printf("Velocity: %+.2f    %+.2f\n", encoder_right.getLinearVelocity(), encoder_left.getLinearVelocity());
         }
         
         // call functions to control the speed and eliminate differences
         right_duty = buggy.feedback_right(right_speed);
         buggy.left_motor(0.5f);
         //left_duty = buggy.feedback_left(left_speed);
         wait (0.2);
         }
}
//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
/*
// testing sensor input
    // delcare sensors
    IR_LED irled(PB_12);
    // remember to change pins
    sensor s0(A5, 500, irled);
    sensor s1(PC_4, 500, irled); // L1 sensor
    sensor s2(PB_1, 500, irled); // L2 sensor
    sensor s3(PC_2, 500, irled); // centre sensor
    sensor s4(PC_3, 500, irled); // R1 sensor
    sensor s5(PC_5, 500, irled); // R2 sensor

    //Create encoder object
    Encoder encoder_left(PA_13, PA_14, 0);
    Encoder encoder_right(PB_2, PB_15, 1);


    // declare buggy object
    //motor buggy(PC_12, PC_8, PC_10, PC_9, PC_11, encoder_right, encoder_left);
    //buggy.right_motor(0.5f);
    //buggy.left_motor(0.5f);
        lcd.cls();
        while(1){
        lcd.locate(0,0);
        lcd.printf("PC_2: %.2f  PC_4: %.2f\n", s3.getcurrentSample(), s1.getcurrentSample());
        lcd.printf("PC_3: %.2f  PB_1: %.2f\n", s4.getcurrentSample(), s2.getcurrentSample());
        lcd.printf("PC_5: %.2f\n", s5.getcurrentSample());
        wait(0.5);
        }
}/*
//}
 //>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>.

/*int main() {
    IR_LED irled(PB_12);
    AnalogIn s1(PC_2);
    AnalogIn s2(PC_3);
    AnalogIn s3(PC_4);
    AnalogIn s4(PC_5);
    AnalogIn s5(PB_1);

    irled.on();

    while(1){
        lcd.locate(0,0);
        lcd.printf("PC_4: %.2f  PC_2: %.2f\n", s3, s1);
        lcd.printf("PC_5: %.2f  PC_3: %.2f\n", s4, s2);
        lcd.printf("PB_1: %.2f\n", s5);
        wait(0.5);
    }
}*/