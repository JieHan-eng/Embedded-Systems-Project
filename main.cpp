
#include "mbed.h" 
#include "C12832.h"                      //Imports the library for the LCD screen
#include "potentiometer.h" 
#include "motorcontrol.h"
#include "encoder.h"


C12832 lcd(D11, D13, D12, D7, D10); //Creates an LCD Object from the LCD library 

// declare the state machine
typedef enum{duty_cycle, encoder_reading, square_movement} ProgramState;
ProgramState state = duty_cycle; // initialise the state machine to first display duty cycle

// flag for clearing screen
volatile bool clear_flag = true;

//  buggy moves in square when centre button is pressed
void centreISR(){
        clear_flag = true;
        state = square_movement;
}


// display encoder readings when down button is pressed
void downISR(){
        clear_flag = true;
        state = encoder_reading;
}

// display the duty cycle when up button is pressed
void upISR(){
        clear_flag = true;
        state = duty_cycle;
}

int main() {
    // declare interruptins for the joystick button
    InterruptIn centre(D4);
    InterruptIn up(A2);
    InterruptIn down(A3);

    // declare potentiometer objects
    SamplingPotentiometer leftHand(A0, 3.3, 100); // Left potentiometer
    SamplingPotentiometer rightHand(A1, 3.3, 100); // Right potentiometer

    // declare buggy object
    motor buggy(PB_2, PC_5, PC_8, PC_12, PC_10, PC_9, PC_11);

    // declare variables
    const int value = 1;
    float left_duty, right_duty;
    float left_value, right_value;

    // Initialise the left and right duty cycle to 0
    left_duty = 0;
    right_duty = 0;

    // Create encoder object
    Encoder encoder_left(PA_13, PA_14);
    Encoder encoder_right(PA_12, PB_15);

    while(1){
        switch (state){
        // state to read potentiometer values and displaying duty cycle
        case (duty_cycle) : 
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
        }
        // display the period
        lcd.locate(0, 0);
        lcd.printf("Period: 0.00005s   0.00005s");

        // read voltage value of potentiometer
        left_value = leftHand.getCurrentSampleVolts();
        right_value = rightHand.getCurrentSampleVolts();

        // multiply voltage value to find duty cycle
        left_duty = value*leftHand.getCurrentSampleNorm();
        right_duty = value*rightHand.getCurrentSampleNorm();

        // control the motor speeds using potentiometer
        buggy.left_motor(left_duty);
        buggy.right_motor(right_duty);

        // display duty cycle
        lcd.locate(0, 10);
        lcd.printf("Duty Cycle: %1.2f   %1.2f", left_duty, right_duty);

        //display voltage of potentiometer
        lcd.locate(0, 20);
        lcd.printf("Voltage: %1.2f   %1.2f", left_value, right_value);
        // switch states depending on which intteruptin joystick
        down.fall(&downISR); // displaying encoder reading values
        centre.rise(&centreISR); // buggy moves in a square
        break;

        // state to read encode values
        case (encoder_reading) :
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
            encoder_left.reset();
            encoder_right.reset();
        }
        // insert encoder code here
        lcd.locate(0, 0);
        lcd.printf("Pulse: %d   %d", encoder_left.getPulse(), encoder_right.getPulse());
        lcd.locate(0,16);
        lcd.printf("RPM: %.2f    %.2f", encoder_left.getWheelRPM(), encoder_right.getWheelRPM());
        // switch states depending on which intteruptin joystick
        up.fall(&upISR); // displaying duty cycle
        centre.rise(&centreISR); // buggy moves in a square
        break;

        case (square_movement) :
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
        }
        // buggy moving in a square forwards
        wait(2);
        buggy.forward(600);
        wait(1);
        buggy.turn_right(300); // 90 degree turn
        wait(1);
        buggy.forward(600);
        wait(1);
        buggy.turn_right(300); // 90 degree turn 
        wait(1);
        buggy.forward(600);
        wait(1);
        buggy.turn_right(300); // 90 degree turn
        wait(1);
        buggy.forward(600);
        wait(1);
        buggy.turn_right(500); // 180 degree turn to change direction
        wait(1);
        // buggy moves in a square in other direction
        buggy.forward(600);
        wait(1);
        buggy.turn_left(300); // 90 degree turn
        wait(1);
        buggy.forward(600);
        wait(1);
        buggy.turn_left(280); // 90 degree turn 
        wait(1);
        buggy.forward(600);
        wait(1);
        buggy.turn_left(280); // 90 degree turn
        wait(1);
        buggy.forward(600);
        wait(1);
        buggy.turn_left(280); // 90 degree turn
        wait(1);

        // switch states depending on which intteruptin joystick
        up.fall(&upISR); // displaying duty cycle
        down.rise(&downISR); // display encoder readings
        break;

        default :
            state = duty_cycle;
        }
    }
}
