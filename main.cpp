
#include "mbed.h"                      
#include "C12832.h"            //Imports the library for the LCD screen
#include "potentiometer.h" 
#include "motorcontrol.h"
#include "encoder.h"
#include "sensorinput.h"

C12832 lcd(D11, D13, D12, D7, D10); //Creates an LCD Object from the LCD library 

// declare the state machine
/*typedef enum{duty_cycle, encoder_reading, square_movement} ProgramState;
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

// declare interruptins for the joystick button
InterruptIn centre(D4);
InterruptIn up(A2);
InterruptIn down(A3);

int main() {
    // declare potentiometer objects
    SamplingPotentiometer leftHand(A0, 3.3, 100); // Left potentiometer
    SamplingPotentiometer rightHand(A1, 3.3, 100); // Right potentiometer

    // declare variables
    const float value = 1.0f;
    float left_duty, right_duty;
    float left_value, right_value;

    // Initialise the left and right duty cycle to 0
    left_duty = 0;
    right_duty = 0;

    //Create encoder object
    Encoder encoder_left(PA_13, PA_14, 0);
    Encoder encoder_right(PA_12, PB_15, 1);

    // declare buggy object
    motor buggy(PB_2, PC_5, PC_8, PC_12, PC_10, PC_9, PC_11, encoder_right, encoder_left);
    buggy.right_motor(0.5f);
    buggy.left_motor(0.5f);

    while(1){
        switch (state){
        // state to read potentiometer values and displaying duty cycle
        case (duty_cycle) : 
        if (clear_flag == true){
            //lcd.cls();
            clear_flag = false;
            buggy.stop();
        }
        // display the period
        lcd.locate(0, 0);
        lcd.printf("Period: 0.00005s   0.00005s\n");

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
        lcd.printf("Duty Cycle: %1.2f   %1.2f\n", left_duty, right_duty);

        //display voltage of potentiometer
        lcd.locate(0, 20);
        lcd.printf("Voltage: %1.2f   %1.2f\n", left_value, right_value);
        // switch states depending on which intteruptin joystick
        down.fall(&downISR); // displaying encoder reading values
        centre.rise(&centreISR); // buggy moves in a square
        break;

        // state to read encode values
        case (encoder_reading) :
        if (clear_flag == true){
            clear_flag = false;
            buggy.stop();
            encoder_left.reset();
            encoder_right.reset();
            //buggy.resetter();
            lcd.cls();
        }
        wait_us(50000);
        // insert encoder code here
        lcd.locate(0, 0);
        lcd.printf("Pulse: %+6d   %+6d\n", encoder_left.getPulse(), encoder_right.getPulse());
        lcd.locate(0,16);
        lcd.printf("RPM: %+3.f    %+3.f\n", encoder_left.getWheelRPM(), encoder_right.getWheelRPM());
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
        buggy.forward();
        buggy.turn_left();
        buggy.forward();
        buggy.turn_left();
        buggy.forward();
        buggy.turn_left();
        buggy.forward();
        buggy.point_turn();
        buggy.forward();
        buggy.turn_right();
        buggy.forward();
        buggy.turn_right();
        buggy.forward();
        buggy.turn_right();
        buggy.forward();
        state = encoder_reading;
        

        // switch states depending on which intteruptin joystick
        up.fall(&upISR); // displaying duty cycle
        down.rise(&downISR); // display encoder readings
        break;

        default :
            state = duty_cycle;
        }
    }
}*/
int main() {
    sensor s1(PC_4, 500);
    sensor s2(PB_1, 500);
    sensor s3(PC_2, 500);
    sensor s4(PC_3, 500);
    sensor s5(PC_5, 500);
    lcd.cls();
    while (1){
        lcd.locate(0, 0);
        lcd.printf("Sensor 1: %.2f\t", s1.getcurrentSample());
        lcd.printf("Sensor 2: %.2f\t", s2.getcurrentSample());
        lcd.printf("Sensor 3: %.2f\t", s3.getcurrentSample());
        lcd.printf("Sensor 4: %.2f\t", s4.getcurrentSample());
        lcd.printf("Sensor 5: %.2f\t", s5.getcurrentSample());

        wait_ms(100);
    }

}
