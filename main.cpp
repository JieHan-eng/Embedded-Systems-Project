#include "mbed.h"                      
#include "C12832.h"            //Imports the library for the LCD screen
#include "potentiometer.h" 
#include "motorcontrol.h"
#include "encoder.h"
//#include "sensorinput.h"
#include "LED.h"
#include "simplesensor.h"

C12832 lcd(D11, D13, D12, D7, D10); //Creates an LCD Object from the LCD library 

// declare the state machine
typedef enum{encoder_reading, bluetooth, L1_sensor, L2_sensor, centre_sensor, R1_sensor, R2_sensor} ProgramState;
ProgramState state = encoder_reading; // initialise the state machine to first display duty cycle

// flag for clearing screen
volatile bool clear_flag = true;


void downISR(){
    clear_flag = true;
    if (state == L1_sensor){
        state = L2_sensor;
    }else if (state == L2_sensor) {
        state = centre_sensor;
    }else if (state == centre_sensor) {
        state = R1_sensor;
    }else if (state == R1_sensor) {
        state = R2_sensor;
    }else{
    state = L1_sensor;
    }
}

void centreISR(){
    clear_flag = true;
    state = bluetooth;
}

// display encoder readings when down button is pressed
void upISR(){
        clear_flag = true;
        state = encoder_reading;
}
// declare serial pin
Serial hm10(PA_11, PA_12);

//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
// main code for TD2
/*int main() {
    // declare variables for bluetooth connection
    char c;
    hm10.baud(9600);
    // delcare sensors
    IR_LED irled(PB_12);
    // remember to change pins
    //DigitalIn s1(PC_2);
    sensor s1(PC_2, 500, irled); // L1 sensor
    sensor s2(PB_1, 500, irled); // L2 sensor
    DigitalIn s3(PD_2);
    sensor s4(PC_3, 500, irled); // R1 sensor
    sensor s5(PC_5, 500, irled); // R2 sensor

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

    // Initialise the left and right duty cycle to 0
    left_duty = 0;
    right_duty = 0;

    //Create encoder object
    Encoder encoder_left(PA_13, PA_14, 0);
    Encoder encoder_right(PB_2, PB_15, 1);

    // declare buggy object
    motor buggy(PC_12, PC_8, PC_10, PC_9, PC_11, encoder_right, encoder_left);
    buggy.right_motor(0.5f);
    buggy.left_motor(0.5f);

    while(1){
        switch (state){
        // state to read potentiometer values and displaying duty cycle
        case (encoder_reading) : 
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
            encoder_left.reset();
            encoder_right.reset();
            blueLED.off();
            greenLED.off();
            redLED.off();
        }

        // read voltage value of potentiometer
        left_value = leftHand.getCurrentSampleVolts();
        right_value = rightHand.getCurrentSampleVolts();

        // multiply voltage value to find duty cycle
        left_duty = value*leftHand.getCurrentSampleNorm();
        right_duty = value*rightHand.getCurrentSampleNorm();

        // control the motor speeds using potentiometer
        buggy.left_motor(left_duty);
        buggy.right_motor(right_duty);

        // insert encoder code here
        lcd.locate(0, 0);
        lcd.printf("Pulse: %+6d   %+6d\n", encoder_left.getPulse(), encoder_right.getPulse());

        lcd.locate(0, 10);
        lcd.printf("Duty Cycle: %1.2f   %1.2f\n", right_duty, left_duty);

        lcd.locate(0,20);
        lcd.printf("Velocity: %+.2f    %+.2f\n", encoder_left.getLinearVelocity(), encoder_right.getLinearVelocity());


        // switch states depending on which intteruptin joystick
        down.rise(&downISR); // test sensors
        centre.rise(&centreISR);
        break;

        case (bluetooth) :
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
            blueLED.off();
            greenLED.off();
            redLED.off();

        }

        lcd.locate(0, 0);
        lcd.printf("testing bluetooth");
        if(hm10.readable()){
            c = hm10.getc();
            if(c == 'A'){
                greenLED.on();
            } else if(c == 'B'){
                greenLED.off();
            }
        }
        down.rise(&downISR); // change sensors to test
        up.rise(&upISR); // go back to encoder mode
        break;

        case (R1_sensor) :
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
            blueLED.off();
            greenLED.off();
            redLED.off();
        }

        if (s1.getcurrentSample() <= 1.2){
            blueLED.off();
            greenLED.off();
            redLED.on();  // red led for white line
        }else {
            redLED.off();
            greenLED.off();
            blueLED.on(); // blue led for black track
        }
        lcd.locate(0,0);
        lcd.printf("testing right middle sensor");
        // switch states 
        down.rise(&downISR); // change sensors to test
        up.rise(&upISR); // go back to encoder mode
        centre.rise(&centreISR);
        break;

        case (R2_sensor) :
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
            blueLED.off();
            greenLED.off();
            redLED.off();
        }
        if (s2.getcurrentSample() <= 1.2){
            blueLED.off();
            greenLED.off();
            redLED.on();  // red led for white line
        }else {
            redLED.off();
            greenLED.off();
            blueLED.on(); // blue led for black track
        }
        lcd.locate(0,0);
        lcd.printf("testing far right sensor");
        // switch states 
        down.rise(&downISR); // change sensors to test
        up.rise(&upISR); // go back to encoder mode
        centre.rise(&centreISR);
        break;

        case (centre_sensor) :
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
            blueLED.off();
            greenLED.off();
            redLED.off();
        }

        if (s3 == 0){
            blueLED.off();
            greenLED.off();
            redLED.on();  // red led for white line
        }else {
            redLED.off();
            greenLED.off();
            blueLED.on(); // blue led for black track
        }

        lcd.locate(0,0);
        lcd.printf("testing centre sensor");


        // switch states 
        down.rise(&downISR); // change sensors to test
        up.rise(&upISR); // go back to encoder mode
        centre.rise(&centreISR);
        break;

        case (L1_sensor) :
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
            blueLED.off();
            greenLED.off();
            redLED.off();
        }

        if (s4.getcurrentSample() <= 1.2){
            blueLED.off();
            greenLED.off();
            redLED.on();  // red led for white line
        }else {
            redLED.off();
            greenLED.off();
            blueLED.on(); // blue led for black track
        }
        lcd.locate(0,0);
        lcd.printf("testing left middle sensor");

        // switch states 
        down.rise(&downISR); // change sensors to test
        up.rise(&upISR); // go back to encoder mode
        centre.rise(&centreISR);
        break;

        case (L2_sensor) :
        if (clear_flag == true){
            lcd.cls();
            clear_flag = false;
            buggy.stop();
            blueLED.off();
            greenLED.off();
            redLED.off();
        }

        if (s5.getcurrentSample() <= 1.2){
            blueLED.off();
            greenLED.off();
            redLED.on();  // red led for white line
        }else {
            redLED.off();
            greenLED.off();
            blueLED.on(); // blue led for black track
        }

        lcd.locate(0,0);
        lcd.printf("testing far left sensor");

        // switch states 
        down.rise(&downISR); // change sensors to test
        up.rise(&upISR); // go back to encoder mode
        centre.rise(&centreISR);
        break;

        default :
            state = encoder_reading;
        }
    }
}
//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
*/
/* >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
// testing sensor input
int main() {
    // delcare sensors
    IR_LED irled(PB_12);
    // remember to change pins
    sensor s1(PC_4, 500, irled); // L1 sensor
    sensor s2(PB_1, 500, irled); // L2 sensor
    sensor s3(PC_2, 500, irled); // centre sensor
    sensor s4(PC_3, 500, irled); // R1 sensor
    sensor s5(PC_5, 500, irled); // R2 sensor

    //Create encoder object
    Encoder encoder_left(PA_13, PA_14, 0);
    Encoder encoder_right(PB_2, PB_15, 1);

    // declare buggy object
    motor buggy(PC_12, PC_8, PC_10, PC_9, PC_11, encoder_right, encoder_left);
    buggy.right_motor(0.5f);
    buggy.left_motor(0.5f);
        lcd.cls();
        while(1){
        lcd.locate(0,0);
        lcd.printf("PC_2: %.2f  PC_4: %.2f\n", s3.getcurrentSample(), s1.getcurrentSample());
        lcd.printf("PB_3: %.2f  PB_1: %.2f\n", s4.getcurrentSample(), s2.getcurrentSample());
        lcd.printf("PC_5: %.2f\n", s5.getcurrentSample());
        wait(0.5);
        }
}
*/ //>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>.

int main() {
    IR_LED irled(PB_12);
    sensor s1(PC_4, 500); // L1 sensor
    sensor s2(PB_1, 500); // L2 sensor
    sensor s3(PC_2, 500); // centre sensor
    sensor s4(PC_3, 500); // R1 sensor
    sensor s5(PC_5, 500); // R2 sensor

    irled.on();

    while(1){
        lcd.locate(0,0);
        lcd.printf("PC_2: %.2f  PC_4: %.2f\n", s3.getcurrentSample(), s1.getcurrentSample());
        lcd.printf("PB_3: %.2f  PB_1: %.2f\n", s4.getcurrentSample(), s2.getcurrentSample());
        lcd.printf("PC_5: %.2f\n", s5.getcurrentSample());
        wait(0.5);
    }
}