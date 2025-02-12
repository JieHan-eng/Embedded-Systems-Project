#include "mbed.h" 
#include "C12832.h"                      //Imports the library for the LCD screen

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

class Potentiometer{                                 //Begin Potentiometer class definition
private:                                            //Private data member declaration
    AnalogIn inputSignal;                           //Declaration of AnalogIn object
    float VDD, currentSampleNorm, currentSampleVolts; //Float variables to speficy the value of VDD and most recent samples

public:                                             // Public declarations
    Potentiometer(PinName pin, float v) : inputSignal(pin), VDD(v) {}   //Constructor - user provided pin name assigned to AnalogIn...
                                                                        //VDD is also provided to determine maximum measurable voltage
    float amplitudeVolts(void)                      //Public member function to measure the amplitude in volts
    {
        return (inputSignal.read()*VDD);            //Scales the 0.0-1.0 value by VDD to read the input in volts
    }
    
    float amplitudeNorm(void)                       //Public member function to measure the normalised amplitude
    {
        return inputSignal.read();                  //Returns the ADC value normalised to range 0.0 - 1.0
    }
    
    void sample(void)                               //Public member function to sample an analogue voltage
    {
        currentSampleNorm = inputSignal.read();       //Stores the current ADC value to the class's data member for normalised values (0.0 - 1.0)
        currentSampleVolts = currentSampleNorm * VDD; //Converts the normalised value to the equivalent voltage (0.0 - 3.3 V) and stores this information
    }
    
    float getCurrentSampleVolts(void)               //Public member function to return the most recent sample from the potentiometer (in volts)
    {
        return currentSampleVolts;                  //Return the contents of the data member currentSampleVolts
    }
    
    float getCurrentSampleNorm(void)                //Public member function to return the most recent sample from the potentiometer (normalised)
    {
        return currentSampleNorm;                   //Return the contents of the data member currentSampleNorm  
    }

};

class SamplingPotentiometer : public Potentiometer {
private:
 float samplingFrequency, samplingPeriod;
 Ticker sampler;
public:
    SamplingPotentiometer(PinName p, float v, float fs) : Potentiometer(p, v), samplingFrequency(fs) {
    samplingPeriod = 1.0f / samplingFrequency; // Calculate the period from the frequency
    sampler.attach(callback(this, &Potentiometer::sample), samplingPeriod);
    }
};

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
        lcd.printf("Period: 0.5s   0.5s");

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
        }
        // insert encoder code here
        lcd.locate(0, 0);
        lcd.printf("Encoderrrrrrrrr");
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
        buggy.forward(300);
        wait(1);
        buggy.turn_right(230); // 90 degree turn
        wait(1);
        buggy.forward(300);
        wait(1);
        buggy.turn_right(230); // 90 degree turn 
        wait(1);
        buggy.forward(300);
        wait(1);
        buggy.turn_right(230); // 90 degree turn
        wait(1);
        buggy.forward(300);
        wait(1);
        buggy.turn_right(420); // 180 degree turn to change direction
        wait(1);
        // buggy moves in a square in other direction
        buggy.forward(300);
        wait(1);
        buggy.turn_left(230); // 90 degree turn
        wait(1);
        buggy.forward(300);
        wait(1);
        buggy.turn_left(230); // 90 degree turn 
        wait(1);
        buggy.forward(300);
        wait(1);
        buggy.turn_left(230); // 90 degree turn
        wait(1);
        buggy.forward(300);
        wait(1);
        buggy.turn_left(230); // 90 degree turn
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