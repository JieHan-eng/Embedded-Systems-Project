/*This program demonstrates Nucleo board PWM signal generation using mbed
by flashing the on-chip LED1 (PA_5)
using PWM signal with 50% duty cycle and 0.4s period.
*/
#include "mbed.h" 

class motor{
    public:
    // Constructor
    motor(PinName right_direction, PinName right_mode, PinName right_PWM, PinName left_direction, PinName left_mode, PinName left_PWM, PinName enable_pin): 
    direction_right(right_direction), mode_right(right_mode), PWM_right(right_PWM), direction_left(left_direction), mode_left(left_mode), PWM_left(left_PWM), enable(enable_pin){
        // Initialise the period to 4 seconds
        PWM_right.period(0.4f);
        PWM_left.period(0.4f);

        // Ensure motors don't move when object is first created
        stop();
        // Initialise the motors to be in bipolar mode
        mode_right = 1;
        mode_left = 1;

        // set enable pin
        enable = 1;
    }

    void forward(int seconds){
        // Set direction to forwards
        direction_right = 1;
        direction_left = 1;

        // Set duty to 70%
        PWM_right.write(0.70f);
        PWM_left.write(0.70f);
        wait_ms(seconds);
        stop();
        
    } 

    void reverse(float seconds){
        // Set direction to forwards
        direction_right = 0;
        direction_left = 0;

        // Set duty to 70%
        PWM_right.write(0.70f);
        PWM_left.write(0.70f);
        wait_ms(seconds);
        stop();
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

    void stop(){
        PWM_right.write(0.50f);
        PWM_left.write(0.50f);
    }
};

int main() {
    motor buggy(D8, D7, D3, D4, D1, D5, D2);
    while(1){
    buggy.forward(5000);
    }
}