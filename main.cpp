/*This program demonstrates Nucleo board PWM signal generation using mbed
by flashing the on-chip LED1 (PA_5)
using PWM signal with 50% duty cycle and 0.4s period.
*/
#include "mbed.h"
 
PwmOut motor(D5);	//set PA_5 "LED1" as PwmOut
DigitalOut enable(D7);
DigitalOut mode(D4);
DigitalOut direction(D2);
 
int main() {
    direction = 0; //set direction of motor
    mode = 1; // set mode to bipolar
    enable = 1; // enabling pin set to high
    motor.period(1.0f);      // 4 second period
    motor.write(0.7f);      // 50% duty cycle, relative to period
    while(1);
}