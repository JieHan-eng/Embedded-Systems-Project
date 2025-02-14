#ifndef ENCODER_H
#define ENCODER_H

#include "mbed.h"
#define M_PI 3.1415926536

class Encoder {
    private:
        InterruptIn pulseA;
        InterruptIn pulseB;
        volatile int currCountA, currCountB;
        volatile int prevCountA, prevCountB;
        float dt;
        Ticker velocityTicker;
        volatile float velocityA;
    
    public:
        Encoder(PinName pulsePinA, PinName pulsePinB) 
            : pulseA(pulsePinA), pulseB(pulsePinB), velocityA(0.0f) {
            dt = 0.00005f;
            currCountA = 0;
            prevCountA = 0;
    
            pulseA.rise(callback(this, &Encoder::ISRincrementA));
            pulseB.rise(callback(this, &Encoder::ISRincrementB));

            velocityTicker.attach(callback(this, &Encoder::updateVelocity), dt);
            }
        
        void reset(void) {
            currCountA = 0;
            currCountB = 0;
        }
        void ISRincrementA() {
    if (pulseB.read()) {  // If B is HIGH when A rises
        currCountA--;  // Clockwise
    } else {
        currCountA++;  // Counterclockwise
    }
}
    
      void ISRincrementB() {
    if (pulseA.read()) {  // If A is HIGH when B rises
        currCountB++;  // Counterclockwise
    } else {
        currCountB--;  // Clockwise
    }
}
    
        int getPulseA() {
            return 2 * currCountA;
        }

        int getPulseB() {
            return 2 * currCountB;
        }
    
        float getVelocity() {
            return velocityA;
        }
    
        void updateVelocity() {
            int count = getPulseA();
            velocityA = (count - prevCountA) / dt;
            prevCountA = count;
        }
    
        float getMotorRPM() {
            return velocityA * (60/256); // anglular speed
        }
        float getWheelRPM(){
            
            return getMotorRPM() / 3;
    };

        

#endif
