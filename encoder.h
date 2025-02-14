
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
        volatile float velocity;

        void updateVelocity() {
            int count = getPulse();
            velocity = (count - prevCountA) / dt;
            prevCountA = count;
        }
    
    public:
        Encoder(PinName pulsePinA, PinName pulsePinB) 
            : pulseA(pulsePinA), pulseB(pulsePinB), velocity(0.0f) {
            dt = 0.00005f;
            currCountA = 0;
            prevCountA = 0;
    
            pulseA.rise(callback(this, &Encoder::ISRincrement));
            //pulseB.rise(callback(this, &Encoder::ISRincrementB));

            velocityTicker.attach(callback(this, &Encoder::updateVelocity), dt);
            }
        
        void reset(void) {
            currCountA = 0;
            currCountB = 0;
        }
        void ISRincrement() {
    if (pulseA.read()) {  // If A is HIGH when B rises
        currCountA++;  // clockwise
    } else {
        currCountA--;  // counterclockwise
    }
}
    

        int getPulse() {
            return 2 * currCountA;
        }
    
        float getVelocity() {
            return velocity;
        }
    
    
        float getMotorRPM() {
            return velocity * (60/256); // anglular speed
        }
        float getWheelRPM(){
            
            return getMotorRPM() / 3;
    };

        

#endif
