#ifndef ENCODER_H
#define ENCODER_H

#include "mbed.h"
#define M_PI 3.1415926536

class Encoder {
    private:
        DigitalIn pulseA;
        InterruptIn pulseB;
        volatile int currCountA, currCountB;
        volatile int prevCountA, prevCountB;
        float dt;
        Ticker velocityTicker;
        volatile float velocity;
        float radPerSec;
        bool side;
        volatile float dir;

        void updateVelocity() {
            int count = getPulse();
            velocity = (count - prevCountA) / dt;
            prevCountA = count;
        }
    
    public:
        Encoder(PinName pulsePinA, PinName pulsePinB, bool side_enc) 
            : pulseA(pulsePinA), pulseB(pulsePinB), side(side_enc), velocity(0.0f) {
            dt = 0.1f;
            currCountA = 0;
            prevCountA = 0;
    
            pulseB.rise(callback(this, &Encoder::ISRincrement));

            velocityTicker.attach(callback(this, &Encoder::updateVelocity), dt);
            }
        

        void reset(void) {
            currCountA = 0;
            currCountB = 0;
        }
        void ISRincrement() {
            if (side) {
                if (pulseA.read()) {  // If A is HIGH when B rises
                    currCountA++;  // clockwise
                    dir = 1;
                } else {
                    currCountA--;  // counterclockwise
                    dir = -1;
                }
            }
            else {
                if (pulseA.read()) {  // If A is HIGH when B rises
                    currCountA--;  // clockwise
                    dir = -1;
                } else {
                    currCountA++;  // counterclockwise
                    dir = 1;
                }
            }
}
    

        int getPulse() {
            return 2 * currCountA;
        }
    
        float getVelocity() {
            return velocity;
        }

        
    
    
        float getMotorRPM() {
            return velocity * (60.0f/256.0f); // anglular speed
        }
        float getWheelRPM(){
            
            return getMotorRPM() / 3;

        }
        float getLinearVelocity(){
            radPerSec = getWheelRPM() * ((2*M_PI)/60);
            return (radPerSec * 0.0375);
        }

        float direction(){
            return dir;
        }


}; 

#endif
