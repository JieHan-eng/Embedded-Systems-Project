#ifndef ENCODER_H
#define ENCODER_H

#include "mbed.h"
#include <math.h>

class Encoder {
    private:
        InterruptIn pulseA;
        InterruptIn pulseB;
        volatile int currCountA, currCountB;
        volatile int prevCountA, prevCountB;
        float dt = 0.0005f;
        Ticker velocityTicker;
        volatile float velocityA;
    
    public:
        Encoder(PinName pulsePinA, PinName pulsePinB) 
            : pulseA(pulsePinA), pulseB(pulsePinB), velocityA(0.0f) {
            
            currCountA = 0;
            prevCountA = 0;
    
            pulseA.rise(callback(this, &Encoder::ISRincrementA));
            pulseB.rise(callback(this, &Encoder::ISRincrementB));

            velocityTicker.attach(callback(this, &Encoder::updateVelocity), dt);
        }
    
        void ISRincrementA() {
            currCountA++;
        }
    
        void ISRincrementB() {
            currCountB++;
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
    
        float getRPM() {
            return velocityA * (60 / (2 * PI));
        }
    };

#endif
