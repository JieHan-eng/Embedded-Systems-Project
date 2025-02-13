#ifndef ENCODER_H
#define ENCODER_H

#include "mbed.h"
#include <math.h>

class Encoder{

    private: 
    InterruptIn pulseA;
    InterruptIn pulseB;
    int currCountA; 
    int currCountB;
    int prevCountA;
    int prevCountB;
    float dt = 0.0005f;
    Timeout timeout; 

    public: 
    Encoder(PinName pulsePinA, PinName pulsePinB, int Acount, int Bcount) 
    : pulseA(pulsePinA), pulseB(pulsePinB), currcountA(Acount), currcountB(Bcount){

       pulseA.rise(callback(this, &Encoder::ISRincrementA));
       pulseB.rise(callback(this, &Encoder::ISRincrementB));
       currCountA = 0;
       currCountB = 0;
       prevCountA = 0;
       prevCountB = 0;
    }

    void ISRincrementA(void){
        currCountA++;
        
    }

    void ISRincrementB(void){
        currCountB++;
    }

    void currentCount(void){
        currCountA = getPulseA();
        currCountB = getPulseB();
    }

    int getPulseA(void){
        return 2*currCountA;
    }

    int getPulseB(void){
        return 2*currCountB;
    }

    float calcVelocity(void){
        prevCountA = getPulseA();
        timeout.attach(callback(this, &Encoder::currentCount), dt);
        float velocity = (currCountA - prevCountA) / dt;

        return velocity;
    }

    float getRPM(void){
        return calcVelocity()* (60/(2*M_PI));
    }

}

#endif
