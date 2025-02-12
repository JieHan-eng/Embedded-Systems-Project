#ifndef ENCODER_H
#define ENCODER_H

#include "mbed.h"
#include <math.h>

class Encoder{

    private: 

    int currCountA; 
    int currCountB;
    int prevCountA;
    int prevCountB ;
    float dt = 0.0005f;
    Timer timer; 

    public: 
    Encoder(PinName pulsePinA, PinName pulsePinB, int Acount, int Bcount) 
    : pulseA(pulsePinA), pulseB(pulsePinB), countA(Acount), countB(Bcount){

       currCountA = 0;
       currCountB = 0;
       prevCountA = 0;
       prevCountB = 0;
    }

    void ISRincrementA(){
        currCountA++;
        
    }

    void ISRincrementB(){
        currCountB++;
    }

    int getPulseA(){
        return 2*currCountA;
    }

    int getPulseB(){
        return 2*currCountB;
    }

    float calcVelocity(){
        timer.reset();
        timer.start();
        prevCountA = getPulseA();
        while (timer.read() < dt){};
        currCountA = getPulseA();
        timer.stop();

        return (getPulseA() - prevCountA)/dt;
    }

    float getRPM(){
        return calcVelocity()* (60/2*pi);
    }

}

#endif
