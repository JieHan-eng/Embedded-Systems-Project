#ifndef SIMPLESENSOR_H
#define SIMPLESENSOR_H

#include <mbed.h>

class IR_LED {
    private:
        DigitalOut ir;
        bool state;

    public:
        IR_LED(PinName ledPin) : ir(ledPin){
            state = 0;
        }

        void on(void) {
            ir = 1;
            state = 1;
        }

        void off(void) {
            ir = 0;
            state = 0;
        }
};

class sensor {
    private:
        AnalogIn s;
        float samplingFrequency, VDD, currentSample, ambientSample;
        Ticker sampler;
        
    public:
        sensor(PinName sensor, float frequency) : s(sensor), samplingFrequency(frequency){
            VDD = 5;
            sampler.attach(callback(&sensor::ambient), 1/(2*samplingFrequency));
        };

    void ambient(void) {
        currentSample = s.read();
    }
        
    float getcurrentSample(void) {
        return currentSample;
    }

};

#endif