#ifndef SENSORINPUT_H
#define SENSORINPUT_H


#include "mbed.h"

class sensor {
    private:
        AnalogIn s;
        float samplingFrequency, VDD, currentsample;
        Ticker sampler;
        VDD = 5f;
    
    public:
        sensor(PinName sensor, float frequency) : s(sensor), samplingFrequency(frequency){
            sampler.attach(callback(this, &sensor::sample), 1/samplingFrequency);
        };

        void sample(void) {
            currentsample = s.read() * VDD;
        }

        float getcurrentSample(void) {
            return currentSample;
        }

}

class IR_LED {
    private:
        DigitalOut ir;
        float frequency;
        Ticker sampler;
        bool state = 0;

    public:
        IR_LED(PinName ledPin, float f) : ir(ledPin), frequency(f){
            sampler.attach(callback(this, &IR_LED::toggle), 1/(2*frequency));
        }

        void toggle(void) {
            state = !state;
            ir = state;
        }
}

#endif
