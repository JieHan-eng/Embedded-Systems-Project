#ifndef SENSORINPUT_H
#define SENSORINPUT_H


#include "mbed.h"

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
        static Ticker sampler;
        static IR_LED* ir;
        static sensor* Sensors[7];
        static int count;

        static void ambient(void) {
            ir->off();
            for (int i = 0; i < count; i++) {
                Sensors[i]->ambientSample = Sensors[i]->s.read();
            }

            ir->on();
            for (int i = 0; i < count; i++) {
                Sensors[i]->currentSample = (Sensors[i]->s.read() - Sensors[i]->ambientSample);
            }
        }
        
    public:
        sensor(PinName sensor, float frequency, IR_LED& ir_control) : s(sensor), samplingFrequency(frequency){
            VDD = 5;
            
            if (count == 0){
                ir = &ir_control;
            }
            
            if (count < 7) {
                Sensors[count++] = this;
            }

            if (count == 1) {
                sampler.attach(callback(&sensor::ambient), 1/(2*samplingFrequency));
            }
        };
      
        float getcurrentSample(void) {
            return currentSample;
        }

};

Ticker sensor::sampler;
IR_LED* sensor::ir = NULL;
sensor* sensor::Sensors[7] = {NULL};
int sensor::count = 0;

#endif