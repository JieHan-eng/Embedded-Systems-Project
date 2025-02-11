#include "mbed.h"

class sensor {
    private:
        AnalogIn s;
        float samplingFrequency, VDD, currentsample;
        Ticker sampler;
    
    public:
        sensor(PinName sensor) : s(sensor){
            sampler.attach(callback(this, &sensor::sample), 1/samplingFrequency);
        };

        void sample(void) {
            currentsample = s.read() * VDD;
        }

}


int main() {
  
}
