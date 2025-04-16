#include <Arduino.h>
#include <SensorArray.h>

// Hardware definitions
const uint8_t MUX_PINS[] = {32, 33, 17, 23};
const uint8_t SENSOR_ANALOG_PIN = 4;

SensorArray lineSensor(3);

void setup(){
    Serial.begin(115200);

    // Initialize sensor array
    lineSensor.begin(MUX_PINS[0], MUX_PINS[1], MUX_PINS[2], MUX_PINS[3], SENSOR_ANALOG_PIN);
    lineSensor.calibrate(2000);
}

void loop(){
    lineSensor.read();
    for(int i=0; i<3; i++){
        Serial.print(lineSensor.binaryValue[i]);
        Serial.print("\t");
    }
    Serial.println();
    delay(200);
}