#include <Arduino.h>
#include <SensorArray.h>

// Number of channels in the mux (matches your mux_table)
#define NUM_SENSORS 12

// MUX control pins
#define MUX_PIN_A 32
#define MUX_PIN_B 33
#define MUX_PIN_C 17
#define MUX_PIN_D 23

// Analog pin connected to the mux output
#define SENSOR_ANALOG_PIN 4

SensorArray lineSensor(NUM_SENSORS);  // Create an object of SensorArray

void setup() {
    Serial.begin(115200);             // Start serial communication
    delay(1000);                      // Small delay to ensure Serial is ready

    lineSensor.begin(MUX_PIN_A, MUX_PIN_B, MUX_PIN_C, MUX_PIN_D, SENSOR_ANALOG_PIN);

    Serial.println("Calibrating sensors...");
    lineSensor.calibrate(2000);       // Calibrate for 2 seconds
    Serial.println("Calibration complete.\n");
}

void loop() {
    lineSensor.get_position();                // Read all sensors
    Serial.print("AVG: ");
    Serial.println(lineSensor.avg);
    for(int i = 0; i<11; i++){
        Serial.print(lineSensor.binaryValue[i]);
        Serial.print("\t");
    }
    Serial.println();
    delay(100);                       // Delay between readings
}