#include "SensorArray.h"

// Constructor to initialize dynamic arrays and default values
SensorArray::SensorArray(byte numPins)
    : sensorpinnumber(numPins), avg(0), sensorSum(0), sum(0) {
    position = new int[sensorpinnumber];
    threshold = new int[sensorpinnumber];
    // filteredVal = new int[sensorpinnumber];
    sensorValue = new int[sensorpinnumber];
    binaryValue = new int[sensorpinnumber]; // Initialize binary output array

    byte temp_mux_table[MUX_CHANNELS][4] = {
        { 0, 0, 0, 0 },  //0
        { 0, 0, 0, 1 },  //1
        { 0, 0, 1, 0 },  //2
        { 0, 0, 1, 1 },  //3
        { 0, 1, 0, 0 },  //4
        { 0, 1, 0, 1 },  //5
        { 0, 1, 1, 0 },  //6
        { 0, 1, 1, 1 },  //7
        { 1, 0, 0, 0 },  //8
        { 1, 0, 0, 1 },  //9
        { 1, 0, 1, 0 },  //10
        { 1, 0, 1, 1 },  //11
        { 1, 1, 0, 0 },  //12
        { 1, 1, 0, 1 },  //13
    };

    // Copy values from temp_mux_table to mux_table
    for (int i = 0; i < MUX_CHANNELS; i++) {
        for (int j = 0; j < 4; j++) {
            mux_table[i][j] = temp_mux_table[i][j];
        }
    }

    // Initialize position values, starting from 1 for each sensor position
    for (byte i = 0; i < sensorpinnumber; i++) {
        position[i] = i + 1;
    }
}

// Destructor to free dynamically allocated arrays
SensorArray::~SensorArray() {
    delete[] position;
    delete[] threshold;
    delete[] sensorValue;
    delete[] binaryValue;
}

void SensorArray::mux_point(int ch_Addr){
    digitalWrite(D, mux_table[ch_Addr][0]);
    digitalWrite(C, mux_table[ch_Addr][1]);
    digitalWrite(B, mux_table[ch_Addr][2]);
    digitalWrite(A, mux_table[ch_Addr][3]);
}

// Method to calibrate sensor threshold values for a specified duration
void SensorArray::calibrate(uint32_t duration_ms) {
    uint32_t startTime = millis();

    int* minVal = new int[sensorpinnumber];
    int* maxVal = new int[sensorpinnumber];

    for (byte i = 0; i < sensorpinnumber; i++) {
        minVal[i] = MAX_ADC_VALUE; // For ESP32
        maxVal[i] = MIN_ADC_VALUE;
    }

    while (millis() - startTime < duration_ms) {
        for (byte i = 0; i < sensorpinnumber; i++) {
            mux_point(i);
            int reading = analogRead(sensorpin);
            if (reading < minVal[i]) minVal[i] = reading;
            if (reading > maxVal[i]) maxVal[i] = reading;
            delayMicroseconds(MUX_READ_DELAY_US);
        }
    }

    for (byte i = 0; i < sensorpinnumber; i++) {
        threshold[i] = (minVal[i] + maxVal[i]) / 2;
    }

    delete[] minVal;
    delete[] maxVal;
}


// Method to calculate PID-based reading (average position of the IR array)
void SensorArray::get_position() {
    read(); // Populate sensorValue, sum, sensor
    avg = (sum > 0) ? (sensorSum / (sum * 1.0)) : 0;
}

// Method to calculate simple sensor reading (without PID calculation)
void SensorArray::read() {
    sensorSum = 0;
    sum = 0;
    for (byte i = 0; i < sensorpinnumber; i++) {
        mux_point(i);
        sensorValue[i] = analogRead(sensorpin);
        binaryValue[i] = (sensorValue[i] > threshold[i]) ? 1 : 0; // Binary thresholding
        sensorSum += binaryValue[i] * position[i];
        sum += binaryValue[i];
    }
    // for debugging
    // for(byte i = 0; i<sensorpinnumber; i++){
    //     Serial.print(binaryValue[i]);
    //     Serial.print("\t");
    // }
    // Serial.println();
    // delay(200);
}

void SensorArray::begin(int a, int b, int c, int d, byte analog){
    sensorpin = analog;
    A = a;
    B = b;
    C = c;
    D = d;

    pinMode(sensorpin, INPUT);
    pinMode(A, OUTPUT);
    pinMode(B, OUTPUT);
    pinMode(C, OUTPUT);
    pinMode(D, OUTPUT);
}
