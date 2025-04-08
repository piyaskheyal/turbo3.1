#ifndef SENSORARRAY_H
#define SENSORARRAY_H
// #define MIN_ADC_VALUE 0
// #define MAX_ADC_VALUE 4095
// #define MUX_READ_DELAY_US 100
// #define MUX_CHANNELS 14
constexpr int MIN_ADC_VALUE = 0;
constexpr int MAX_ADC_VALUE = 4095;
constexpr int MUX_READ_DELAY_US = 100;
constexpr int MUX_CHANNELS = 14;

#include <Arduino.h>

class SensorArray {
public:
    // Variables
    int* threshold;
    int* sensorValue;                            // Array to store sensor readings
    int* binaryOutput;                 // Array to store binary output (1 or 0)
    float avg;                         // Average position
    int sensorSum;                        // Sum of sensor readings
    int sum;                           // Total active sensor count
    byte sensorpinnumber;              // Number of sensors

    SensorArray(byte numPins);         // Constructor to initialize the array size
    ~SensorArray();                    // Destructor to free dynamically allocated memory
    void get_position();               // Method to calculate PID-based reading
    void read();                       // Method to calculate simple sensor reading
    void calibrate(uint32_t duration_ms);  // Method to calibrate sensor thresholds

    void begin(int a, int b, int c, int d, byte analog); // To set the pin for D C B A and Analog pin

private:
    byte sensorpin;                   // analog sensor pins
    int* position;                     // Array of positions for each sensor
    //int* threshold;                    // Threshold values for each sensor
    byte mux_table[14][4];             // Multiplexar signal table
    void mux_point(int ch_Addr);       // Mux point function
    int A, B, C, D;
};

#endif
