#ifndef FOLLOW_LINE_FAST_H
#define FOLLOW_LINE_FAST_H

#include <Arduino.h>
#include <SensorArray.h>
#include <Motor.h>

class FollowLineFast {
public:
    FollowLineFast();

    void begin();
    void run();

private:
    int searchStep = 3;
    // Sensor and motor objects
    SensorArray lineSensor;
    Motor motorL;
    Motor motorR;

    // Pin configs
    const uint8_t stdby = 27;
    const int NUM_SENSORS = 11;
    const int MUX_PIN_A = 32;
    const int MUX_PIN_B = 33;
    const int MUX_PIN_C = 17;
    const int MUX_PIN_D = 23;
    const int SENSOR_ANALOG_PIN = 4;

    // PID parameters
    int maxSpeed = 150;
    float kp = 45, kd = 500, ki = 0;
    int base_speed = 150;
    float refPosition = 6, error, lastError, PID;

    // Turning state
    char turn = 's';
    uint8_t turnSpeed = 125;
    int16_t rm_speed, lm_speed;
    int turnAttempts = 0;
    const int maxTurnAttempts = 3;
    const uint8_t initialTsp = 125;
    const uint8_t minTsp = 75;

    // Sensor calibration time
    const uint16_t SENSOR_CALIBRATION_TIME = 2000;

    void handleLineSearch(char currentTurn);
};

#endif
