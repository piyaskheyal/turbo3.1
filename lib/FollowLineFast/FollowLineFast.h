#ifndef FOLLOWLINEFAST_H
#define FOLLOWLINEFAST_H

#include <Arduino.h>
#include <SensorArray.h>
#include <Motor.h> // Include Motor.h

class FollowLineFast {
public:
    // Constructor with motor and sensor pin setup (no motor pins in the constructor)
    FollowLineFast(int numSensors, int sensorPin, int stdbyPin, int baseSpeed, int maxSpeed);
    
    // Method to execute the line-following logic
    void execute();

private:
    SensorArray lineSensor;    // Sensor array object
    Motor motorL;              // Left motor object
    Motor motorR;              // Right motor object

    int base_speed;            // Base speed of the motors
    int maxSpeed;              // Maximum speed for the motors
    char turn;                 // Direction the robot is turning
    int turnAttempts;          // Number of turn attempts
    const int maxTurnAttempts = 3; // Maximum allowed turn attempts

    float refPosition = 6;     // Reference position for PID control
    float error, lastError, PID;  // PID variables

    int lm_speed, rm_speed;   // Left and right motor speeds

    // PID tuning parameters
    float kp = 45, kd = 500, ki = 0;

    // Method to follow the line using PID control
    void followLinePID();

    // Method to handle line searching when the sensor loses track
    void handleLineSearch(char currentTurn);
};

#endif
