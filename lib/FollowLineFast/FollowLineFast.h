#pragma once

#include <SensorArray.h>
#include <Motor.h>

class FollowLineFast {
public:
    struct Config {
        int kp;          // Proportional gain
        int kd;          // Derivative gain
        int ki;          // Integral gain
        int baseSpeed;     // Base movement speed
        int maxSpeed;      // Maximum allowed speed
        float refPosition; // Reference position
        float positionTolerance; // Position tolerance
        uint8_t recoverySpeed;   // Recovery speed
    };

    Config config;

    FollowLineFast(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config& config);
    char getLastTurn() const;
    void execute();

private:
    void followLinePID();
    void handleLineSearch(char currentTurn);
    bool isApproximatelyEqual(float a, float b) const;

    SensorArray& sensor;
    Motor& leftMotor;
    Motor& rightMotor;
    
    // Runtime state
    float error = 0;
    float lastError = 0;
    float PID = 0;
    char currentTurn = 's';
    int turnAttempts = 0;
    
    // Constants
    static constexpr int maxTurnAttempts = 3;
    static constexpr uint8_t initialTsp = 125;
    static constexpr uint8_t minTsp = 75;
    static constexpr uint8_t searchStep = 15;
    static constexpr float pidSmoothingFactor = 0.2f;
    static constexpr float turnBias = 0.7f; // 70% speed differential for turns
};