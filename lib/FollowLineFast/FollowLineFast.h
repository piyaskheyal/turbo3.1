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
    void takeTurn(char currentTurn);
    bool isApproximatelyEqual(float a, float b) const;
    bool searchForLine(uint32_t timeout);

    SensorArray& sensor;
    Motor& leftMotor;
    Motor& rightMotor;
    
    // Runtime state
    float error = 0;
    float lastError = 0;
    float PID = 0;
    char currentTurn = 's';
    uint8_t turnSpeed = 75;

    int turnAttempts = 0;
    static constexpr int maxTurnAttempts = 3;
    static constexpr float pidSmoothingFactor = 0.2f;
    static constexpr float turnBias = 0.7f; // 70% speed differential for turns
};