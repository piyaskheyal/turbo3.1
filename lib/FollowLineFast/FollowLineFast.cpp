#include "FollowLineFast.h"
#include <Arduino.h>

FollowLineFast::FollowLineFast(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config& config)
    : sensor(sensor),
      leftMotor(leftMotor),
      rightMotor(rightMotor),
      config(config) {}

void FollowLineFast::execute() {
    followLinePID();
}

bool FollowLineFast::isApproximatelyEqual(float a, float b) const {
    return fabs(a - b) <= config.positionTolerance;
}

char FollowLineFast::getLastTurn() const {
    return currentTurn;
}

void FollowLineFast::followLinePID() {
    sensor.read();

    // Handle line loss detection and recovery
    if (sensor.sensorSum == 0 && currentTurn != 's') {
        leftMotor.run(0);
        rightMotor.run(0);
        delay(15); // Brief pause before recovery
        handleLineSearch(currentTurn);

        uint32_t startTime = millis();
        constexpr uint32_t maxSearchTime = 2000;
        uint8_t stableReadCount = 0;

        // Search for line with timeout
        while (stableReadCount < 3 && (millis() - startTime < maxSearchTime)) {
            sensor.read();
            if (sensor.sensorSum > 0) {
                if (++stableReadCount >= 3) {
                    turnAttempts = 0;
                    currentTurn = 's';
                }
            } else {
                stableReadCount = 0;
            }
        }
    }

    // Calculate PID values
    sensor.get_position();
    error = config.refPosition - sensor.avg;
    PID = (pidSmoothingFactor * PID) + 
         ((1 - pidSmoothingFactor) * (error * config.kp + config.kd * (error - lastError)));
    lastError = error;

    // Calculate motor speeds
    int16_t lm_speed = config.baseSpeed - PID;
    int16_t rm_speed = config.baseSpeed + PID;

    // Constrain speeds to safe limits
    lm_speed = constrain(lm_speed, -config.maxSpeed, config.maxSpeed);
    rm_speed = constrain(rm_speed, -config.maxSpeed, config.maxSpeed);

    // Apply motor speeds
    leftMotor.run(lm_speed);
    rightMotor.run(rm_speed);

    // Update turn direction based on error
    if((sensor.binaryValue[7] == 1 || sensor.binaryValue[8] == 1 || sensor.binaryValue[9] == 1 || sensor.binaryValue[10] == 1) && (sensor.binaryValue[0] == 0 || sensor.binaryValue[1] == 0 || sensor.binaryValue[2] == 0 || sensor.binaryValue[3] == 0)) currentTurn = 'r';
    else if((sensor.binaryValue[0] == 1 || sensor.binaryValue[1] == 1 || sensor.binaryValue[2] == 1 || sensor.binaryValue[3] == 1) && (sensor.binaryValue[7] == 0 || sensor.binaryValue[8] == 0 || sensor.binaryValue[9] == 0 || sensor.binaryValue[10] == 0)) currentTurn = 'l';
    // currentTurn = (error < -4) ? 'r' : (error > 4) ? 'l' : 's';

    // Handle special sensor cases
    if (sensor.sensorSum == sensor.sensorpinnumber) {
        delay(20); // Confirm full line detection
        if (sensor.sensorSum == sensor.sensorpinnumber) {
            leftMotor.run(0);
            rightMotor.run(0);
        }
    } else if (sensor.sensorSum == 0) {
        delay(20); // Confirm line loss
        if (sensor.sensorSum == 0) {
            currentTurn = 'l'; // Default right turn if line lost
        } else if (isApproximatelyEqual(sensor.avg, config.refPosition)) {
            currentTurn = 's';
        }
    }
}

void FollowLineFast::handleLineSearch(char currentTurn) {
    turnAttempts = (turnAttempts < maxTurnAttempts) ? turnAttempts + 1 : maxTurnAttempts;

    uint8_t turnSpeed = initialTsp - (turnAttempts * searchStep);
    turnSpeed = (turnSpeed < minTsp) ? minTsp : turnSpeed;

    if (turnAttempts >= maxTurnAttempts) {
        // Forward recovery move
        leftMotor.run(config.recoverySpeed);
        rightMotor.run(config.recoverySpeed);
        delay(300);
        turnAttempts = 0;
        return;
    }

    // Execute turn with bias
    if (currentTurn == 'r') {
        leftMotor.run(turnSpeed);
        rightMotor.run(-turnSpeed * turnBias);
    } else if (currentTurn == 'l') {
        leftMotor.run(-turnSpeed * turnBias);
        rightMotor.run(turnSpeed);
    }
}