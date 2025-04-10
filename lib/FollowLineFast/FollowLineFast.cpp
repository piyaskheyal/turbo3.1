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
    if (sensor.sensorSum == 0) {
        leftMotor.run(0);
        rightMotor.run(0);
        delay(15); // Brief pause before recovery
        if(currentTurn != 's'){
            takeTurn(currentTurn);
            searchForLine(2000);
        }else{
            takeTurn('l');
            searchForLine(2000);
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


    bool rightTurn = (sensor.binaryValue[9] == 1 || sensor.binaryValue[10] == 1) && (sensor.binaryValue[0] == 0 || sensor.binaryValue[1] == 0);
    bool leftTurn = (sensor.binaryValue[0] == 1 || sensor.binaryValue[1] == 1) && (sensor.binaryValue[9] == 0 || sensor.binaryValue[10] == 0);
    bool intersection = ((sensor.binaryValue[9] == 1 || sensor.binaryValue[10] == 1) && (sensor.binaryValue[0] == 1 || sensor.binaryValue[1] == 1) && (sensor.binaryValue[4] == 1 || sensor.binaryValue[5] == 1 || sensor.binaryValue[6] == 1));
    // Update turn direction based on error
    if(rightTurn) currentTurn = 'r';
    else if(leftTurn) currentTurn = 'l';

    if(intersection){
        delay(150);
        takeTurn('l');
        searchForLeftLine(2000);
    }
}

void FollowLineFast::takeTurn(char currentTurn) {
    if (currentTurn == 'r') {
        leftMotor.run(turnSpeed);
        rightMotor.run(-turnSpeed * turnBias);
    } else if (currentTurn == 'l') {
        leftMotor.run(-turnSpeed * turnBias);
        rightMotor.run(turnSpeed);
    }
}

bool FollowLineFast::searchForLine(uint32_t timeout) {
    uint32_t startTime = millis();
    while ((millis() - startTime) < timeout) {
        sensor.get_position();
        if (sensor.avg > 2 && sensor.avg < 10) {
            currentTurn = 's';
            return true;
        }
    }
    return false;
}

bool FollowLineFast::searchForLeftLine(uint32_t timeout) {
    uint32_t startTime = millis();
    while ((millis() - startTime) < timeout) {
        sensor.read();
        if (sensor.binaryValue[0] == 1 || sensor.binaryValue[1] == 1) {
            currentTurn = 's';
            return true;
        }
    }
    return false;
}