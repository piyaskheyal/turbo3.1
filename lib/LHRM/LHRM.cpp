#include "LHRM.h"
#include <Arduino.h>

LHRM::LHRM(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config& config)
    : sensor(sensor),
      leftMotor(leftMotor),
      rightMotor(rightMotor),
      config(config)
{}

void LHRM::execute() {
    sensor.read(); // <-- Moved up so we can use it for all-black check

    bool allBlack = (sensor.sum == sensor.sensorpinnumber);
    exitFlag = false;

    if (allBlack) {
        if (!allBlackDetected) {
            allBlackDetected = true;
            allBlackStartTime = millis();
        } else if (millis() - allBlackStartTime >= stopDuration) {
            currentState = STOPPED;
            exitFlag = true;
            return;
        }
    } else {
        allBlackDetected = false;
    }

    // Don't continue if stopped
    if (currentState == STOPPED) return;

    // Now check other states
    if (currentState == DETECTING_INTERSECTION) {
        handleDetectingIntersection();
        return;
    }    

    if (currentState == CENTERING) {
        handleCentering();
        return;
    }

    followLinePID(); // This still contains the main loop logic
}
    

bool LHRM::isApproximatelyEqual(float a, float b) const {
    return fabs(a - b) <= positionTolerance;
}

char LHRM::getLastTurn() const {
    return currentTurn;
}

void LHRM::followLinePID() {
    sensor.read();

    bool allBlack = (sensor.sum == sensor.sensorpinnumber);
    exitFlag = false;
    if (allBlack) {
        if (!allBlackDetected) {
            allBlackDetected = true;
            allBlackStartTime = millis();
        } else if (millis() - allBlackStartTime >= stopDuration) {
            currentState = STOPPED;
            exitFlag = true;
            return;
        }
    } else {
        allBlackDetected = false;
    }

    // Handle line loss with overshoot
    if (sensor.sensorSum == 0 && currentState == FOLLOWING) {
        if (!lineLossDetected) {
            lineLossDetected = true;
            lineLossTime = millis();
        }

        if (!overshootAfterLossDone) {
            // Continue moving forward for a short overshoot time
            if (millis() - lineLossTime < config.overshootDelay) { // overshootDelay can be reused
                leftMotor.run(config.baseSpeed);
                rightMotor.run(config.baseSpeed);
                return;
            } else {
                overshootAfterLossDone = true;
            }
        }

        // After overshoot, stop and turn
        leftMotor.run(0);
        rightMotor.run(0);
        currentState = TURNING;
        stateStartTime = millis();
    }
    else if (lineLossDetected) {
        // Reset line loss state if line is seen again
        lineLossDetected = false;
        overshootAfterLossDone = false;
    }

    // State machine
    switch(currentState) {
        case FOLLOWING:
            handleFollowing();
            break;
            
        case TURNING:
            handleTurning();
            break;
            
        case SEARCHING_LINE:
            handleSearchingLine();
            break;
            
        case SEARCHING_LEFT_LINE:
            handleSearchingLeftLine();
            break;
            
        case STOPPED:
            return;
    }
}

void LHRM::handleFollowing() {
    sensor.get_position();
    error = refPosition - sensor.avg;
    PID = (pidSmoothingFactor * PID) + 
         ((1 - pidSmoothingFactor) * (error * config.kp + config.kd * (error - lastError)));
    lastError = error;

    int16_t lm_speed = config.baseSpeed - PID;
    int16_t rm_speed = config.baseSpeed + PID;
    lm_speed = constrain(lm_speed, -config.maxSpeed, config.maxSpeed);
    rm_speed = constrain(rm_speed, -config.maxSpeed, config.maxSpeed);
    leftMotor.run(lm_speed);
    rightMotor.run(rm_speed);

    bool rightTurn = (sensor.binaryValue[9] || sensor.binaryValue[10]) && 
                 !(sensor.binaryValue[0] || sensor.binaryValue[1]);
    bool leftTurn = (sensor.binaryValue[0] || sensor.binaryValue[1]) && 
                    !(sensor.binaryValue[9] || sensor.binaryValue[10]);
    bool intersection = (sensor.binaryValue[9] || sensor.binaryValue[10]) && 
                        (sensor.binaryValue[0] || sensor.binaryValue[1]) && 
                        (sensor.binaryValue[4] || sensor.binaryValue[5] || sensor.binaryValue[6]);

    bool leftPresence = (sensor.binaryValue[0] && sensor.binaryValue[1] && sensor.binaryValue[2] && sensor.binaryValue[3]);
    bool middlePresence = (sensor.binaryValue[4] || sensor.binaryValue[5] || sensor.binaryValue[6]);
    bool rightPresence = (sensor.binaryValue[9] && sensor.binaryValue[10]);
    bool leftTSection = (leftPresence && middlePresence && !rightPresence);


    if (intersection) {
        currentState = DETECTING_INTERSECTION;
        stateStartTime = millis();
        sidesCleared = false;
        intersectionConfirmed = false;
        return;
    }
    else if (leftTSection/*&& sensor.sensorSum >= 6*/) {
        Serial.println("A left T section");
        currentState = SEARCHING_LEFT_LINE;
        // stateStartTime = millis();
        // sidesCleared = false;
        // intersectionConfirmed = false;
        return;
    }
    else if (leftTurn) {
        Serial.println("current turn left");
        currentTurn = 'l';
    } 
    else if (rightTurn) {
        Serial.println("current turn right");
        currentTurn = 'r';
    }
    
}

void LHRM::handleTurning() {
    if(millis() - stateStartTime < 15) return; // Initial delay
    
    takeTurn(currentTurn);
    currentState = SEARCHING_LINE;
    stateStartTime = millis();
}

void LHRM::handleSearchingLine() {
    takeTurn(currentTurn);
    sensor.get_position();
    
    if(sensor.avg > 1.5 && sensor.avg < 11) {
        currentState = CENTERING;
        stateStartTime = millis();
        return;
    }
    
    if(millis() - stateStartTime > 2000) {
        currentState = FOLLOWING;
    }
}

void LHRM::handleSearchingLeftLine() {
    sensor.read();

    // Step 1: Drive forward until left sensors are OFF the line
    if (!leftCleared) {
        if (!(sensor.binaryValue[0] || sensor.binaryValue[1])) {
            // Left sensors are now OFF line
            leftCleared = true;
            overshootStartTime = millis();
        } else {
            // Drive forward
            leftMotor.run(config.baseSpeed*slowDownFactor);
            rightMotor.run(config.baseSpeed*slowDownFactor);
            return;
        }
    }

    // Step 2: Overshoot for a bit before turning
    if (leftCleared && !overshootDone) {
        if (millis() - overshootStartTime < config.overshootDelay) { // overshoot duration
            leftMotor.run(config.baseSpeed*slowDownFactor);
            rightMotor.run(config.baseSpeed*slowDownFactor);
            return;
        } else {
            overshootDone = true;
            turnStartTime = millis(); // Track turn start
        }
    }

    // Step 3: Execute the turn
    if (overshootDone) {
        takeTurn('l');

        // Check if line re-acquired
        sensor.read();
        if (sensor.binaryValue[0] || sensor.binaryValue[1]) {
            currentState = CENTERING;
            stateStartTime = millis(); // Important for CENTERING timeout
            leftCleared = false;
            overshootDone = false;
            return;
        }

        // Safety timeout
        if (millis() - stateStartTime > 2000) {
            currentState = FOLLOWING;
            leftCleared = false;
            overshootDone = false;
        }
    }
}

void LHRM::handleCentering() {
    sensor.get_position();
    float error = refPosition - sensor.avg;

    float correction = centeringKP * error + centeringKD * (error - lastError);
    lastError = error;

    int speed = constrain((int)abs(correction), centeringMinSpeed, centeringMaxSpeed);

    if (error > centeringTolerance) {
        leftMotor.run(-speed);
        rightMotor.run(speed);
    } else if (error < -centeringTolerance) {
        leftMotor.run(speed);
        rightMotor.run(-speed);
    } else {
        leftMotor.run(0);
        rightMotor.run(0);

        if (!centeredPauseStarted) {
            centeredPauseStarted = true;
            centeredPauseStartTime = millis();
        } else if (millis() - centeredPauseStartTime >= centeredPauseDuration) {
            currentState = FOLLOWING;
            lastError = 0;
            centeredPauseStarted = false; // reset for future centerings
        }

        return;
    }

    // Optional: timeout to avoid infinite loop
    if (millis() - stateStartTime > 2000) {
        currentState = FOLLOWING;
    }
}

void LHRM::handleDetectingIntersection() {
    sensor.read();

    bool left = sensor.binaryValue[0] || sensor.binaryValue[1];
    bool right = sensor.binaryValue[9] || sensor.binaryValue[10];
    bool middle = sensor.binaryValue[4] || sensor.binaryValue[5] || sensor.binaryValue[6];

    if (!sidesCleared) {
        if (!left && !right) {
            sidesCleared = true;
            overshootStartTime = millis();
        } else {
            // Keep moving forward
            leftMotor.run(config.baseSpeed * slowDownFactor);
            rightMotor.run(config.baseSpeed * slowDownFactor);
            return;
        }
    }

    if (sidesCleared && !overshootDone) {
        if (millis() - overshootStartTime < config.overshootDelay) {
            leftMotor.run(config.baseSpeed * slowDownFactor);
            rightMotor.run(config.baseSpeed * slowDownFactor);
            return;
        } else {
            overshootDone = true;
        }
    }

    if (sidesCleared && overshootDone) {
        // AFTER overshoot, now decide:
        sensor.read();
        bool leftNow = sensor.binaryValue[0] || sensor.binaryValue[1];
        bool rightNow = sensor.binaryValue[9] || sensor.binaryValue[10];
        bool middleNow = sensor.binaryValue[4] || sensor.binaryValue[5] || sensor.binaryValue[6];

        if (middleNow) {
            currentState = FOLLOWING; // proper intersection, go straight
        } else if (leftNow) {
            currentTurn = 'l';
            currentState = SEARCHING_LINE; // left T-section: prepare to turn left
        } else {
            // Default fallback if confused
            currentState = FOLLOWING;
        }

        sidesCleared = false;
        overshootDone = false;
        stateStartTime = millis();
    }

    if (millis() - stateStartTime > 2000) { // safety timeout
        currentState = FOLLOWING;
        sidesCleared = false;
        overshootDone = false;
    }
}


void LHRM::takeTurn(char direction) {
    if(direction == 'r') {
        leftMotor.run(config.turnSpeed);
        rightMotor.run(-config.turnSpeed);
    } else if(direction == 'l') {
        leftMotor.run(-config.turnSpeed);
        rightMotor.run(config.turnSpeed);
    }
}

void LHRM::reset() {
    currentState = CENTERING;
    stateStartTime = millis();
    exitFlag = false;
    allBlackDetected = false;
    leftCleared = false;
    overshootDone = false;
    PID = 0;
    lastError = 0;
}
