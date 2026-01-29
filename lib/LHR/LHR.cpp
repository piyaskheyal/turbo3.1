#include "LHR.h"
#include <Arduino.h>

LHR::LHR(SensorArray& sensor, Motor& leftMotor, Motor& rightMotor, const Config& config)
    : sensor(sensor),
      leftMotor(leftMotor),
      rightMotor(rightMotor),
      config(config)
{}


void LHR::execute() {
    if (currentState == STOPPED) return;

    if (currentState == CENTERING) {
        handleCentering();
        return;
    }

    followLinePID();
}

bool LHR::isApproximatelyEqual(float a, float b) const {
    return fabs(a - b) <= positionTolerance;
}

char LHR::getLastTurn() const {
    return currentTurn;
}

void LHR::followLinePID() {
    sensor.read();

    // Update History if line is visible
    if (sensor.sum > 0) {
        float currentPos = (float)sensor.sensorSum / sensor.sum;
        updateHistory(currentPos);
    }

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

        // Handle Dead End (All White): Reverse/U-Turn (Prioritize Left Turn if undefined)
        if (isHistoryCentered() || currentTurn == 's') {
            currentTurn = 'l';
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

void LHR::handleFollowing() {
    // PID calculations
    sensor.get_position();
    error = refPosition - sensor.avg;
    PID = (pidSmoothingFactor * PID) + 
         ((1 - pidSmoothingFactor) * (error * config.kp + config.kd * (error - lastError)));
    lastError = error;

    // Motor control
    int16_t lm_speed = config.baseSpeed - PID;
    int16_t rm_speed = config.baseSpeed + PID;
    lm_speed = constrain(lm_speed, -config.maxSpeed, config.maxSpeed);
    rm_speed = constrain(rm_speed, -config.maxSpeed, config.maxSpeed);
    leftMotor.run(lm_speed);
    rightMotor.run(rm_speed);

    // Turn detection
    bool rightTurn = (sensor.binaryValue[9] || sensor.binaryValue[10]) && 
                    !(sensor.binaryValue[0] || sensor.binaryValue[1]);
    bool leftTurn = (sensor.binaryValue[0] || sensor.binaryValue[1]) && 
                   !(sensor.binaryValue[9] || sensor.binaryValue[10]);
    bool intersection = (sensor.binaryValue[9] || sensor.binaryValue[10]) && 
                       (sensor.binaryValue[0] || sensor.binaryValue[1]) && 
                       (sensor.binaryValue[4] || sensor.binaryValue[5] || sensor.binaryValue[6]);
    // T-section is treated as an intersection and handled similarly
    bool leftTSection = ((sensor.binaryValue[0] || sensor.binaryValue[1]) && 
                    !(sensor.binaryValue[9] || sensor.binaryValue[10])) &&  
                    (sensor.binaryValue[4] || sensor.binaryValue[5]);
    
    // Y-Split: Far Left AND Far Right are black. Prioritize Left (LHR).
    bool ySplit = (sensor.binaryValue[0] || sensor.binaryValue[1]) && 
                  (sensor.binaryValue[9] || sensor.binaryValue[10]);

    if(intersection || leftTSection || ySplit) {
        currentState = SEARCHING_LEFT_LINE;
        stateStartTime = millis();
    } else if(rightTurn) {
        currentTurn = 'r';
    } else if(leftTurn) {
        currentTurn = 'l';
    }
}

void LHR::handleTurning() {
    if(millis() - stateStartTime < 15) return; // Initial delay
    
    takeTurn(currentTurn);
    currentState = SEARCHING_LINE;
    stateStartTime = millis();
}

void LHR::handleSearchingLine() {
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

void LHR::handleSearchingLeftLine() {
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

void LHR::handleCentering() {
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


void LHR::takeTurn(char direction) {
    if(direction == 'r') {
        leftMotor.run(config.turnSpeed);
        rightMotor.run(-config.turnSpeed);
    } else if(direction == 'l') {
        leftMotor.run(-config.turnSpeed);
        rightMotor.run(config.turnSpeed);
    }
}

void LHR::reset() {
    currentState = CENTERING;
    stateStartTime = millis();
    exitFlag = false;
    allBlackDetected = false;
    leftCleared = false;
    overshootDone = false;
    PID = 0;
    lastError = 0;
    
    // Reset History
    historyIndex = 0;
    historyCount = 0;
    for(int i=0; i<HISTORY_SIZE; i++) positionHistory[i] = refPosition;
}

void LHR::updateHistory(float pos) {
    positionHistory[historyIndex] = pos;
    historyIndex = (historyIndex + 1) % HISTORY_SIZE;
    if (historyCount < HISTORY_SIZE) historyCount++;
}

float LHR::getHistoryAverage() {
    if (historyCount == 0) return refPosition;
    float sum = 0;
    for (int i = 0; i < historyCount; i++) {
        sum += positionHistory[i];
    }
    return sum / historyCount;
}

bool LHR::isHistoryCentered() {
    float avg = getHistoryAverage();
    return fabs(avg - refPosition) < 1.5; // Within 1.5 units of center
}

