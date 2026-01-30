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

    // ──────────────── Line loss handling ─────────────────────────────────────
    if (sensor.sensorSum == 0 && currentState == FOLLOWING) {

        if (!lineLossDetected) {
            lineLossDetected = true;
            lineLossTime = millis();

            // Decide based on how centered we were (not on currentTurn)
            wasCenteredBeforeLoss = (sensor.binaryValue[4] || sensor.binaryValue[5] || sensor.binaryValue[6]);
        }

        // Only probe if we were clearly centered (straight path, dotted or dead end)
        if (wasCenteredBeforeLoss) {

            if (millis() - lineLossTime < config.probeDuration) {
                // Probe forward slowly
                int probeSpeed = (int)(config.baseSpeed * probeSpeedFactor + 0.5f);
                leftMotor.run(probeSpeed);
                rightMotor.run(probeSpeed);
                return;
            }
            else {
                // Probe timeout → dead end
                leftMotor.run(0);
                rightMotor.run(0);
                delay(40);

                // For pure straight dead ends, default turn direction to left (LHR)
                // But ONLY if no branch was ever seen (currentTurn still 's')
                if (currentTurn == 's') {
                    currentTurn = 'l';
                }

                currentState = TURNING;
                stateStartTime = millis();

                lineLossDetected = false;
                wasCenteredBeforeLoss = false;
                return;
            }
        }
        // Not centered → probably during a turn → short overshoot + turn in detected direction
        else {
            if (!overshootAfterLossDone) {
                if (millis() - lineLossTime < config.overshootDelay) {
                    leftMotor.run(config.baseSpeed);
                    rightMotor.run(config.baseSpeed);
                    return;
                } else {
                    overshootAfterLossDone = true;
                }
            }

            leftMotor.run(0);
            rightMotor.run(0);
            currentState = TURNING;
            stateStartTime = millis();

            lineLossDetected = false;
            wasCenteredBeforeLoss = false;
            return;
        }
    }

    // Line re-appeared → success (dotted line bridged or false alarm)
    if (lineLossDetected && sensor.sensorSum > 0) {
        lineLossDetected = false;
        overshootAfterLossDone = false;
        wasCenteredBeforeLoss = false;
    }

    // ──────────────── Normal state machine ───────────────────────────────────
    switch (currentState) {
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

    // ──────────────── Branch / intersection detection ────────────────────────
    bool rightBranch  = (sensor.binaryValue[9]  || sensor.binaryValue[10]) &&
                       !(sensor.binaryValue[0]  || sensor.binaryValue[1]);

    bool leftBranch   = (sensor.binaryValue[0]  || sensor.binaryValue[1]) &&
                       !(sensor.binaryValue[9]  || sensor.binaryValue[10]);

    bool intersection = (sensor.binaryValue[0]  || sensor.binaryValue[1]) &&
                        (sensor.binaryValue[9]  || sensor.binaryValue[10]) &&
                        (sensor.binaryValue[4]  || sensor.binaryValue[5] || sensor.binaryValue[6]);

    bool leftT        = leftBranch && (sensor.binaryValue[4] || sensor.binaryValue[5]);

    if (intersection || leftT) {
        currentState = SEARCHING_LEFT_LINE;
        stateStartTime = millis();
    }
    else if (rightBranch) {
        currentTurn = 'r';
    }
    else if (leftBranch) {
        currentTurn = 'l';
    }
    // Note: if no side seen, currentTurn remains previous value (important for dead-end turnaround)
}

void LHR::handleTurning() {
    if (millis() - stateStartTime < 15) return;

    takeTurn(currentTurn);
    currentState = SEARCHING_LINE;
    stateStartTime = millis();
}

void LHR::handleSearchingLine() {
    takeTurn(currentTurn);
    sensor.get_position();

    if (sensor.avg > 1.5 && sensor.avg < 11) {
        currentState = CENTERING;
        stateStartTime = millis();
        return;
    }

    if (millis() - stateStartTime > 2000) {
        currentState = FOLLOWING;
    }
}

// The rest remains unchanged (handleSearchingLeftLine, handleCentering, takeTurn)

void LHR::handleSearchingLeftLine() {
    sensor.read();

    if (!leftCleared) {
        if (!(sensor.binaryValue[0] || sensor.binaryValue[1])) {
            leftCleared = true;
            overshootStartTime = millis();
        } else {
            leftMotor.run(config.baseSpeed * slowDownFactor);
            rightMotor.run(config.baseSpeed * slowDownFactor);
            return;
        }
    }

    if (leftCleared && !overshootDone) {
        if (millis() - overshootStartTime < config.overshootDelay) {
            leftMotor.run(config.baseSpeed * slowDownFactor);
            rightMotor.run(config.baseSpeed * slowDownFactor);
            return;
        } else {
            overshootDone = true;
            turnStartTime = millis();
        }
    }

    if (overshootDone) {
        takeTurn('l');

        sensor.read();
        if (sensor.binaryValue[0] || sensor.binaryValue[1]) {
            currentState = CENTERING;
            stateStartTime = millis();
            leftCleared = false;
            overshootDone = false;
            return;
        }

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
            centeredPauseStarted = false;
        }
        return;
    }

    if (millis() - stateStartTime > 2000) {
        currentState = FOLLOWING;
    }
}

void LHR::takeTurn(char direction) {
    if (direction == 'r') {
        leftMotor.run(config.turnSpeed);
        rightMotor.run(-config.turnSpeed);
    } else if (direction == 'l') {
        leftMotor.run(-config.turnSpeed);
        rightMotor.run(config.turnSpeed);
    }
    // If direction == 's' → motors already stopped or will be handled elsewhere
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
    lineLossDetected = false;
    wasGoingStraight = false;
}