#include "FollowLineFast.h"

FollowLineFast::FollowLineFast()
: lineSensor(NUM_SENSORS), motorL(0, 8, 5000), motorR(1, 8, 5000) {}

void FollowLineFast::begin() {
    Serial.begin(115200);
    delay(1000);

    lineSensor.begin(MUX_PIN_A, MUX_PIN_B, MUX_PIN_C, MUX_PIN_D, SENSOR_ANALOG_PIN);

    Serial.println("Calibrating sensors...");
    lineSensor.calibrate(SENSOR_CALIBRATION_TIME);
    Serial.println("Calibration complete.\n");

    pinMode(stdby, OUTPUT);
    digitalWrite(stdby, HIGH);

    motorL.begin(13, 14, 25);
    motorR.begin(19, 16, 18);
}

void FollowLineFast::run() {
    lineSensor.read();

    if (lineSensor.sensorSum == 0 && turn != 's') {
        motorL.run(0);
        motorR.run(0);
        delay(15);
        handleLineSearch(turn);

        uint32_t startTime = millis();
        const uint32_t maxSearchTime = 2000;
        int stableReadCount = 0;

        while (stableReadCount < 3) {
            lineSensor.read();
            if (lineSensor.sensorSum > 0) {
                stableReadCount++;
                turnAttempts = 0;
                turn = 's';
                break;
            } else {
                stableReadCount = 0;
            }
            if (millis() - startTime > maxSearchTime) break;
        }
    }

    lineSensor.get_position();
    error = refPosition - lineSensor.avg;
    PID = (0.2 * PID) + (0.8 * (error * kp + kd * (error - lastError)));
    lastError = error;

    lm_speed = base_speed - PID;
    rm_speed = base_speed + PID;

    lm_speed = constrain(lm_speed, -maxSpeed, maxSpeed);
    rm_speed = constrain(rm_speed, -maxSpeed, maxSpeed);

    motorL.run(lm_speed);
    motorR.run(rm_speed);

    if (error < -2) turn = 'r';
    if (error > 2)  turn = 'l';

    if (lineSensor.sensorSum == NUM_SENSORS) {
        delay(20);
        if (lineSensor.sensorSum == NUM_SENSORS) {
            motorL.run(0);
            motorR.run(0);
        }
    } else if (lineSensor.sensorSum == 0) {
        delay(20);
        if (lineSensor.sensorSum == 0) {
            turn = 'r';
        } else if (lineSensor.avg == refPosition + .5 || lineSensor.avg == refPosition - .5) {
            turn = 's';
        }
    }
}

void FollowLineFast::handleLineSearch(char currentTurn) {
    turnAttempts++;

    turnSpeed = initialTsp - (turnAttempts * searchStep);
    if (turnSpeed < minTsp) turnSpeed = minTsp;

    if (turnAttempts >= maxTurnAttempts) {
        motorL.run(150);
        motorR.run(150);
        delay(300);
        turnAttempts = 0;
        return;
    }

    if (currentTurn == 'r') {
        motorL.run(turnSpeed);
        motorR.run(-turnSpeed * 0.7);
    } else if (currentTurn == 'l') {
        motorL.run(-turnSpeed * 0.7);
        motorR.run(turnSpeed);
    }
}
