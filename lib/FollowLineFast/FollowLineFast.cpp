#include "FollowLineFast.h"

// Define motor pins (fixed for your setup)
#define MOTOR_L_PIN1 13
#define MOTOR_L_PIN2 14
#define MOTOR_L_PWM  25
#define MOTOR_R_PIN1 19
#define MOTOR_R_PIN2 16
#define MOTOR_R_PWM  18

// Constructor to initialize sensor and motors
FollowLineFast::FollowLineFast(int numSensors, int sensorPin, int stdbyPin, int baseSpeed, int maxSpeed)
    : lineSensor(numSensors), base_speed(baseSpeed), maxSpeed(maxSpeed), turn('s'), turnAttempts(0),
      motorL(MOTOR_L_PIN1, MOTOR_L_PIN2, MOTOR_L_PWM), motorR(MOTOR_R_PIN1, MOTOR_R_PIN2, MOTOR_R_PWM) {

    // Initialize sensor and motor configurations
    lineSensor.begin(MUX_PIN_A, MUX_PIN_B, MUX_PIN_C, MUX_PIN_D, sensorPin);

    pinMode(stdbyPin, OUTPUT);
    digitalWrite(stdbyPin, HIGH);

    motorL.begin();
    motorR.begin();
}

// Method to execute the line-following logic
void FollowLineFast::execute() {
    followLinePID();
}

// Method to follow the line using PID control
void FollowLineFast::followLinePID() {
    lineSensor.read();

    if (lineSensor.sensorSum == 0) {
        if (turn != 's') {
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
    }

    lineSensor.get_position();
    error = refPosition - lineSensor.avg;
    PID = (0.2 * PID) + (0.8 * (error * kp + kd * (error - lastError)));
    lastError = error;

    Serial.println(error);

    lm_speed = base_speed - PID;
    rm_speed = base_speed + PID;

    lm_speed = constrain(lm_speed, -maxSpeed, maxSpeed);
    rm_speed = constrain(rm_speed, -maxSpeed, maxSpeed);

    Serial.print("L: ");
    Serial.println(lm_speed);
    Serial.print("R: ");
    Serial.println(rm_speed);

    motorL.run(lm_speed);
    motorR.run(rm_speed);

    if (error < -2) turn = 'r';
    if (error > 2) turn = 'l';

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

// Method to handle line searching when the sensor loses track
void FollowLineFast::handleLineSearch(char currentTurn) {
    turnAttempts++;

    uint8_t turnSpeed = 125 - (turnAttempts * 15);
    if (turnSpeed < 75) turnSpeed = 75;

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
