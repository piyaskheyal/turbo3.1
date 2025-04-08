#include <Arduino.h>
#include <SensorArray.h>
#include <Motor.h>
#include <Button.h>

/*
==============================================================================================
||                                     Button Config                                        ||
==============================================================================================
*/

#define btnUP 36
#define btnDOWN 35
#define btnOK 39
#define btnCANCEL 34

/*
==============================================================================================
||                                    Sensor Config                                         ||
==============================================================================================
*/

// Number of channels in the mux (matches your mux_table)
#define NUM_SENSORS 11

// MUX control pins
#define MUX_PIN_A 32
#define MUX_PIN_B 33
#define MUX_PIN_C 17
#define MUX_PIN_D 23

// Analog pin connected to the mux output
#define SENSOR_ANALOG_PIN 4

#define SENSOR_CALIBRATION_TIME 2000 // sensor calibration time in ms

SensorArray lineSensor(NUM_SENSORS);  // Create an object of SensorArray

/*
==============================================================================================
||                                   Motor Config                                           ||
==============================================================================================
*/

#define stdby 27
#define RESOLUSION 8
#define FREQUENCY 5000

Motor motorL(0, RESOLUSION, FREQUENCY);  // Motor A
Motor motorR(1, RESOLUSION, FREQUENCY);  // Motor B

/*
==============================================================================================
||                                  PID and Turn Setup                                      ||
==============================================================================================
*/

int maxSpeed = 150;
float kp = 45, kd = 500, ki = 0;
int base_speed = 150;

float refPosition = 6, error, lastError, PID;
char turn = 's';
uint8_t turnSpeed = 125;
int16_t rm_speed, lm_speed;

int turnAttempts = 0;
const int maxTurnAttempts = 3;
const uint8_t initialTsp = 125;
const uint8_t minTsp = 75;
const uint8_t searchStep = 15;

/*
==============================================================================================
||                                Function Declaration                                      ||
==============================================================================================
*/

void setup();
void loop();
void followLinePID();
void handleLineSearch(char currentTurn);

/*
==============================================================================================
||                                   Setup Function                                         ||
==============================================================================================
*/

void setup() {
    Serial.begin(115200);
    delay(1000);

    lineSensor.begin(MUX_PIN_A, MUX_PIN_B, MUX_PIN_C, MUX_PIN_D, SENSOR_ANALOG_PIN);

    Serial.println("Calibrating sensors...");
    lineSensor.calibrate(SENSOR_CALIBRATION_TIME);
    Serial.println("Calibration complete.\n");

    // Initialize motors
    pinMode(stdby, OUTPUT);
    digitalWrite(stdby, HIGH);
    motorL.begin(13, 14, 25);  // Motor A pins
    motorR.begin(19, 16, 18);  // Motor B pins
}

void loop() {
    followLinePID();
}

void followLinePID() {
    while (true) {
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
}

/*
==============================================================================================
||                                     Handle Line Search                                   ||
==============================================================================================
*/

void handleLineSearch(char currentTurn) {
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