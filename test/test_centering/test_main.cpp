#include <Arduino.h>
#include <SensorArray.h>
#include <Motor.h>
#include <FollowLineFast.h>

// Hardware definitions
const uint8_t MUX_PINS[] = {32, 33, 17, 23};
const uint8_t SENSOR_ANALOG_PIN = 4;
const uint8_t STDBY_PIN = 27;

SensorArray lineSensor(11);
Motor motorL(0, 8, 5000);
Motor motorR(1, 8, 5000);

// PID constants
float kp = 65;
float ki = 0.0;
float kd = 200;

float previousError = 0;
float integral = 0;
float refPosition = 6.0;

void centerBot();

void setup() {
    Serial.begin(115200);
    delay(1000);  // Wait for serial monitor

    // Initialize sensor array
    lineSensor.begin(MUX_PINS[0], MUX_PINS[1], MUX_PINS[2], MUX_PINS[3], SENSOR_ANALOG_PIN);

    Serial.println("Calibrating ...");
    lineSensor.calibrate(2000);
    Serial.println("Calibration Finished");

    // Initialize motor driver
    pinMode(STDBY_PIN, OUTPUT);
    digitalWrite(STDBY_PIN, HIGH);
    motorL.begin(13, 14, 25);  // AIN1, AIN2, PWM pin
    motorR.begin(19, 16, 18);  // BIN1, BIN2, PWM pin

    Serial.println("System Ready!");
}

void loop(){
    centerBot();
}

void centerBot() {
    // Get line position
    lineSensor.get_position();
    float error = refPosition - lineSensor.avg;
    integral += error;
    float derivative = error - previousError;

    float correction = kp * error + ki * integral + kd * derivative;
    previousError = error;

    // Rotate bot in place: L and R motors in opposite directions
    int speed = constrain((int)abs(correction), 20, 150);  // Prevent too slow or too fast
    if (correction > 0) {
        motorL.run(-speed);
        motorR.run(speed);
    } else {
        motorL.run(speed);
        motorR.run(-speed);
    }

    // Optional: if error is small, stop motors
    if (abs(error) < 0.6) {
        motorL.run(0);
        motorR.run(0);
    }

    Serial.print("Pos: ");
    Serial.print(lineSensor.avg);
    Serial.print(" | Error: ");
    Serial.print(error);
    Serial.print(" | Correction: ");
    Serial.println(correction);

    delay(10);  // Small delay for loop timing
}