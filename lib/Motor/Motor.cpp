#include "Motor.h"

// Constructor definition
Motor::Motor(uint8_t channel, uint8_t resolution, uint16_t frequency, float motorCalibration)
: pwm_channel(channel), pwm_resolution(resolution), pwm_frequency(frequency), motorCalibration(motorCalibration) {
    // Nothing else needed here
}

// Destructor definition
Motor::~Motor() {
    // Nothing to do in the destructor
}

void Motor::run(int speed) {
    if (speed > 0) { // Forward
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
    } else if (speed < 0) { // Backward
        speed = -speed;  // Convert negative to positive for backward
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
    } else { // Stop
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
    }

    if (speed > maxPWM) speed = maxPWM;  // Limit speed to maxPWM
    ledcWrite(pwm_channel, calibratedPWM(speed));
}

int Motor::calibratedPWM(int speed) {
    return motorCalibration * speed;
}

void Motor::begin(byte ena, byte ain1, byte ain2) {
    en1 = ena;     // Only one enable pin (for PWM control)
    in1 = ain1;
    in2 = ain2;

    // Configure PWM for motor
    ledcSetup(pwm_channel, pwm_frequency, pwm_resolution);
    ledcAttachPin(en1, pwm_channel);  // Assign PWM control to ena pin

    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);
}