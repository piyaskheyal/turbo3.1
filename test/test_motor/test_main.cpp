#include <Arduino.h>
#include <Motor.h>

#define stdby 27

Motor motorL(0, 8, 1000, 0.98);  // Use PWM channel 0
Motor motorR(1, 8, 1000, 1);  // Use PWM channel 1

void setup() {
    Serial.begin(115200);
    pinMode(stdby, OUTPUT);
    digitalWrite(stdby, HIGH);
    motorL.begin(13, 14, 25);  // Motor A pins
    motorR.begin(19, 16, 18);  // Motor B pins
}

void loop() {
    motorL.run(50);
    motorR.run(50);
}

