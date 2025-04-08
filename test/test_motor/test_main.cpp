#include <Arduino.h>
#include <Motor.h>

#define stdby 27

Motor motorL(0, 8, 1000);  // Use PWM channel 0
Motor motorR(1, 8, 1000);  // Use PWM channel 1

void setup() {
    Serial.begin(115200);
    pinMode(stdby, OUTPUT);
    digitalWrite(stdby, HIGH);
    motorL.begin(13, 14, 25);  // Motor A pins
    motorR.begin(19, 16, 18);  // Motor B pins
}

void loop() {
    Serial.println("Test 1: Left = -150, Right = 0");
    motorL.run(-150);
    motorR.run(0);
    delay(2000);

    Serial.println("Test 2: Left = 0, Right = 0");
    motorL.run(0);
    motorR.run(0);
    delay(2000);

    Serial.println("Test 3: Left = 150, Right = 0");
    motorL.run(150);
    motorR.run(0);
    delay(2000);
}

