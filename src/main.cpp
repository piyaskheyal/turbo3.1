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

// Initialization without designated initializers
FollowLineFast::Config config = {
    45,   // kp
    500,  // kd
    0,    // ki
    150,    // baseSpeed
    150,    // maxSpeed
    6.0,    // refPosition
    0.6,    // positionTolerance
    150     // recoverySpeed
};

FollowLineFast lineFollower(lineSensor, motorL, motorR, config);

void setup() {
    Serial.begin(115200);
    delay(1000);  // Wait for serial monitor

    // Initialize sensor array
    lineSensor.begin(MUX_PINS[0], MUX_PINS[1], MUX_PINS[2], MUX_PINS[3], SENSOR_ANALOG_PIN);
    
    Serial.println("Calibrating sensors...");
    lineSensor.calibrate(2000);  // 2-second calibration
    Serial.println("Calibration complete!\n");

    // Initialize motor driver
    pinMode(STDBY_PIN, OUTPUT);
    digitalWrite(STDBY_PIN, HIGH);
    motorL.begin(13, 14, 25);  // AIN1, AIN2, PWM pin
    motorR.begin(19, 16, 18);  // BIN1, BIN2, PWM pin

    Serial.println("System Ready!");
}

void loop() {
    lineFollower.execute();
    Serial.print("Turn: ");
    Serial.println(lineFollower.getLastTurn());
}