#pragma once

#include <Arduino.h>

struct Config {
    int kp;
    int kd;
    int ki;
    int baseSpeed;
    int maxSpeed;
    uint8_t turnSpeed;
    int overshootDelay;
    // Constructor
Config(int kp, int kd, int ki, int baseSpeed, int maxSpeed, uint8_t turnSpeed, int overshootDelay)
: kp(kp), kd(kd), ki(ki), baseSpeed(baseSpeed), maxSpeed(maxSpeed), turnSpeed(turnSpeed), overshootDelay(overshootDelay) {}
};