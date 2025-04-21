#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

class Motor {
    public:
        Motor(uint8_t channel, uint8_t resolution, uint16_t frequency, float motorCalibration); // Add channel param
        ~Motor();
        void run(int speed);
        void begin(byte ena, byte in1, byte in2);

    private:
        byte en1, en2, in1, in2;
        float motorCalibration;
        int calibratedPWM(int speed);
        int maxPWM = 255;
        uint8_t pwm_resolution;
        uint16_t pwm_frequency;
        uint8_t pwm_channel; // Not const anymore!
};

#endif
