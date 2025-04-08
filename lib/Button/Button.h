#ifndef BUTTON_H
#define BUTTON_H

#include <Arduino.h>
#include <functional>

class Button {
public:
    Button(gpio_num_t pin, std::function<void()> callback, unsigned long debounceDelay = 50);
    void begin();
    void check();

private:
    gpio_num_t _pin;
    std::function<void()> _callback;
    unsigned long _debounceDelay;
    volatile bool _eventFlag;
    unsigned long _lastProcessedTime;

    static void IRAM_ATTR isrHandler(void* arg);
    static bool isrServiceInstalled;
};

#endif