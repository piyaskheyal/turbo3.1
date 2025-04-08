#include "Button.h"

bool Button::isrServiceInstalled = false;

Button::Button(gpio_num_t pin, std::function<void()> callback, unsigned long debounceDelay)
    : _pin(pin), _callback(callback), _debounceDelay(debounceDelay),
      _eventFlag(false), _lastProcessedTime(0) {}

void Button::begin() {
    pinMode(_pin, INPUT); // Use internal pull-up

    if (!isrServiceInstalled) {
        gpio_install_isr_service(0);
        isrServiceInstalled = true;
    }

    gpio_set_intr_type(_pin, GPIO_INTR_POSEDGE); // Trigger on release
    gpio_isr_handler_add(_pin, isrHandler, this);
}

void IRAM_ATTR Button::isrHandler(void* arg) {
    Button* btn = static_cast<Button*>(arg);
    if (!btn->_eventFlag) { // Set flag ONLY if not already set
        btn->_eventFlag = true;
    }
}

void Button::check() {
    if (_eventFlag) {
        unsigned long currentTime = millis();

        // Ensure debounce time has passed since last processed event
        if (currentTime - _lastProcessedTime >= _debounceDelay) {
            _eventFlag = false; // Clear flag
            _lastProcessedTime = currentTime;

            // Verify button state to avoid false triggers
            if (digitalRead(_pin) == HIGH) {
                _callback();
            }
        }
    }
}