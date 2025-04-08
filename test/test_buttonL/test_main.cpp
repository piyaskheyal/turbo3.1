#include <Arduino.h>
#include "Button.h"

Button btn(GPIO_NUM_36, []() {
    Serial.println("Button pressed!");
}, 150); // 50ms debounce

Button btn2(GPIO_NUM_39, []() {
    Serial.println("Button2 pressed!");
}, 150); // 50ms debounce

void setup() {
    Serial.begin(115200);
    btn.begin();
    btn2.begin();
}

void loop() {
    btn.check();
    btn2.check();
}