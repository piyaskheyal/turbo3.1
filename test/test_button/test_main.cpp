#include <Arduino.h>

const int buttonPin = 36;           
volatile bool buttonInterruptFlag = false; 
unsigned long lastDebounceTime = 0;        
const unsigned long debounceDelay = 50;    

void IRAM_ATTR handleButtonRelease() {
    buttonInterruptFlag = true;  // Just set the flag, don’t call millis()
}

void setup() {
    Serial.begin(115200);
    pinMode(buttonPin, INPUT);  // Use INPUT_PULLUP if needed
    attachInterrupt(digitalPinToInterrupt(buttonPin), handleButtonRelease, RISING);
}

bool getEvent() {
    if (buttonInterruptFlag) {
        unsigned long currentTime = millis();

        // Check debounce window
        if (currentTime - lastDebounceTime >= debounceDelay) {
            buttonInterruptFlag = false; // Clear flag early to avoid re-entry
            lastDebounceTime = currentTime;

            // Check actual button state (should be HIGH for release)
            return digitalRead(buttonPin) == HIGH;
        }
    }
    return false;
}

void loop() {
    if (getEvent()) {
        Serial.println("Button released!");
    }
}
