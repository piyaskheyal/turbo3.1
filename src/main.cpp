#include <Arduino.h>
#include "FollowLineFast.h"

FollowLineFast fastMode;

void setup() {
    fastMode.begin();
}

void loop() {
    fastMode.run();
}
