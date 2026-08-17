#include <Arduino.h>

void setup() {
    Serial.begin(115200);
}

void loop() {
    Serial.println("ONLY THIS CODE IS RUNNING");
    delay(1000);
}