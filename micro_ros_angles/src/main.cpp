#include <Arduino.h>

void setup() {
    Serial.begin(115200);
    Serial.println("HELLO NEW FIRMWARE");
}

void loop() {
    Serial.println("RUNNING");
    delay(1000);
}