#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("MINIMAL TEST: setup() reached!");
}

void loop() {
  Serial.println("alive...");
  delay(1000);
}