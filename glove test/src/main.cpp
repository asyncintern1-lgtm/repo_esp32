
// Define the ADC pins connected to the middle legs of your potentiometers
#include <Arduino.h>
#define POT1_PIN 1
#define POT2_PIN 2
#define POT3_PIN 3

void setup() {
  Serial.begin(115200);
  // Configure the pins as inputs
  pinMode(POT1_PIN, INPUT);
  pinMode(POT2_PIN, INPUT);
  pinMode(POT3_PIN, INPUT);

  // Wait for the native USB serial connection to open
  while (!Serial) {
    delay(10);
  }
  delay(1000);
  Serial.println("--- Potentiometer Monitoring Started ---");
}

void loop() {
  // Read the raw 12-bit analog values (0 to 4095)
  int pot1Raw = analogRead(POT1_PIN);
  int pot2Raw = analogRead(POT2_PIN);
  int pot3Raw = analogRead(POT3_PIN);

  // OPTIONAL: Convert the raw value into voltage (0.0V to 3.3V)
  float pot1Volt = (pot1Raw * 3.3) / 4095.0;
  float pot2Volt = (pot2Raw * 3.3) / 4095.0;
  float pot3Volt = (pot3Raw * 3.3) / 4095.0;

  // Print raw values in a format readable by Serial Plotters
  Serial.print("Pot1_Raw:"); Serial.print(pot1Raw);   Serial.print(" ");
  Serial.print("Pot2_Raw:"); Serial.print(pot2Raw);   Serial.print(" ");
  Serial.print("Pot3_Raw:"); Serial.print(pot3Raw);   Serial.print(" | ");

  // Print corresponding voltage values
  Serial.print("Pot1_Volt:"); Serial.print(pot1Volt, 2); Serial.print("V ");
  Serial.print("Pot2_Volt:"); Serial.print(pot2Volt, 2); Serial.print("V ");
  Serial.print("Pot3_Volt:"); Serial.print(pot3Volt, 2); Serial.println("V");

  delay(200); // Read 5 times per second
}