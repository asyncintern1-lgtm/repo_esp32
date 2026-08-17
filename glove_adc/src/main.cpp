#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 adcBoards[4];
uint8_t boardAddresses[4] = {0x48, 0x49, 0x4A, 0x4B};
bool boardOK[4] = {false, false, false, false};

// ── Channel map ──
// EDIT these board/channel pairs to match YOUR actual wiring
struct SensorChannel {
  uint8_t boardIndex;
  uint8_t channel;
};

// Thumb: 2 sensors
SensorChannel thumbCh[2] = {
  {0, 0}, {0, 1}
};
// Index: 3 sensors (2 linear + 1 SMD)
SensorChannel indexCh[3] = {
  {0, 2}, {0, 3}, {1, 0}
};
// Middle: 3 sensors
SensorChannel middleCh[3] = {
  {1, 1}, {1, 2}, {1, 3}
};
// Ring: 3 sensors
SensorChannel ringCh[3] = {
  {2, 0}, {2, 1}, {2, 2}
};
// Pinky: 3 sensors
SensorChannel pinkyCh[3] = {
  {2, 3}, {3, 0}, {3, 1}
};

#define SAMPLE_INTERVAL_MS 200
uint32_t lastTick = 0;

int16_t readVal(SensorChannel s) {
  if (!boardOK[s.boardIndex]) return 0;
  return adcBoards[s.boardIndex].readADC_SingleEnded(s.channel);
}

void printFinger(const char* name, SensorChannel* channels, int count) {
  Serial.printf("%-8s", name);
  for (int i = 0; i < count; i++) {
    Serial.printf("%-8d", readVal(channels[i]));
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(8, 9);
  Wire.setClock(100000);

  for (int i = 0; i < 4; i++) {
    boardOK[i] = adcBoards[i].begin(boardAddresses[i]);
  }
}

void loop() {
  uint32_t elapsed = millis();
  if (elapsed - lastTick < SAMPLE_INTERVAL_MS) return;
  lastTick = elapsed;

  Serial.println();
  printFinger("Thumb -",  thumbCh,  2);
  printFinger("Index -",  indexCh,  3);
  printFinger("Middle -", middleCh, 3);
  printFinger("Ring -",   ringCh,   3);
  printFinger("Pinky -",  pinkyCh,  3);
}