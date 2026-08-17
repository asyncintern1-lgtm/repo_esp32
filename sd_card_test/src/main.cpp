/*
  SD Card Test - SmartElex ESP32-WROOM32D-N8
  ---------------------------------------------
  Uses the default VSPI bus (shared with your existing SPI pins):
    MOSI = GPIO23
    MISO = GPIO19
    SCK  = GPIO18
    CS   = GPIO5   <-- CHANGE THIS if your board's SD slot uses a different CS pin
                       (check silkscreen near the SD slot: "CS" or "SS")

  What this does:
    1. Initializes SD card over SPI
    2. Prints card type + size (confirms wiring/CS pin is correct)
    3. Writes a test file
    4. Appends a line to it
    5. Reads it back and prints to Serial

  If SD.begin(CS_PIN) fails, try these CS candidates one at a time:
    5, 4, 13, 15
*/

#include <SPI.h>
#include <SD.h>
#include <FS.h>

#define SD_CS_PIN   5     // <-- adjust if needed
#define SD_MOSI     23
#define SD_MISO     19
#define SD_SCK      18

void listDir(fs::FS &fs, const char *dirname) {
  Serial.printf("Listing directory: %s\n", dirname);
  File root = fs.open(dirname);
  if (!root) {
    Serial.println("  Failed to open directory");
    return;
  }
  File file = root.openNextFile();
  while (file) {
    if (file.isDirectory()) {
      Serial.print("  DIR : ");
      Serial.println(file.name());
    } else {
      Serial.print("  FILE: ");
      Serial.print(file.name());
      Serial.print("  SIZE: ");
      Serial.println(file.size());
    }
    file = root.openNextFile();
  }
}

void writeFile(fs::FS &fs, const char *path, const char *message) {
  Serial.printf("Writing file: %s\n", path);
  File file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("  Failed to open file for writing");
    return;
  }
  if (file.print(message)) {
    Serial.println("  Write OK");
  } else {
    Serial.println("  Write FAILED");
  }
  file.close();
}

void appendFile(fs::FS &fs, const char *path, const char *message) {
  Serial.printf("Appending to file: %s\n", path);
  File file = fs.open(path, FILE_APPEND);
  if (!file) {
    Serial.println("  Failed to open file for appending");
    return;
  }
  if (file.print(message)) {
    Serial.println("  Append OK");
  } else {
    Serial.println("  Append FAILED");
  }
  file.close();
}

void readFile(fs::FS &fs, const char *path) {
  Serial.printf("Reading file: %s\n", path);
  File file = fs.open(path);
  if (!file) {
    Serial.println("  Failed to open file for reading");
    return;
  }
  Serial.println("  --- File contents ---");
  while (file.available()) {
    Serial.write(file.read());
  }
  Serial.println("\n  --- End of file ---");
  file.close();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== SmartElex ESP32 SD Card Test ===");

  // Explicitly set VSPI pins (MOSI, MISO, SCK, CS)
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS_PIN);

  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("SD Mount FAILED. Check:");
    Serial.println("  1. CS pin - try 5, 4, 13, or 15");
    Serial.println("  2. Card inserted properly");
    Serial.println("  3. Card formatted as FAT32");
    Serial.println("  4. Common GND between SD slot and ESP32 (should be onboard)");
    return;
  }

  uint8_t cardType = SD.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("No SD card attached");
    return;
  }

  Serial.print("SD Card Type: ");
  if (cardType == CARD_MMC) Serial.println("MMC");
  else if (cardType == CARD_SD) Serial.println("SDSC");
  else if (cardType == CARD_SDHC) Serial.println("SDHC");
  else Serial.println("UNKNOWN");

  uint64_t cardSize = SD.cardSize() / (1024 * 1024);
  Serial.printf("SD Card Size: %lluMB\n", cardSize);

  // --- Test write/append/read ---
  writeFile(SD, "/test.txt", "SmartElex ESP32 SD test file\n");
  appendFile(SD, "/test.txt", "Appended line - it works!\n");
  readFile(SD, "/test.txt");

  listDir(SD, "/");

  Serial.println("=== Test complete ===");
}

void loop() {
  // nothing here - one-shot test
}