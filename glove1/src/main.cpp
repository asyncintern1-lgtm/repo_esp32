#include <Arduino.h>
#include <SPIFFS.h>

// ── Pot pins ──
#define POT1_PIN 1
#define POT2_PIN 2
#define POT3_PIN 3

// ── Recording duration ──
#define RECORD_DURATION_MS (3 * 60 * 1000)   // 3 minutes

bool recording = true;
File dataFile;

void setup()
{
    Serial.begin(115200);
    delay(1000);

    // Mount SPIFFS
    if (!SPIFFS.begin(true))
    {
        Serial.println("SPIFFS mount failed!");
        return;
    }

    // Remove old file if it exists
    if (SPIFFS.exists("/pot_data.txt"))
    {
        SPIFFS.remove("/pot_data.txt");
    }

    // Open new file
    dataFile = SPIFFS.open("/pot_data.txt", FILE_WRITE);

    if (!dataFile)
    {
        Serial.println("Failed to open file!");
        return;
    }

    // CSV Header
    dataFile.println("Time(ms),DIP,PIP,MCP");

    Serial.println("========================================");
    Serial.println(" Recording Started (3 Minutes)");
    Serial.println("========================================");
    Serial.println("Time(ms),DIP,PIP,MCP");
}

void loop()
{
    static uint32_t lastTick = 0;
    uint32_t elapsed = millis();

    // Stop after 3 minutes
    if (recording && elapsed >= RECORD_DURATION_MS)
    {
        recording = false;

        if (dataFile)
            dataFile.close();

        Serial.println();
        Serial.println("========================================");
        Serial.println(" Recording Complete");
        Serial.println(" File saved as /pot_data.txt");
        Serial.println(" Type R and press ENTER to read it.");
        Serial.println("========================================");
    }

    // Read file
    if (Serial.available())
    {
        char cmd = Serial.read();

        if (cmd == 'R' || cmd == 'r')
        {
            Serial.println();
            Serial.println("========== Saved Data ==========");

            File readFile = SPIFFS.open("/pot_data.txt", FILE_READ);

            if (!readFile)
            {
                Serial.println("Failed to open file!");
            }
            else
            {
                while (readFile.available())
                {
                    Serial.write(readFile.read());
                }
                readFile.close();
            }

            Serial.println();
            Serial.println("========== End ==========");
        }
    }

    if (!recording)
        return;

    // Sample every 50 ms
    if (elapsed - lastTick >= 50)
    {
        lastTick = elapsed;

        int dip = analogRead(POT1_PIN);
        int pip = analogRead(POT2_PIN);
        int mcp = analogRead(POT3_PIN);

        // Print to Serial
        Serial.print(elapsed);
        Serial.print(",");
        Serial.print(dip);
        Serial.print(",");
        Serial.print(pip);
        Serial.print(",");
        Serial.println(mcp);

        // Save to SPIFFS
        if (dataFile)
        {
            dataFile.print(elapsed);
            dataFile.print(",");
            dataFile.print(dip);
            dataFile.print(",");
            dataFile.print(pip);
            dataFile.print(",");
            dataFile.println(mcp);

            dataFile.flush();
        }
    }
}