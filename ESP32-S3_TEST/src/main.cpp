#include <Arduino.h>
#include <WiFi.h>

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println("Starting WiFi Scan...");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    delay(100);

    int n = WiFi.scanNetworks();

    if (n == 0)
    {
        Serial.println("No networks found");
    }
    else
    {
        Serial.print(n);
        Serial.println(" networks found");

        for (int i = 0; i < n; i++)
        {
            Serial.print(i + 1);
            Serial.print(" : ");
            Serial.print(WiFi.SSID(i));
            Serial.print("  Signal: ");
            Serial.println(WiFi.RSSI(i));

            delay(10);
        }
    }
}

void loop()
{
}