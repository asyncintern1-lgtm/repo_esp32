/*
 * ============================================================
 *  iTNT Exoskeleton — OLED Menu + Rotary Encoder + Servo Control + Relay
 *  Hardware : SmartElex ESP32-WROOM-32D
 *  Encoder  : HW-040 -> CLK=GPIO27, DT=GPIO25, SW=GPIO26
 *  OLED     : SSD1306 128x64 I2C -> SDA=GPIO23, SCL=GPIO19
 *  Servo 1  : MG996R -> GPIO32
 *  Servo 2  : MG996R -> GPIO33
 *  Relay    : HW-482 (JQC3F-05VDC-C) -> IN=GPIO4 (active LOW)
 * ============================================================
 *  MENU:
 *  - Rotate LEFT  -> move UP
 *  - Rotate RIGHT -> move DOWN
 *  - Press        -> select / enter
 *
 *  SERVO SCREEN:
 *  - Rotate -> adjust angle (0-180)
 *  - Press  -> back to menu
 *
 *  COMBINED SCREEN:
 *  - Rotate -> Servo1 moves, Servo2 mirrors (180-angle)
 *  - Press  -> back to menu
 *
 *  RELAY SCREEN:
 *  - Press  -> toggle relay ON/OFF (stays on relay screen)
 *
 *  WIRING:
 *  Servo signal -> GPIO32 / GPIO33
 *  Servo VCC    -> External 5V/2A (NOT from ESP32!)
 *  Servo GND    -> Common GND with ESP32
 *  Relay IN     -> GPIO4 ("4/free" pin)
 *  Relay VCC    -> Board 5V pin
 *  Relay GND    -> Common GND
 * ============================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>

// ---- OLED ----
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1
#define SDA_PIN        23
#define SCL_PIN        19

// ---- Encoder ----
#define ENC_CLK  27
#define ENC_DT   25
#define ENC_SW   26

// ---- Servo ----
#define SERVO1_PIN  32
#define SERVO2_PIN  33

// ---- Relay ----
#define RELAY_PIN   4
#define RELAY_ON    LOW   // HW-482 is active LOW — flip to HIGH if reversed
#define RELAY_OFF   HIGH

Servo servo1;
Servo servo2;
int servo1Angle = 90;
int servo2Angle = 90;
bool relayState = false;

// ---- Menu ----
const char* menuItems[] = {
    "Servo Motor 1",
    "Servo Motor 2",
    "Combined",
    "Relay",
    "PID Tuning",
    "Sensor Data",
    "Settings"
};
const int MENU_SIZE = 7;

#define VISIBLE_ROWS  5
#define ROW_HEIGHT    12
#define MENU_START_Y   8

// ---- Screen modes ----
enum ScreenMode {
    SCREEN_MENU,
    SCREEN_SERVO1,
    SCREEN_SERVO2,
    SCREEN_COMBINED,
    SCREEN_RELAY,
    SCREEN_GENERIC
};
ScreenMode currentScreen = SCREEN_MENU;

int  selectedItem = 0;
int  scrollOffset = 0;
bool needRedraw   = true;

// ---- Quadrature encoder ----
static const int8_t encTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};
uint8_t encPrevState = 0;
int8_t  encAccum     = 0;

// ---- Button ----
#define DEBOUNCE_MS  50
bool     btnLastState = HIGH;
bool     btnTriggered = false;
unsigned long btnTime = 0;

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
bool oledOK = false;

// ================================================================
void drawMenu() {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 8, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(28, 0);
    display.print("iTNT EXOSKEL");

    display.setTextColor(SSD1306_WHITE);
    for (int i = 0; i < VISIBLE_ROWS; i++) {
        int idx = scrollOffset + i;
        if (idx >= MENU_SIZE) break;
        int yPos = MENU_START_Y + (i * ROW_HEIGHT);
        if (idx == selectedItem) {
            display.fillRect(0, yPos, SCREEN_WIDTH, ROW_HEIGHT, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setCursor(4, yPos + 2);
            display.print("> ");
            display.print(menuItems[idx]);
            display.setTextColor(SSD1306_WHITE);
        } else {
            display.setCursor(10, yPos + 2);
            display.print(menuItems[idx]);
        }
    }

    for (int i = 0; i < MENU_SIZE; i++) {
        int dotY = MENU_START_Y + (i * (SCREEN_HEIGHT - MENU_START_Y) / MENU_SIZE) + 3;
        if (i == selectedItem)
            display.fillCircle(125, dotY, 2, SSD1306_WHITE);
        else
            display.drawCircle(125, dotY, 1, SSD1306_WHITE);
    }
    display.display();
}

// ================================================================
void drawServoScreen(const char* title, int angle) {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 1);
    display.print(title);

    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(25, 18);
    display.print(angle);
    display.print(" deg");
    display.setTextSize(1);

    int barWidth = map(angle, 0, 180, 0, 118);
    display.drawRect(5, 42, 118, 10, SSD1306_WHITE);
    display.fillRect(5, 42, barWidth, 10, SSD1306_WHITE);

    display.drawLine(0, 54, SCREEN_WIDTH, 54, SSD1306_WHITE);
    display.setCursor(2, 56);
    display.print("Rot=Move  Press=Back");
    display.display();
}

// ================================================================
void drawCombinedScreen() {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 1);
    display.print("Combined (Mirror)");

    display.setTextColor(SSD1306_WHITE);
    display.setCursor(2, 14);
    display.print("S1:");
    display.print(servo1Angle);
    display.print(" deg");

    display.setCursor(2, 26);
    display.print("S2:");
    display.print(servo2Angle);
    display.print(" deg");

    int bar1 = map(servo1Angle, 0, 180, 0, 118);
    display.drawRect(5, 36, 118, 7, SSD1306_WHITE);
    display.fillRect(5, 36, bar1, 7, SSD1306_WHITE);

    int bar2 = map(servo2Angle, 0, 180, 0, 118);
    display.drawRect(5, 45, 118, 7, SSD1306_WHITE);
    display.fillRect(5, 45, bar2, 7, SSD1306_WHITE);

    display.drawLine(0, 54, SCREEN_WIDTH, 54, SSD1306_WHITE);
    display.setCursor(2, 56);
    display.print("Rot=Move  Press=Back");
    display.display();
}

// ================================================================
void drawRelayScreen() {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 1);
    display.print("Relay Control");

    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(30, 24);
    display.print(relayState ? "ON" : "OFF");
    display.setTextSize(1);

    display.fillRoundRect(40, 44, 48, 6, 2, relayState ? SSD1306_WHITE : SSD1306_BLACK);
    display.drawRoundRect(40, 44, 48, 6, 2, SSD1306_WHITE);

    display.drawLine(0, 54, SCREEN_WIDTH, 54, SSD1306_WHITE);
    display.setCursor(2, 56);
    display.print("Press=Toggle/Back");
    display.display();
}

// ================================================================
void drawGenericScreen() {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 1);
    display.print(menuItems[selectedItem]);

    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 20);
    display.print("  [Selected]");
    display.setCursor(0, 36);
    display.print("  Coming soon...");

    display.drawLine(0, 54, SCREEN_WIDTH, 54, SSD1306_WHITE);
    display.setCursor(14, 56);
    display.print("Press to go back");
    display.display();
}

// ================================================================
void redraw() {
    switch (currentScreen) {
        case SCREEN_MENU:     drawMenu(); break;
        case SCREEN_SERVO1:   drawServoScreen("Servo Motor 1", servo1Angle); break;
        case SCREEN_SERVO2:   drawServoScreen("Servo Motor 2", servo2Angle); break;
        case SCREEN_COMBINED: drawCombinedScreen(); break;
        case SCREEN_RELAY:    drawRelayScreen(); break;
        case SCREEN_GENERIC:  drawGenericScreen(); break;
    }
}

// ================================================================
void handleEncoder() {
    uint8_t clk = digitalRead(ENC_CLK);
    uint8_t dt  = digitalRead(ENC_DT);
    uint8_t currState = (clk << 1) | dt;

    uint8_t index = (encPrevState << 2) | currState;
    int8_t  dir   = encTable[index & 0x0F];

    if (dir != 0) {
        encAccum += dir;

        if (encAccum >= 2) {
            encAccum = 0;

            if (currentScreen == SCREEN_MENU) {
                if (selectedItem < MENU_SIZE - 1) {
                    selectedItem++;
                    if (selectedItem >= scrollOffset + VISIBLE_ROWS) scrollOffset++;
                    needRedraw = true;
                    Serial.print("DOWN -> ");
                    Serial.println(menuItems[selectedItem]);
                }
            }
            else if (currentScreen == SCREEN_SERVO1) {
                servo1Angle = constrain(servo1Angle + 3, 0, 180);
                servo1.write(servo1Angle);
                needRedraw = true;
                Serial.print("S1: "); Serial.println(servo1Angle);
            }
            else if (currentScreen == SCREEN_SERVO2) {
                servo2Angle = constrain(servo2Angle + 3, 0, 180);
                servo2.write(servo2Angle);
                needRedraw = true;
                Serial.print("S2: "); Serial.println(servo2Angle);
            }
            else if (currentScreen == SCREEN_COMBINED) {
                servo1Angle = constrain(servo1Angle + 3, 0, 180);
                servo2Angle = 180 - servo1Angle;
                servo1.write(servo1Angle);
                servo2.write(servo2Angle);
                needRedraw = true;
            }
        }

        else if (encAccum <= -2) {
            encAccum = 0;

            if (currentScreen == SCREEN_MENU) {
                if (selectedItem > 0) {
                    selectedItem--;
                    if (selectedItem < scrollOffset) scrollOffset--;
                    needRedraw = true;
                    Serial.print("UP -> ");
                    Serial.println(menuItems[selectedItem]);
                }
            }
            else if (currentScreen == SCREEN_SERVO1) {
                servo1Angle = constrain(servo1Angle - 3, 0, 180);
                servo1.write(servo1Angle);
                needRedraw = true;
                Serial.print("S1: "); Serial.println(servo1Angle);
            }
            else if (currentScreen == SCREEN_SERVO2) {
                servo2Angle = constrain(servo2Angle - 3, 0, 180);
                servo2.write(servo2Angle);
                needRedraw = true;
                Serial.print("S2: "); Serial.println(servo2Angle);
            }
            else if (currentScreen == SCREEN_COMBINED) {
                servo1Angle = constrain(servo1Angle - 3, 0, 180);
                servo2Angle = 180 - servo1Angle;
                servo1.write(servo1Angle);
                servo2.write(servo2Angle);
                needRedraw = true;
            }
        }
    }
    encPrevState = currState;
}

// ================================================================
void handleButton() {
    bool btnCurrent = digitalRead(ENC_SW);

    if (btnCurrent == LOW && btnLastState == HIGH) {
        unsigned long now = millis();
        if (now - btnTime > DEBOUNCE_MS) {
            btnTime = now;
            btnTriggered = true;
        }
    }
    btnLastState = btnCurrent;

    if (btnTriggered) {
        btnTriggered = false;

        if (currentScreen == SCREEN_MENU) {
            switch (selectedItem) {
                case 0: currentScreen = SCREEN_SERVO1; break;
                case 1: currentScreen = SCREEN_SERVO2; break;
                case 2: currentScreen = SCREEN_COMBINED; break;
                case 3: currentScreen = SCREEN_RELAY; break;
                default: currentScreen = SCREEN_GENERIC; break;
            }
            needRedraw = true;
            Serial.print("ENTER -> ");
            Serial.println(menuItems[selectedItem]);
        }
        else if (currentScreen == SCREEN_RELAY) {
            relayState = !relayState;
            digitalWrite(RELAY_PIN, relayState ? RELAY_ON : RELAY_OFF);
            needRedraw = true;
            Serial.print("RELAY -> ");
            Serial.println(relayState ? "ON" : "OFF");
        }
        else {
            currentScreen = SCREEN_MENU;
            needRedraw = true;
            Serial.println("BACK to menu");
        }
    }
}

// ================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("=========================");
    Serial.println("iTNT Exoskeleton - Boot");
    Serial.println("=========================");

    // OLED
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);
    Serial.println("I2C started SDA=23 SCL=19");

    if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        Serial.println("OLED found at 0x3C!");
        oledOK = true;
    } else if (display.begin(SSD1306_SWITCHCAPVCC, 0x3D)) {
        Serial.println("OLED found at 0x3D!");
        oledOK = true;
    } else {
        Serial.println("ERROR: OLED not found!");
    }

    // Servos
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    servo1.setPeriodHertz(50);
    servo2.setPeriodHertz(50);
    servo1.attach(SERVO1_PIN, 500, 2400);
    servo2.attach(SERVO2_PIN, 500, 2400);
    servo1.write(servo1Angle);
    servo2.write(servo2Angle);
    Serial.println("Servos ready GP32 GP33");

    // Relay
    pinMode(RELAY_PIN, OUTPUT);
    digitalWrite(RELAY_PIN, RELAY_OFF);   // ensure OFF at boot
    Serial.println("Relay ready GP4 (OFF at boot)");

    // Encoder
    pinMode(ENC_CLK, INPUT_PULLUP);
    pinMode(ENC_DT,  INPUT_PULLUP);
    pinMode(ENC_SW,  INPUT_PULLUP);
    uint8_t clk = digitalRead(ENC_CLK);
    uint8_t dt  = digitalRead(ENC_DT);
    encPrevState = (clk << 1) | dt;
    Serial.println("Encoder ready CLK=27 DT=25 SW=26");

    // Splash
    if (oledOK) {
        display.clearDisplay();
        display.setTextColor(SSD1306_WHITE);
        display.setTextSize(1);
        display.setCursor(20, 10);
        display.print("iTNT AI & V Studio");
        display.setCursor(18, 26);
        display.print("Exoskeleton v1.0");
        display.setCursor(30, 42);
        display.print("Initializing...");
        display.display();
        delay(1500);
        drawMenu();
        Serial.println("Menu ready!");
    }
}

// ================================================================
void loop() {
    handleEncoder();
    handleButton();

    if (needRedraw) {
        redraw();
        needRedraw = false;
    }
}