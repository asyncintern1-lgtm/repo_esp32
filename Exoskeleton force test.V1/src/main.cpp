/*
 * ============================================================
 *  iTNT Exoskeleton — OLED Menu + Rotary Encoder + Servo Control
 *                     + Relay + HX711 Load Cell Force-Limited Test Stand
 *  Hardware : SmartElex ESP32-WROOM-32D
 *  Encoder  : HW-040 -> CLK=GPIO27, DT=GPIO25, SW=GPIO26
 *  OLED     : SSD1306 128x64 I2C -> SDA=GPIO21, SCL=GPIO22 (board label 21/SDA, 22/SCL)
 *  Servo 1  : MG996R -> GPIO32   (this is the "test stand" servo)
 *  Servo 2  : MG996R -> GPIO33
 *  Relay    : HW-482 (JQC3F-05VDC-C) -> IN=GPIO4 (active LOW)
 *  LoadCell : HX711 -> DT=GPIO16, SCK=GPIO17
 * ============================================================
 *  MAIN MENU:
 *  - Rotate -> move selection, Press -> select/enter
 *  - Items: Force Test, Servo Motor 1, Servo Motor 2, Combined,
 *           Relay, PID Tuning, Sensor Data, Settings
 *
 *  FORCE TEST SUBMENU:
 *  - Continuous Sweep : servo auto-sweeps 0<->180, live force reading,
 *                        freezes (won't push further) if force >= limit
 *  - Discrete Step     : rotate encoder to step servo by fixed degree
 *                        increments; blocked from increasing further
 *                        once force >= limit (can still rotate back)
 *  - Set Force Limit   : rotate encoder to adjust the force limit (kg)
 *  - Back              : return to main menu
 *
 *  RELAY SCREEN:
 *  - Short press -> toggle relay ON/OFF
 *  - Long press (hold >600ms) -> back to menu
 * ============================================================
 *
 *  !!! IMPORTANT: HX711 CALIBRATION_FACTOR below is a PLACEHOLDER !!!
 *  You must calibrate it for your specific load cell. See notes
 *  at the bottom of this file for the calibration procedure.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>
#include <HX711.h>

// ---- OLED ----
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1
#define SDA_PIN        19   // board silkscreen label: 19/SDA
#define SCL_PIN        23   // board silkscreen label: 23/SCL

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

// ---- HX711 Load Cell ----
#define HX711_DT   16
#define HX711_SCK  17

// !!! PLACEHOLDER — replace after calibration (see notes at bottom) !!!
float CALIBRATION_FACTOR = -7050.0;

HX711 loadcell;
float currentForce   = 0.0;   // kg
float forceLimit     = 5.0;   // kg, adjustable on OLED
bool  testTripped     = false; // true when currentForce >= forceLimit

Servo servo1;
Servo servo2;
int servo1Angle = 90;
int servo2Angle = 90;
bool relayState = false;

// ---- Main Menu ----
const char* menuItems[] = {
    "Force Test",
    "Servo Motor 1",
    "Servo Motor 2",
    "Combined",
    "Relay",
    "PID Tuning",
    "Sensor Data",
    "Settings"
};
const int MENU_SIZE = 8;

#define VISIBLE_ROWS  5
#define ROW_HEIGHT    12
#define MENU_START_Y   8

// ---- Force Test Submenu ----
const char* forceMenuItems[] = {
    "Continuous Sweep",
    "Discrete Step",
    "Set Force Limit",
    "Back"
};
const int FORCE_MENU_SIZE = 4;
int selectedForceItem = 0;

// ---- Screen modes ----
enum ScreenMode {
    SCREEN_MENU,
    SCREEN_SERVO1,
    SCREEN_SERVO2,
    SCREEN_COMBINED,
    SCREEN_RELAY,
    SCREEN_FORCE_MENU,
    SCREEN_FORCE_CONTINUOUS,
    SCREEN_FORCE_DISCRETE,
    SCREEN_FORCE_SETLIMIT,
    SCREEN_GENERIC
};
ScreenMode currentScreen = SCREEN_MENU;

int  selectedItem = 0;
int  scrollOffset = 0;
bool needRedraw   = true;

// ---- Force test state ----
int  testServoAngle   = 0;
int  sweepDir         = 1;     // 1 = increasing, -1 = decreasing
unsigned long lastSweepMove = 0;
const int SWEEP_STEP_DELAY  = 30;  // ms between angle increments
const int SWEEP_STEP_SIZE   = 1;   // degrees per increment
const int DISCRETE_STEP_SIZE = 5;  // degrees per encoder tick in discrete mode

// ---- Quadrature encoder (interrupt-driven so no fast rotation is missed) ----
static const int8_t encTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};
volatile uint8_t encPrevState = 0;
volatile int8_t  encAccum     = 0;
volatile int32_t encoderTicks = 0;   // net whole detents since last processed by loop()

// ---- Display refresh throttle (keeps OLED I2C writes from blocking encoder response) ----
unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_MIN_INTERVAL_MS = 40;  // ~25 redraws/sec max

// ---- Button ----
#define DEBOUNCE_MS    50
#define LONG_PRESS_MS  600
bool     btnLastState = HIGH;
bool     btnTriggered = false;
bool     btnHeld      = false;
unsigned long btnTime     = 0;
unsigned long btnDownTime = 0;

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
void drawForceMenu() {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 1);
    display.print("Force Test");

    display.setTextColor(SSD1306_WHITE);
    for (int i = 0; i < FORCE_MENU_SIZE; i++) {
        int yPos = 14 + (i * ROW_HEIGHT);
        if (i == selectedForceItem) {
            display.fillRect(0, yPos, SCREEN_WIDTH, ROW_HEIGHT, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setCursor(4, yPos + 2);
            display.print("> ");
            display.print(forceMenuItems[i]);
            display.setTextColor(SSD1306_WHITE);
        } else {
            display.setCursor(10, yPos + 2);
            display.print(forceMenuItems[i]);
        }
    }
    display.display();
}

// ================================================================
void drawForceTestScreen(const char* title, int angle) {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 10, testTripped ? SSD1306_WHITE : SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 1);
    display.print(title);

    display.setTextColor(SSD1306_WHITE);
    display.setCursor(2, 14);
    display.print("Angle: ");
    display.print(angle);
    display.print(" deg");

    display.setCursor(2, 26);
    display.print("Force: ");
    display.print(currentForce, 2);
    display.print(" kg");

    display.setCursor(2, 38);
    display.print("Limit: ");
    display.print(forceLimit, 2);
    display.print(" kg");

    if (testTripped) {
        display.fillRect(0, 48, SCREEN_WIDTH, 9, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        display.setCursor(20, 49);
        display.print("*** LIMIT HIT ***");
    } else {
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(2, 56);
        display.print("Press = Back");
    }
    display.display();
}

// ================================================================
void drawSetLimitScreen() {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 1);
    display.print("Set Force Limit");

    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(25, 24);
    display.print(forceLimit, 1);
    display.print("kg");
    display.setTextSize(1);

    display.drawLine(0, 54, SCREEN_WIDTH, 54, SSD1306_WHITE);
    display.setCursor(2, 56);
    display.print("Rot=Adjust Press=Back");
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
    display.print("Press=Toggle Hold=Back");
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
        case SCREEN_MENU:              drawMenu(); break;
        case SCREEN_SERVO1:            drawServoScreen("Servo Motor 1", servo1Angle); break;
        case SCREEN_SERVO2:            drawServoScreen("Servo Motor 2", servo2Angle); break;
        case SCREEN_COMBINED:          drawCombinedScreen(); break;
        case SCREEN_RELAY:             drawRelayScreen(); break;
        case SCREEN_FORCE_MENU:        drawForceMenu(); break;
        case SCREEN_FORCE_CONTINUOUS:  drawForceTestScreen("Continuous Sweep", testServoAngle); break;
        case SCREEN_FORCE_DISCRETE:    drawForceTestScreen("Discrete Step", testServoAngle); break;
        case SCREEN_FORCE_SETLIMIT:    drawSetLimitScreen(); break;
        case SCREEN_GENERIC:           drawGenericScreen(); break;
    }
}

// ================================================================
// Reads HX711 (non-blocking check) and updates currentForce + trip flag
void updateForceReading() {
    if (loadcell.is_ready()) {
        currentForce = loadcell.get_units(1);
        if (currentForce < 0) currentForce = 0; // ignore noise/negative jitter near zero
        testTripped = (currentForce >= forceLimit);
    }
}

// ================================================================
// Automatic sweep for Continuous test mode — call every loop()
void handleContinuousSweep() {
    unsigned long now = millis();
    if (now - lastSweepMove < SWEEP_STEP_DELAY) return;
    lastSweepMove = now;

    int nextAngle = testServoAngle + (sweepDir * SWEEP_STEP_SIZE);
    if (nextAngle >= 180) { nextAngle = 180; sweepDir = -1; }
    if (nextAngle <= 0)   { nextAngle = 0;   sweepDir = 1;  }

    bool increasing = (sweepDir == 1);
    if (testTripped && increasing) {
        // Blocked from pushing further into the load — reverse instead
        sweepDir = -1;
        return;
    }

    testServoAngle = nextAngle;
    servo1.write(testServoAngle);
    needRedraw = true;
}

// ================================================================
// Interrupt Service Routine — fires on ANY change of CLK or DT.
// Kept minimal on purpose: just decode direction and bump a counter.
// No servo.write(), no display, no Serial — none of that belongs in an ISR.
void IRAM_ATTR encoderISR() {
    uint8_t clk = digitalRead(ENC_CLK);
    uint8_t dt  = digitalRead(ENC_DT);
    uint8_t currState = (clk << 1) | dt;

    uint8_t index = (encPrevState << 2) | currState;
    int8_t  dir   = encTable[index & 0x0F];

    if (dir != 0) {
        encAccum += dir;
        if (encAccum >= 2)  { encAccum = 0; encoderTicks++; }
        if (encAccum <= -2) { encAccum = 0; encoderTicks--; }
    }
    encPrevState = currState;
}

// ================================================================
// Applies ONE detent's worth of movement (dir = +1 or -1) to whatever
// screen is currently active. Called from the main loop, never from the ISR.
void applyEncoderStep(int dir) {
    if (currentScreen == SCREEN_MENU) {
        selectedItem = constrain(selectedItem + dir, 0, MENU_SIZE - 1);
        if (selectedItem >= scrollOffset + VISIBLE_ROWS) scrollOffset++;
        if (selectedItem < scrollOffset) scrollOffset--;
        needRedraw = true;
    }
    else if (currentScreen == SCREEN_FORCE_MENU) {
        selectedForceItem = constrain(selectedForceItem + dir, 0, FORCE_MENU_SIZE - 1);
        needRedraw = true;
    }
    else if (currentScreen == SCREEN_SERVO1) {
        servo1Angle = constrain(servo1Angle + dir * 3, 0, 180);
        servo1.write(servo1Angle);
        needRedraw = true;
    }
    else if (currentScreen == SCREEN_SERVO2) {
        servo2Angle = constrain(servo2Angle + dir * 3, 0, 180);
        servo2.write(servo2Angle);
        needRedraw = true;
    }
    else if (currentScreen == SCREEN_COMBINED) {
        servo1Angle = constrain(servo1Angle + dir * 3, 0, 180);
        servo2Angle = 180 - servo1Angle;
        servo1.write(servo1Angle);
        servo2.write(servo2Angle);
        needRedraw = true;
    }
    else if (currentScreen == SCREEN_FORCE_DISCRETE) {
        // Increasing direction blocked once force limit is hit; backing off always allowed.
        if (dir > 0 && testTripped) return;
        testServoAngle = constrain(testServoAngle + dir * DISCRETE_STEP_SIZE, 0, 180);
        servo1.write(testServoAngle);
        needRedraw = true;
    }
    else if (currentScreen == SCREEN_FORCE_SETLIMIT) {
        forceLimit = constrain(forceLimit + dir * 0.1f, 0.0f, 50.0f);
        needRedraw = true;
    }
}

// ================================================================
// Drains whatever ticks the ISR has queued up and applies them immediately.
// Runs every loop() — servo motion happens here with no dependency on
// display timing, so rotation speed and motor response now track 1:1.
void handleEncoder() {
    noInterrupts();
    int32_t ticks = encoderTicks;
    encoderTicks = 0;
    interrupts();

    while (ticks > 0) { applyEncoderStep(1);  ticks--; }
    while (ticks < 0) { applyEncoderStep(-1); ticks++; }
}

// ================================================================
void handleButton() {
    bool btnCurrent = digitalRead(ENC_SW);

    // Just pressed
    if (btnCurrent == LOW && btnLastState == HIGH) {
        unsigned long now = millis();
        if (now - btnTime > DEBOUNCE_MS) {
            btnTime = now;
            btnDownTime = now;
            btnHeld = false;
        }
    }

    // Held down long enough -> long-press action (only meaningful on Relay screen)
    if (btnCurrent == LOW && !btnHeld && (millis() - btnDownTime > LONG_PRESS_MS)) {
        btnHeld = true;
        if (currentScreen == SCREEN_RELAY) {
            currentScreen = SCREEN_MENU;
            needRedraw = true;
        }
    }

    // Released -> short press action
    if (btnCurrent == HIGH && btnLastState == LOW) {
        if (!btnHeld) {
            btnTriggered = true;
        }
    }
    btnLastState = btnCurrent;

    if (btnTriggered) {
        btnTriggered = false;

        if (currentScreen == SCREEN_MENU) {
            switch (selectedItem) {
                case 0: // Force Test
                    currentScreen = SCREEN_FORCE_MENU;
                    selectedForceItem = 0;
                    break;
                case 1: currentScreen = SCREEN_SERVO1; break;
                case 2: currentScreen = SCREEN_SERVO2; break;
                case 3: currentScreen = SCREEN_COMBINED; break;
                case 4: currentScreen = SCREEN_RELAY; break;
                default: currentScreen = SCREEN_GENERIC; break;
            }
            needRedraw = true;
        }
        else if (currentScreen == SCREEN_FORCE_MENU) {
            switch (selectedForceItem) {
                case 0: // Continuous Sweep
                    currentScreen = SCREEN_FORCE_CONTINUOUS;
                    testServoAngle = 0;
                    sweepDir = 1;
                    lastSweepMove = millis();
                    servo1.write(testServoAngle);
                    break;
                case 1: // Discrete Step
                    currentScreen = SCREEN_FORCE_DISCRETE;
                    // keep current testServoAngle where it was
                    servo1.write(testServoAngle);
                    break;
                case 2: // Set Force Limit
                    currentScreen = SCREEN_FORCE_SETLIMIT;
                    break;
                case 3: // Back
                    currentScreen = SCREEN_MENU;
                    break;
            }
            needRedraw = true;
        }
        else if (currentScreen == SCREEN_FORCE_CONTINUOUS ||
                 currentScreen == SCREEN_FORCE_DISCRETE ||
                 currentScreen == SCREEN_FORCE_SETLIMIT) {
            currentScreen = SCREEN_FORCE_MENU;
            needRedraw = true;
        }
        else if (currentScreen == SCREEN_RELAY) {
            relayState = !relayState;
            digitalWrite(RELAY_PIN, relayState ? RELAY_ON : RELAY_OFF);
            needRedraw = true;
        }
        else {
            currentScreen = SCREEN_MENU;
            needRedraw = true;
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
    Wire.setClock(400000);  // Fast Mode — most SSD1306 modules support this; drop to 100000 if display glitches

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
    digitalWrite(RELAY_PIN, RELAY_OFF);
    Serial.println("Relay ready GP4 (OFF at boot)");

    // HX711 Load Cell
    loadcell.begin(HX711_DT, HX711_SCK);
    loadcell.set_scale(CALIBRATION_FACTOR);
    loadcell.tare();   // zero out with no load — make sure nothing is touching it at boot
    Serial.println("HX711 ready GP16(DT) GP17(SCK) — tared to zero");

    // Encoder
    pinMode(ENC_CLK, INPUT_PULLUP);
    pinMode(ENC_DT,  INPUT_PULLUP);
    pinMode(ENC_SW,  INPUT_PULLUP);
    uint8_t clk = digitalRead(ENC_CLK);
    uint8_t dt  = digitalRead(ENC_DT);
    encPrevState = (clk << 1) | dt;
    attachInterrupt(digitalPinToInterrupt(ENC_CLK), encoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_DT),  encoderISR, CHANGE);
    Serial.println("Encoder ready CLK=27 DT=25 SW=26 (interrupt-driven)");

    // Splash
    if (oledOK) {
        display.clearDisplay();
        display.setTextColor(SSD1306_WHITE);
        display.setTextSize(1);
        display.setCursor(20, 10);
        display.print("iTNT AI & V Studio");
        display.setCursor(18, 26);
        display.print("Exoskeleton v1.1");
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
    updateForceReading();

    if (currentScreen == SCREEN_FORCE_CONTINUOUS) {
        handleContinuousSweep();
    }

    // Force screens redraw continuously to show live force reading
    if (currentScreen == SCREEN_FORCE_CONTINUOUS || currentScreen == SCREEN_FORCE_DISCRETE) {
        needRedraw = true;
    }

    // Throttle: servo motion above already happened instantly in handleEncoder().
    // The display only needs to catch up at a capped rate — this is what stops
    // fast rotation from feeling laggy, since the OLED write is the slow part.
    unsigned long now = millis();
    if (needRedraw && (now - lastDisplayUpdate < DISPLAY_MIN_INTERVAL_MS)) {
        return;  // skip this redraw pass, try again next loop iteration
    }
    lastDisplayUpdate = now;

    if (needRedraw) {
        redraw();
        needRedraw = false;
    }
}

/*
 * ============================================================
 *  HX711 CALIBRATION PROCEDURE (do this before real force testing)
 * ============================================================
 *  1. Flash this code with CALIBRATION_FACTOR left as-is, nothing
 *     touching the load cell.
 *  2. Open Serial Monitor. Confirm "tared to zero" printed.
 *  3. Temporarily add a print of currentForce in loop() (or watch
 *     it via a debug screen) and place a KNOWN weight on the cell
 *     (e.g. a 1kg weight).
 *  4. Note the raw reading. If CALIBRATION_FACTOR = -7050 gives you
 *     a reading of e.g. 2.3kg for an actual 1kg weight, the real
 *     factor is: -7050 * (2.3 / 1.0) = -16215 (approx).
 *  5. Update CALIBRATION_FACTOR, re-flash, verify it now reads
 *     close to 1.0kg for that same known weight.
 *  6. Re-tare with no load before every test session (mounting
 *     stress/drift is normal for load cells).
 *
 *  Library needed (PlatformIO): lib_deps = bogde/HX711@^0.7.5
 * ============================================================
 */