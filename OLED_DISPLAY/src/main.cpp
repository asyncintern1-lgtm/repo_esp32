/*
 * ============================================================
 *  iTNT Exoskeleton — OLED Menu with Rotary Encoder
 *  Hardware : ESP32-S3 DevKitC-1
 *  Encoder  : HW-040  -> CLK=GPIO4, DT=GPIO5, SW=GPIO6
 *  OLED     : SSD1306 128x64 I2C -> SDA=GPIO8, SCL=GPIO9
 * ============================================================
 *  Rotate LEFT  (CCW) -> move UP in menu
 *  Rotate RIGHT (CW)  -> move DOWN in menu
 *  Press              -> select / enter / back
 * ============================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---- OLED ----
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT   32
#define OLED_RESET     -1
#define SDA_PIN         8
#define SCL_PIN         9

// ---- Encoder ----
#define ENC_CLK   4
#define ENC_DT    5
#define ENC_SW    6

// ---- Menu ----
const char* menuItems[] = {
    "Servo Motor 1",
    "Servo Motor 2",
    "Combined",
    "PID Tuning",
    "Sensor Data",
    "Settings"
};
const int MENU_SIZE = 6;

#define VISIBLE_ROWS   2
#define ROW_HEIGHT     10
#define MENU_START_Y    8

int  selectedItem = 0;
int  scrollOffset = 0;
bool inSubMenu    = false;
bool needRedraw   = true;

// ---- Quadrature state table ----
static const int8_t encTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};
uint8_t encPrevState = 0;
int8_t  encAccum     = 0;

// ---- Button — fast response ----
#define DEBOUNCE_MS  50
bool     btnLastState  = HIGH;
bool     btnTriggered  = false;
unsigned long btnTime  = 0;

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
bool oledOK = false;

// ================================================================
void drawMenu() {
    if (!oledOK) return;
    display.clearDisplay();

    // Title bar
    display.fillRect(0, 0, SCREEN_WIDTH, 8, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(28, 0);
    display.print("iTNT EXOSKEL");

    // Items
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

    // Scroll dots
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
void drawSubMenu() {
    if (!oledOK) return;
    display.clearDisplay();

    display.fillRect(0, 0, SCREEN_WIDTH, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 1);
    display.print(menuItems[selectedItem]);

    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 18);
    display.print("  [Selected]");
    display.setCursor(0, 34);
    display.print("  Coming soon...");

    display.drawLine(0, 53, SCREEN_WIDTH, 53, SSD1306_WHITE);
    display.setCursor(14, 55);
    display.print("Press to go back");

    display.display();
}

// ================================================================
void moveDown() {
    if (selectedItem < MENU_SIZE - 1) {
        selectedItem++;
        if (selectedItem >= scrollOffset + VISIBLE_ROWS) scrollOffset++;
        needRedraw = true;
        Serial.print("DOWN -> ");
        Serial.println(menuItems[selectedItem]);
    }
}

void moveUp() {
    if (selectedItem > 0) {
        selectedItem--;
        if (selectedItem < scrollOffset) scrollOffset--;
        needRedraw = true;
        Serial.print("UP -> ");
        Serial.println(menuItems[selectedItem]);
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
        // threshold = 2 for snappy 1-click = 1-step response
        if (encAccum >= 2) {
            encAccum = 0;
            if (!inSubMenu) moveDown();
        } else if (encAccum <= -2) {
            encAccum = 0;
            if (!inSubMenu) moveUp();
        }
    }
    encPrevState = currState;
}

// ================================================================
void handleButton() {
    bool btnCurrent = digitalRead(ENC_SW);

    // Detect press on falling edge (HIGH->LOW)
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
        if (!inSubMenu) {
            inSubMenu = true;
            needRedraw = true;
            Serial.print("SELECTED -> ");
            Serial.println(menuItems[selectedItem]);
        } else {
            inSubMenu = false;
            needRedraw = true;
            Serial.println("BACK to menu");
        }
    }
}

// ================================================================
void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.println("=========================");
    Serial.println("iTNT Exoskeleton - Boot");
    Serial.println("=========================");

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        Serial.println("OLED found at 0x3C!");
        oledOK = true;
    } else if (display.begin(SSD1306_SWITCHCAPVCC, 0x3D)) {
        Serial.println("OLED found at 0x3D!");
        oledOK = true;
    } else {
        Serial.println("ERROR: OLED not found!");
    }

    pinMode(ENC_CLK, INPUT_PULLUP);
    pinMode(ENC_DT,  INPUT_PULLUP);
    pinMode(ENC_SW,  INPUT_PULLUP);

    uint8_t clk = digitalRead(ENC_CLK);
    uint8_t dt  = digitalRead(ENC_DT);
    encPrevState = (clk << 1) | dt;

    Serial.println("Encoder ready");

    if (oledOK) {
        // Splash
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
        if (inSubMenu) drawSubMenu();
        else drawMenu();
        needRedraw = false;
    }
}