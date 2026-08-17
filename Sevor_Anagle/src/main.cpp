#include <Arduino.h>
#include <ESP32Servo.h>

// ── Servo pins ──
#define SERVO1_PIN 4
#define SERVO2_PIN 5
#define SERVO3_PIN 15
#define SERVO4_PIN 16
#define SERVO5_PIN 17

// ── Pot pin (internal pot of servo 1) ──
#define POT1_PIN 1

// ── Servo objects ──
Servo servo1;
Servo servo2;
Servo servo3;
Servo servo4;
Servo servo5;

// ── PID Gains ──
#define KP  0.5f
#define KI  0.1f
#define KD  0.05f

// ── PID timing ──
#define PID_INTERVAL_MS 20
#define DT              0.02f

// ── PID state for each servo ──
float setpoint[5]   = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f};
float measured[5]   = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
float integral[5]   = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
float prev_error[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
float pid_output[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

// ── PID function ──
float PID_Compute(int id, float sp, float meas)
{
    float error = sp - meas;
    float P_term = KP * error;

    integral[id] += error * DT;
    if (integral[id] >  50.0f) integral[id] =  50.0f;
    if (integral[id] < -50.0f) integral[id] = -50.0f;
    float I_term = KI * integral[id];

    float derivative = (error - prev_error[id]) / DT;
    float D_term = KD * derivative;
    prev_error[id] = error;

    float output = meas + P_term + I_term + D_term;
    if (output > 90.0f) output = 90.0f;
    if (output <   0.0f) output =   0.0f;

    return output;
}

void setup()
{
    Serial.begin(115200);

    // Attach all servos
    servo1.attach(SERVO1_PIN);
    servo2.attach(SERVO2_PIN);
    servo3.attach(SERVO3_PIN);
    servo4.attach(SERVO4_PIN);
    servo5.attach(SERVO5_PIN);

    // Center all servos on startup
    servo1.write(90);
    servo2.write(90);
    servo3.write(90);
    servo4.write(90);
    servo5.write(90);

    delay(1000);
    Serial.println("=== 5 Servo PID + Angle Monitor ===");
    Serial.println("SP | SIM_PV | OUT | REAL_ANGLE");
}

void loop()
{
    static uint32_t lastTick = 0;

    if (millis() - lastTick >= PID_INTERVAL_MS)
    {
        lastTick = millis();

        // Read real angle from servo 1 internal pot
        float realAngle = (analogRead(POT1_PIN) / 4095.0f) * 180.0f;

        // Update all 5 servos
        for (int i = 0; i < 5; i++)
        {
            // Simulated measured angle
            measured[i] += 0.5f;
            if (measured[i] > 90.0f) measured[i] = 0.0f;

            // Run PID
            pid_output[i] = PID_Compute(i, setpoint[i], measured[i]);
        }

        // Send to servos
        servo1.write((int)pid_output[0]);
        servo2.write((int)pid_output[1]);
        servo3.write((int)pid_output[2]);
        servo4.write((int)pid_output[3]);
        servo5.write((int)pid_output[4]);

        // Debug print with real angle
        Serial.print("SP:"); Serial.print(setpoint[0], 1);
        Serial.print(" PV:"); Serial.print(measured[0], 1);
        Serial.print(" OUT:"); Serial.print(pid_output[0], 1);
        Serial.print(" REAL:"); Serial.print(realAngle, 1);
        Serial.println("°");
    }
}