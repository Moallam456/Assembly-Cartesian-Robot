#include <Arduino.h>

// ---------------- Pin Definitions ----------------
const int PWM_PIN   = 25;   // Motor speed control (PWM)
const int DIR1_PIN  = 23;   // Motor direction pin 1
const int DIR2_PIN  = 4;    // Motor direction pin 2

const int ENC_A     = 34;   // Encoder channel A (input only)
const int ENC_B     = 35;   // Encoder channel B (input only)

// ---------------- PWM Config (ESP32 API) ----------------
#define PWM_FREQ      5000        // 5 kHz
#define PWM_RES       10          // 10-bit resolution
#define MAX_DUTY      ((1 << PWM_RES) - 1)
#define DUTY_50       (MAX_DUTY / 2)

// ---------------- Timing ----------------
#define RUN_TIME_MS   3000        // 3 seconds

// ---------------- Variables ----------------
volatile long encoderCount = 0;
unsigned long startTime = 0;

// ---------------- Encoder ISR ----------------
void IRAM_ATTR readEncoder() {
  int a = digitalRead(ENC_A);
  int b = digitalRead(ENC_B);
  encoderCount += (a == b) ? 1 : -1;
}

// ---------------- Motor Control ----------------
void driveMotor(bool cw, int duty) {
  digitalWrite(DIR1_PIN, cw);
  digitalWrite(DIR2_PIN, !cw);
  ledcWrite(0, duty);  // Channel 0
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  Serial.println("Starting Motor + Encoder Control (ESP32)...");

  // Direction pins
  pinMode(DIR1_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT);

  // PWM setup
  pinMode(PWM_PIN, OUTPUT);
  ledcSetup(0, PWM_FREQ, PWM_RES); // Channel 0
  ledcAttachPin(PWM_PIN, 0);

  // Encoder inputs
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), readEncoder, CHANGE);

  // Start motor clockwise
  driveMotor(true, DUTY_50);
  startTime = millis();
}

// ---------------- Loop ----------------
void loop() {
  // Stop motor after 3 seconds
  if (millis() - startTime >= RUN_TIME_MS) {
    driveMotor(true, 0);  // Stop
    Serial.println("Motor stopped");
    while (1);             // Stop further execution
  }

  // Optional: print encoder count
  // Serial.println(encoderCount);
}
