#include <Arduino.h>
#include <ESP32Encoder.h>

// ===================== PIN DEFINITIONS =====================
const int PWM_PIN   = 25;
const int DIR1_PIN  = 23;
const int DIR2_PIN  = 4;

const int ENC_A     = 34;
const int ENC_B     = 35;

const int LIMIT_PIN = 16;   // Active LOW

// ===================== SYSTEM CONSTANT =====================
const float TRAVEL_DISTANCE_MM = 313;

// ===================== PWM SETTINGS =====================
const int PWM_FREQ  = 1000;
const int PWM_RES   = 8;
const int PWM_DUTY  = 191;  // 75% duty cycle (191/255)

// ===================== ENCODER =====================
ESP32Encoder encoder;

void setup() {
  Serial.begin(115200);

  pinMode(DIR1_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT);
  pinMode(LIMIT_PIN, INPUT_PULLUP);

  // PWM (ESP32 core 3.x)
  ledcAttach(PWM_PIN, PWM_FREQ, PWM_RES);

  // Full Quadrature encoder (counts all 4 edges for maximum resolution)
  encoder.attachFullQuad(ENC_A, ENC_B);
  encoder.setCount(0);

  Serial.println("=== Encoder Resolution Test (Full Quadrature Mode) ===");
}

void loop() {
  // Reset encoder count before starting
  encoder.setCount(0);
  
  Serial.println("Starting homing sequence...");
  Serial.println("Moving towards limit switch...");
  Serial.println("----------------------------------------");
  
  digitalWrite(DIR1_PIN, HIGH);
  digitalWrite(DIR2_PIN, LOW);

  ledcWrite(PWM_PIN, PWM_DUTY);

  unsigned long lastPrintTime = 0;
  
  while (digitalRead(LIMIT_PIN) == HIGH) {
    // Print encoder count every 200ms while moving
    if (millis() - lastPrintTime >= 200) {
      Serial.print("Encoder count: ");
      Serial.println(encoder.getCount());
      lastPrintTime = millis();
    }
  }

  // Capture encoder count immediately when limit switch is hit
  long pulses = encoder.getCount();
  
  // Immediate stop
  ledcWrite(PWM_PIN, 0);
  delay(50); // debounce
  
  Serial.println("----------------------------------------");
  Serial.println("HOMING COMPLETE - Limit switch triggered!");
  Serial.println("========================================");
  Serial.println("RESOLUTION CALCULATION RESULTS:");
  Serial.println("========================================");
  
  Serial.print("Total encoder pulses: ");
  Serial.println(pulses);

  Serial.print("Travel distance: ");
  Serial.print(TRAVEL_DISTANCE_MM);
  Serial.println(" mm");

  float resolution = (float)pulses / TRAVEL_DISTANCE_MM;
  Serial.print("Encoder resolution: ");
  Serial.print(resolution, 4);
  Serial.println(" pulses/mm");
  
  float mmPerPulse = TRAVEL_DISTANCE_MM / (float)pulses;
  Serial.print("                   : ");
  Serial.print(mmPerPulse, 6);
  Serial.println(" mm/pulse");
  
  Serial.println("========================================");
  Serial.println("Reset board to repeat measurement.");

  while (true);
}