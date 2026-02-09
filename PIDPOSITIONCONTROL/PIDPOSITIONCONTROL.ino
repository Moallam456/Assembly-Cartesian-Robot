#include <Arduino.h>
#include <ESP32Encoder.h>

// ===================== PIN DEFINITIONS =====================
const int PWM_PIN   = 25;
const int DIR1_PIN  = 23;
const int DIR2_PIN  = 4;

// Encoder pins - Use pins that support interrupts
// NOTE: Pins 34, 35 are INPUT ONLY and have NO internal pull-ups!
// If using 34/35, you MUST have external pull-up resistors (4.7k to 3.3V)
// Better option: use pins like 32, 33, 26, 27 which have internal pull-ups
const int ENC_A     = 32;  // Changed from 34
const int ENC_B     = 33;  // Changed from 35

const int LIMIT_PIN = 16;   // Active LOW
// ===================== SYSTEM CONSTANT =====================
const float TRAVEL_DISTANCE_MM = 313.0;

// ===================== PWM SETTINGS =====================
const int PWM_FREQ  = 1000;
const int PWM_RES   = 8;
const int PWM_DUTY  = 191;  // Increased for reliable motor start

// ===================== ENCODER =====================
ESP32Encoder encoder;

volatile bool limitHit = false;

// ISR for limit switch - faster response than polling
void IRAM_ATTR limitISR() {
  limitHit = true;
}

void setup() {
  Serial.begin(115200);
  delay(500);  // Wait for serial

  pinMode(DIR1_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT);
  pinMode(LIMIT_PIN, INPUT_PULLUP);

  // Attach interrupt for immediate stop
  attachInterrupt(digitalPinToInterrupt(LIMIT_PIN), limitISR, FALLING);

  // PWM (ESP32 core 3.x)
  if (!ledcAttach(PWM_PIN, PWM_FREQ, PWM_RES)) {
    Serial.println("ERROR: ledcAttach failed!");
  }

  // Quadrature encoder - use fullQuad for higher resolution
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encoder.attachFullQuad(ENC_A, ENC_B);
  encoder.setCount(0);

  Serial.println("=== Encoder Resolution Test ===");
  Serial.println("Motor will run until limit switch is pressed...");
  Serial.printf("Limit switch on pin %d (active LOW)\n", LIMIT_PIN);
  
  // Check initial limit switch state
  if (digitalRead(LIMIT_PIN) == LOW) {
    Serial.println("WARNING: Limit switch already pressed! Move system away first.");
    while (digitalRead(LIMIT_PIN) == LOW) {
      delay(100);
    }
    Serial.println("Limit switch released. Starting in 2 seconds...");
    delay(2000);
  }
}

void loop() {
  // Reset encoder
  encoder.setCount(0);
  
  // Set direction
  digitalWrite(DIR1_PIN, HIGH);
  digitalWrite(DIR2_PIN, LOW);

  Serial.println("Motor starting...");
  Serial.println("Live encoder count:");
  
  // Start motor
  ledcWrite(PWM_PIN, PWM_DUTY);

  unsigned long lastPrint = 0;
  
  // Wait until limit switch is LOW (pressed)
  while (digitalRead(LIMIT_PIN) == HIGH) {
    // Print encoder count every 100ms while traveling
    if (millis() - lastPrint >= 100) {
      Serial.printf("Pulses: %ld\n", encoder.getCount());
      lastPrint = millis();
    }
    delay(1);
  }
  // Get final count
  long pulses = abs(encoder.getCount());
  
  // Immediate stop
  ledcWrite(PWM_PIN, 0);
  digitalWrite(DIR1_PIN, LOW);
  digitalWrite(DIR2_PIN, LOW);
  
  delay(100);  // Debounce and let motor fully stop


  float resolution = (float)pulses / TRAVEL_DISTANCE_MM;

  Serial.println("\n========== RESULTS ==========");
  Serial.println("Limit switch hit - Motor stopped.");
  Serial.printf("Encoder pulses: %ld\n", pulses);
  Serial.printf("Travel distance: %.1f mm\n", TRAVEL_DISTANCE_MM);
  Serial.printf("Resolution: %.4f pulses/mm\n", resolution);
  Serial.printf("Resolution: %.4f mm/pulse\n", TRAVEL_DISTANCE_MM / pulses);
  Serial.println("==============================");
  Serial.println("\nReset board to repeat test.");

  while (true) {
    delay(1000);
  }
}