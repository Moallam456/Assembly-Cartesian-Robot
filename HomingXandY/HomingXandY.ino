#include <Arduino.h>

// ================= X AXIS =================
#define X_STEP_PIN   12
#define X_DIR_PIN    14
#define X_LIMIT_PIN  17    // Active-LOW

#define STEP_DELAY_US 100

// ================= Y AXIS =================
#define PWM_PIN      25
#define DIR1_PIN     23
#define DIR2_PIN     4
#define Y_LIMIT_PIN  16    // Active-LOW

// ================= PWM =================
#define PWM_FREQ 5000
#define PWM_RES  10
#define MAX_DUTY ((1 << PWM_RES) - 1)
#define HOME_DUTY (MAX_DUTY * 0.8)

void setup() {
  Serial.begin(115200);
  delay(1000);

  // -------- Pin setup --------
  pinMode(X_STEP_PIN, OUTPUT);
  pinMode(X_DIR_PIN, OUTPUT);
  pinMode(X_LIMIT_PIN, INPUT_PULLUP);

  pinMode(PWM_PIN, OUTPUT);
  pinMode(DIR1_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT);
  pinMode(Y_LIMIT_PIN, INPUT_PULLUP);

  ledcAttach(PWM_PIN, PWM_FREQ, PWM_RES);

  // ===============================
  // HOME X AXIS (STEPPER)
  // ===============================
  Serial.println("Homing X...");

  digitalWrite(X_DIR_PIN, HIGH);   // direction toward limit

  while (digitalRead(X_LIMIT_PIN) == HIGH) {
    digitalWrite(X_STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
    //delay(1);   // ESP32 watchdog safe
  }

  Serial.println("X homed");

  delay(300);

  // ===============================
  // HOME Y AXIS (DC MOTOR)
  // ===============================
  Serial.println("Homing Y...");

  // set direction (NO braking)
  digitalWrite(DIR1_PIN, HIGH);
  digitalWrite(DIR2_PIN, LOW);
  ledcWrite(PWM_PIN, HOME_DUTY);

  while (digitalRead(Y_LIMIT_PIN) == HIGH) {
    delay(1);   // watchdog safe
  }

  // stop motor (coast)
  ledcWrite(PWM_PIN, 0);
  digitalWrite(DIR1_PIN, LOW);
  digitalWrite(DIR2_PIN, LOW);

  Serial.println("Y homed");
  Serial.println("✅ Homing finished");
}

void loop() {
  // nothing here
}
