#include <Arduino.h>

// ================= X AXIS =================
#define X_STEP_PIN   12
#define X_DIR_PIN    14
#define X_LIMIT_PIN  17    // Active-LOW

#define STEP_DELAY_US 100

// ================= X AXIS MOTION PARAMETERS =================
#define SCREW_PITCH_MM      8.0    // Power screw pitch in mm (2mm per revolution)
#define STEPS_PER_REV       3200    // Stepper motor steps per revolution (1.8° = 200 steps)
#define MICROSTEPPING       1      // Microstepping factor (1 = full step, 2 = half, 4, 8, 16, 32...)

// Calculate steps per mm: (steps_per_rev * microstepping) / pitch
#define STEPS_PER_MM  ((STEPS_PER_REV * MICROSTEPPING) / SCREW_PITCH_MM)  // = 100 steps/mm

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

  delay(500);  // Small delay before moving

  // ===============================
  // MOVE X AXIS 100mm AFTER HOMING
  // ===============================
  moveX_mm(331.71);  // Move 100mm in the opposite direction of homing
}

// ===============================
// FUNCTION: Move X axis by millimeters
// ===============================
void moveX_mm(float distance_mm) {
  long steps = (long)(distance_mm * STEPS_PER_MM);
  
  Serial.print("Moving X: ");
  Serial.print(distance_mm);
  Serial.print(" mm (");
  Serial.print(steps);
  Serial.println(" steps)");

  // Set direction (LOW = away from limit switch, opposite of homing)
  if (distance_mm >= 0) {
    digitalWrite(X_DIR_PIN, LOW);   // Move away from home
  } else {
    digitalWrite(X_DIR_PIN, HIGH);  // Move toward home
    steps = -steps;  // Make steps positive for the loop
  }

  // Execute steps
  for (long i = 0; i < steps; i++) {
    digitalWrite(X_STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
    
    // Safety: stop if we hit the limit switch when moving toward home
    if (distance_mm < 0 && digitalRead(X_LIMIT_PIN) == LOW) {
      Serial.println("Limit switch triggered - stopping");
      break;
    }
  }

  Serial.println("X move complete");
}

void loop() {
  // nothing here
}
