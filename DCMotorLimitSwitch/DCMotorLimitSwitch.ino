#include <Arduino.h>
#include <ESP32Encoder.h>
#include <PID_v1.h>

// ==================== PINS ====================
constexpr int PWM_PIN   = 25; 
constexpr int DIR1_PIN  = 23;
constexpr int DIR2_PIN  = 4;
constexpr int ENC_A     = 32; 
constexpr int ENC_B     = 33; 
constexpr int LIMIT_PIN = 16; 

// ================ PWM CONFIGURATION ================
constexpr uint32_t PWM_FREQ    = 5000;
constexpr uint8_t  PWM_RES     = 10; 
constexpr uint32_t MAX_DUTY    = (1 << PWM_RES) - 1;
constexpr uint32_t DUTY_SAFE   = (3 * MAX_DUTY) / 4; 

// ================ GLOBALS ================
ESP32Encoder encoder;
bool runComplete = false;

unsigned long lastPrintTime = 0;
long lastEncoderPosition = 0;
const unsigned long elapsedTimeSlice = 100; 

// ================ POSITION TARGET ================
constexpr float TARGET_MM = 160.0f; 
constexpr float PULSES_PER_MM = 10.0f; 
const float TOLERANCE_PULSES = 2.0f; // Stopping tolerance (adjust as needed)

// ================ PID CONFIGURATION ================
double pidInput = 0;      
double pidOutput = 0;     
double pidSetpoint = 0;   

// Your Gains [cite: 312-314]
double Kp = 1.0;
double Ki = 0.13;
double Kd = 0.0;

PID posPID(&pidInput, &pidOutput, &pidSetpoint, Kp, Ki, Kd, DIRECT);

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(DIR1_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT);
  pinMode(LIMIT_PIN, INPUT_PULLUP);

  encoder.attachFullQuad(ENC_A, ENC_B);
  encoder.clearCount();

  ledcAttach(PWM_PIN, PWM_FREQ, PWM_RES);
  ledcWrite(PWM_PIN, 0); 

  delay(500);
  Serial.println("Starting homing...");

  // ======= HOMING ROUTINE =======
  // If limit is already pressed at boot, back off first
  if (digitalRead(LIMIT_PIN) == LOW) {
    Serial.println("Limit pressed at boot, backing off...");
    digitalWrite(DIR1_PIN, LOW);
    digitalWrite(DIR2_PIN, HIGH);
    ledcWrite(PWM_PIN, DUTY_SAFE); 
    unsigned long t0 = millis();
    while (digitalRead(LIMIT_PIN) == LOW && (millis() - t0) < 2000) { delay(5); }
    ledcWrite(PWM_PIN, 0);
    delay(200);
  }

  // Move toward limit switch
  Serial.println("Moving toward limit switch...");
  digitalWrite(DIR1_PIN, HIGH);
  digitalWrite(DIR2_PIN, LOW);
  delay(10);  // Give H-bridge time to set direction
  ledcWrite(PWM_PIN, DUTY_SAFE);

  while (digitalRead(LIMIT_PIN) == HIGH) {
    delay(10);
  }

  Serial.println("Limit reached, homing complete.");

  // Set Home - encoder = 0 at limit switch
  ledcWrite(PWM_PIN, 0);
  digitalWrite(DIR1_PIN, LOW);
  digitalWrite(DIR2_PIN, LOW);
  encoder.clearCount();
  delay(500);

  // =============== POSITION MOVE TO TARGET ===============
  // Target is 160mm away from home (limit switch)
  pidSetpoint = TARGET_MM * PULSES_PER_MM;
  pidInput = 0;
  pidOutput = 0;
  
  Serial.print("Target position (pulses): ");
  Serial.println(pidSetpoint);
  Serial.println("Starting position control...");

  // Configure PID
  posPID.SetMode(AUTOMATIC);
  posPID.SetOutputLimits(50, MAX_DUTY);  // Min output 50 to overcome friction
  posPID.SetSampleTime(10);

  // Set direction AWAY from limit (opposite of homing direction)
  digitalWrite(DIR1_PIN, HIGH);
  digitalWrite(DIR2_PIN, LOW);
  delay(10);

  // Give initial kick to start moving
  ledcWrite(PWM_PIN, DUTY_SAFE / 2);
  delay(50);

  lastPrintTime = millis();
  lastEncoderPosition = 0;

  // Position control loop
  while (true) {
    // Read current position (use raw count, should be negative when moving away)
    long rawCount = encoder.getCount();
    pidInput = (double)labs(rawCount);  // absolute distance from home
    
    // Compute PID
    posPID.Compute();
    
    // Apply PWM
    ledcWrite(PWM_PIN, (int)pidOutput);

    // Check if target reached
    if (pidInput >= pidSetpoint - TOLERANCE_PULSES) {
      Serial.print("Target reached! Position: ");
      Serial.println(pidInput);
      break;
    }

    // Safety: stop if limit switch hit (shouldn't happen when moving away)
    if (digitalRead(LIMIT_PIN) == LOW) {
      Serial.println("ERROR: Limit switch hit during move!");
      break;
    }

    // Logging every 100ms
    unsigned long now = millis();
    if (now - lastPrintTime >= elapsedTimeSlice) {
      Serial.print(now - lastPrintTime);
      Serial.print(",");
      Serial.print(pidInput);
      Serial.print(",");
      Serial.println((int)pidOutput);
      
      lastPrintTime = now;
      lastEncoderPosition = labs(rawCount);
    }
    
    delay(5);
  }

  // Final Stop
  ledcWrite(PWM_PIN, 0);
  digitalWrite(DIR1_PIN, LOW);
  digitalWrite(DIR2_PIN, LOW);
  posPID.SetMode(MANUAL);
  runComplete = true;
  Serial.println("Target Reached.");
}

void loop() {
  // Post-run logging can be added here if needed [cite: 166]
}