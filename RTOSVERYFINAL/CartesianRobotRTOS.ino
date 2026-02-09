// =====================================================================
// CARTESIAN ROBOT - RTOS-BASED SORTING & ASSEMBLY SYSTEM
// X-Axis: Stepper Motor | Y-Axis: DC Motor with PID Control
// FreeRTOS task-based coordination for multi-axis motion
// =====================================================================

#include <Arduino.h>
#include <PID_v1.h>
#include <esp_now.h>
#include <WiFi.h>
#include "Adafruit_VL53L0X.h"

// ===================== X-AXIS (STEPPER) CONFIGURATION =====================
#define X_STEP_PIN       12
#define X_DIR_PIN        14
#define X_LIMIT_PIN      17    // Active-LOW

#define STEP_DELAY_US    100
#define LEAD_SCREW_PITCH_MM   2.0
#define LEAD_SCREW_STARTS     4
#define LEAD_SCREW_LEAD_MM    (LEAD_SCREW_PITCH_MM * LEAD_SCREW_STARTS)  // 8mm
#define STEPS_PER_REVOLUTION  3200
#define STEPS_PER_MM          (STEPS_PER_REVOLUTION / LEAD_SCREW_LEAD_MM)  // 400 steps/mm

// ===================== Y-AXIS (DC MOTOR + PID) CONFIGURATION =====================
const int Y_PWM_PIN   = 25;
const int Y_DIR1_PIN  = 23;
const int Y_DIR2_PIN  = 4;
const int Y_ENC_A     = 32;
const int Y_ENC_B     = 33;
const int Y_LIMIT_PIN = 16;   // Active LOW

// PWM Configuration
const int PWM_FREQ = 20000;      // 20 kHz
const int PWM_RESOLUTION = 8;    // 8-bit
const int MAX_PWM = 191;         // ~75% duty
const int MIN_PWM = 40;

// Encoder Configuration
const float PULSES_PER_MM = 52.3898;
const float MM_PER_PULSE  = 1.0 / PULSES_PER_MM;

// PID Configuration (P-only)
double Kp = 50.0, Ki = 0.0, Kd = 0.0;
double pidInput = 0.0, pidOutput = 0.0, pidSetpoint = 0.0;
PID myPID(&pidInput, &pidOutput, &pidSetpoint, Kp, Ki, Kd, DIRECT);

const float ERROR_TOLERANCE_MM = 1.0;
const unsigned long CONTROL_INTERVAL_MS = 10;
const unsigned long SETTLING_TIME_MS = 500;
const int HOMING_PWM = 180;
const unsigned long HOMING_SETTLE_MS = 1000;

// ===================== PNEUMATIC/RELAY CONFIGURATION =====================
#define RELAY_SUCTION     2     // Suction pump relay
#define RELAY_FORWARD     19    // Forward stroke relay  
#define RELAY_BACKWARD    18    // Backward stroke relay

// Distance sensor and pneumatic control
const int DISTANCE_TOLERANCE_MM = 2;  // ±2mm tolerance for stable readings
const int STABLE_READINGS_COUNT = 5;  // Number of consecutive stable readings required
const int DISTANCE_READING_INTERVAL_MS = 50;  // Reading interval
const int MAX_VALID_DISTANCE_MM = 400;  // Maximum valid distance (sensor returns 8190 on error)
const int MIN_VALID_DISTANCE_MM = 10;   // Minimum valid distance

// Moving average filter for distance sensor
const int DISTANCE_READINGS_BUFFER = 5;
int distanceReadings[DISTANCE_READINGS_BUFFER] = {0};
int distanceReadIndex = 0;
long distanceTotal = 0;
bool distanceBufferFilled = false;

// VL53L0X distance sensor
Adafruit_VL53L0X distanceSensor = Adafruit_VL53L0X();

// ===================== POSITION MATRICES =====================
// Reference positions (measured from home)
const float X_PICKUP = 355.71;  // Pickup position (absolute from X home)
const float Y_PICKUP = 148.5;   // Pickup position (absolute from Y home)

// X-axis offsets from PICKUP position (pickup - offset = actual position)
const float X_BLACK_SLOT_OFFSETS[4] = {122.915, 187.915, 122.915, 187.915};
const float X_WHITE_SLOT_OFFSETS[4] = {122.915, 187.915, 122.915, 187.915};
const float X_TEMP_SLOT_OFFSETS[8]  = {283.040, 283.040, 283.040, 283.040,  // White temp (indices 0-3)
                                        343.040, 343.040, 343.040, 343.040}; // Black temp (indices 4-7)

// Y-axis positions (measured from Y home) - unchanged
const float Y_BLACK_SLOTS[4] = {73.0, 123.0, 73.0, 123.0};
const float Y_WHITE_SLOTS[4] = {191.0, 256.0, 191.0, 256.0};
const float Y_BLACK_TEMP[4]  = {88.0, 150.0, 210.0, 272.5};
const float Y_WHITE_TEMP[4]  = {67.0, 110.0, 174.0, 235.0};

// ===================== SYSTEM STATE & DATA STRUCTURES =====================
enum PartType  { PART_BASE, PART_LID };
enum PartColor { COLOR_WHITE, COLOR_BLACK };
enum RobotState { 
  ROBOT_IDLE, 
  ROBOT_HOMING, 
  ROBOT_MOVING, 
  ROBOT_AT_POSITION, 
  ROBOT_PROCESSING 
};

struct Position2D {
  float x;
  float y;
  bool valid;
};

struct BaseSlot {
  bool occupied;
  bool assembled;
  Position2D pos;
};

struct LidSlot {
  bool occupied;
  Position2D pos;
};

// Storage arrays
BaseSlot whiteBaseSlots[4];
BaseSlot blackBaseSlots[4];
LidSlot whiteTempLidSlots[4];
LidSlot blackTempLidSlots[4];

// Job structure
enum JobPhase {
  PHASE_NONE,
  PHASE_GO_PICKUP,
  PHASE_STORE_BASE,
  PHASE_STORE_LID_TEMP,
  PHASE_ASSEMBLE_FROM_INPUT,
  PHASE_FETCH_LID_FROM_TEMP,
  PHASE_ASSEMBLE_TO_BASE
};

struct Job {
  bool active;
  PartType type;
  PartColor color;
  JobPhase phase;
  int slotIndex;
  Position2D targetPos;
} currentJob;

// ===================== AXIS STATE =====================
struct AxisState {
  float currentPosition;
  float targetPosition;
  bool isHomed;
  bool atTarget;
  bool isMoving;
};

AxisState xAxis = {0, 0, false, false, false};
AxisState yAxis = {0, 0, false, false, false};

volatile long yEncoderCount = 0;
RobotState robotState = ROBOT_IDLE;
bool systemReady = false;  // Flag to indicate system is ready to accept jobs

// ===================== RTOS HANDLES =====================
TaskHandle_t xAxisTaskHandle = NULL;
TaskHandle_t yAxisTaskHandle = NULL;
TaskHandle_t supervisorTaskHandle = NULL;
TaskHandle_t commandProcessorTaskHandle = NULL;

SemaphoreHandle_t xAxisMutex;
SemaphoreHandle_t yAxisMutex;
SemaphoreHandle_t jobMutex;
QueueHandle_t commandQueue;

// Command structure for queue
struct Command {
  PartType type;
  PartColor color;
};

// ===================== ESP-NOW CONFIGURATION =====================
// Part data message structure
typedef struct espnow_message {
  uint8_t partType;   // 0=PART_BASE, 1=PART_LID
  uint8_t partColor;  // 0=COLOR_WHITE, 1=COLOR_BLACK
} espnow_message;

// Status message structure for two-way communication
typedef struct status_message {
  uint8_t messageType;  // 0=READY, 1=ACK, 2=BUSY, 3=ERROR
  uint8_t data;         // Additional data (e.g., queue space)
} status_message;

#define MSG_READY 0
#define MSG_ACK   1
#define MSG_BUSY  2
#define MSG_ERROR 3

// Sender ESP MAC address (rtodscodewithrelay ESP)
uint8_t senderMacAddress[] = {0x14, 0x33, 0x5C, 0x31, 0x73, 0xC4};
bool senderRegistered = false;

// ===================== Y-AXIS ENCODER ISR =====================
void IRAM_ATTR yEncoderISR_A() {
  int a = digitalRead(Y_ENC_A);
  int b = digitalRead(Y_ENC_B);
  if (a == b) yEncoderCount--;
  else yEncoderCount++;
}

void IRAM_ATTR yEncoderISR_B() {
  int a = digitalRead(Y_ENC_A);
  int b = digitalRead(Y_ENC_B);
  if (a == b) yEncoderCount++;
  else yEncoderCount--;
}

// ===================== MOTOR CONTROL FUNCTIONS =====================
// Y-Axis Motor Control
void yMotorCW(int pwm) {
  digitalWrite(Y_DIR1_PIN, LOW);
  digitalWrite(Y_DIR2_PIN, HIGH);
  ledcWrite(Y_PWM_PIN, constrain(pwm, 0, MAX_PWM));
}

void yMotorCCW(int pwm) {
  digitalWrite(Y_DIR1_PIN, HIGH);
  digitalWrite(Y_DIR2_PIN, LOW);
  ledcWrite(Y_PWM_PIN, constrain(pwm, 0, MAX_PWM));
}

void yMotorStop() {
  digitalWrite(Y_DIR1_PIN, LOW);
  digitalWrite(Y_DIR2_PIN, LOW);
  ledcWrite(Y_PWM_PIN, 0);
}

// X-Axis Stepper Control
void xStepForward(uint32_t steps) {
  digitalWrite(X_DIR_PIN, LOW);
  for (uint32_t i = 0; i < steps; i++) {
    digitalWrite(X_STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
}

void xStepBackward(uint32_t steps) {
  digitalWrite(X_DIR_PIN, HIGH);
  for (uint32_t i = 0; i < steps; i++) {
    digitalWrite(X_STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
}

// ===================== LIMIT SWITCH FUNCTIONS =====================
bool isYLimitHit() {
  int lowCount = 0;
  for (int i = 0; i < 5; i++) {
    if (digitalRead(Y_LIMIT_PIN) == LOW) lowCount++;
    delay(2);
  }
  return (lowCount == 5);
}

bool isXLimitHit() {
  return (digitalRead(X_LIMIT_PIN) == LOW);
}

// ===================== STORAGE HELPER FUNCTIONS =====================
int findFirstEmptyBaseSlot(PartColor c) {
  BaseSlot* arr = (c == COLOR_WHITE) ? whiteBaseSlots : blackBaseSlots;
  for (int i = 0; i < 4; i++) {
    if (!arr[i].occupied) return i;
  }
  return -1;
}

int findFirstUnassembledBaseSlot(PartColor c) {
  BaseSlot* arr = (c == COLOR_WHITE) ? whiteBaseSlots : blackBaseSlots;
  for (int i = 0; i < 4; i++) {
    if (arr[i].occupied && !arr[i].assembled) return i;
  }
  return -1;
}

int findFirstEmptyTempLidSlot(PartColor c) {
  LidSlot* arr = (c == COLOR_WHITE) ? whiteTempLidSlots : blackTempLidSlots;
  for (int i = 0; i < 4; i++) {
    if (!arr[i].occupied) return i;
  }
  return -1;
}

int findFirstOccupiedTempLid(PartColor c) {
  LidSlot* arr = (c == COLOR_WHITE) ? whiteTempLidSlots : blackTempLidSlots;
  for (int i = 0; i < 4; i++) {
    if (arr[i].occupied) return i;
  }
  return -1;
}

void markBaseStored(PartColor c, int idx) {
  BaseSlot* arr = (c == COLOR_WHITE) ? whiteBaseSlots : blackBaseSlots;
  arr[idx].occupied = true;
  arr[idx].assembled = false;
}

void markBaseAssembled(PartColor c, int idx) {
  BaseSlot* arr = (c == COLOR_WHITE) ? whiteBaseSlots : blackBaseSlots;
  arr[idx].assembled = true;
}

void setTempLid(PartColor c, int idx, bool occ) {
  LidSlot* arr = (c == COLOR_WHITE) ? whiteTempLidSlots : blackTempLidSlots;
  arr[idx].occupied = occ;
}

Position2D getBasePosition(PartColor c, int idx) {
  // Calculate X position: pickup position - offset from pickup
  float xPos;
  if (c == COLOR_WHITE) {
    xPos = X_PICKUP - X_WHITE_SLOT_OFFSETS[idx];
    return {xPos, Y_WHITE_SLOTS[idx], true};
  } else {
    xPos = X_PICKUP - X_BLACK_SLOT_OFFSETS[idx];
    return {xPos, Y_BLACK_SLOTS[idx], true};
  }
}

Position2D getTempPosition(PartColor c, int idx) {
  // Calculate X position: pickup position - offset from pickup
  // White temp uses offsets[0-3], Black temp uses offsets[4-7]
  float xPos;
  if (c == COLOR_WHITE) {
    xPos = X_PICKUP - X_TEMP_SLOT_OFFSETS[idx];  // Indices 0-3 for white
    return {xPos, Y_WHITE_TEMP[idx], true};
  } else {
    xPos = X_PICKUP - X_TEMP_SLOT_OFFSETS[idx + 4];  // Indices 4-7 for black
    return {xPos, Y_BLACK_TEMP[idx], true};
  }
}

// ===================== FORWARD DECLARATIONS =====================
void sendStatusToSender(uint8_t msgType, uint8_t data = 0);

// ===================== PNEUMATIC CONTROL FUNCTIONS =====================
// Initialize distance sensor
bool initDistanceSensor() {
  if (!distanceSensor.begin()) {
    Serial.println("[DISTANCE] ✗ Failed to initialize VL53L0X sensor");
    return false;
  }
  
  // Set high accuracy mode for stable readings
  distanceSensor.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_ACCURACY);
  Serial.println("[DISTANCE] ✓ VL53L0X sensor initialized");
  return true;
}

// Reset distance sensor moving average buffer
void resetDistanceBuffer() {
  for (int i = 0; i < DISTANCE_READINGS_BUFFER; i++) {
    distanceReadings[i] = 0;
  }
  distanceTotal = 0;
  distanceReadIndex = 0;
  distanceBufferFilled = false;
}

// Get filtered distance reading with validation
int getFilteredDistance() {
  VL53L0X_RangingMeasurementData_t measure;
  distanceSensor.rangingTest(&measure, false);
  
  // Check if measurement is valid (RangeStatus 0 = valid, 4 = out of range)
  if (measure.RangeStatus != 4 && measure.RangeStatus != 2) {
    int reading = measure.RangeMilliMeter;
    
    // Validate range - reject crazy high values and too-close readings
    if (reading >= MIN_VALID_DISTANCE_MM && reading <= MAX_VALID_DISTANCE_MM) {
      // Apply moving average filter
      distanceTotal = distanceTotal - distanceReadings[distanceReadIndex];
      distanceReadings[distanceReadIndex] = reading;
      distanceTotal = distanceTotal + distanceReadings[distanceReadIndex];
      distanceReadIndex = (distanceReadIndex + 1) % DISTANCE_READINGS_BUFFER;
      
      if (distanceReadIndex == 0) distanceBufferFilled = true;
      
      int average;
      if (distanceBufferFilled) {
        average = distanceTotal / DISTANCE_READINGS_BUFFER;
      } else {
        average = distanceTotal / (distanceReadIndex == 0 ? DISTANCE_READINGS_BUFFER : distanceReadIndex);
      }
      return average;
    } else {
      // Reading out of valid range
      Serial.print("[DISTANCE] Invalid range rejected: ");
      Serial.print(reading);
      Serial.println("mm (out of bounds)");
      return -1;
    }
  } else {
    // Sensor error (out of range or signal fail)
    Serial.print("[DISTANCE] Sensor error - Status: ");
    Serial.println(measure.RangeStatus);
    return -1;
  }
}

// Wait for stable distance readings (indicates contact/limit reached)
bool waitForStableDistance(const char* operation) {
  Serial.print("[PNEUMATIC] ");
  Serial.print(operation);
  Serial.println(" - Waiting for stable distance...");
  
  // Reset buffer to ensure clean readings
  resetDistanceBuffer();
  vTaskDelay(pdMS_TO_TICKS(100)); // Allow sensor to stabilize
  
  int stableCount = 0;
  int lastDistance = -1;
  int invalidReadingCount = 0;
  const int MAX_INVALID_READINGS = 10;  // Allow up to 10 invalid readings before timeout
  unsigned long lastReadTime = 0;
  unsigned long operationStartTime = millis();
  const unsigned long MAX_OPERATION_TIME_MS = 10000; // 10 second timeout
  
  while (stableCount < STABLE_READINGS_COUNT) {
    // Timeout check
    if (millis() - operationStartTime > MAX_OPERATION_TIME_MS) {
      Serial.print("[PNEUMATIC] ⚠ Timeout after ");
      Serial.print(MAX_OPERATION_TIME_MS / 1000);
      Serial.println(" seconds - proceeding anyway");
      return false;
    }
    
    if (millis() - lastReadTime >= DISTANCE_READING_INTERVAL_MS) {
      int currentDistance = getFilteredDistance();
      
      if (currentDistance > 0) { // Valid reading
        invalidReadingCount = 0; // Reset invalid counter
        
        if (lastDistance > 0) {
          int difference = abs(currentDistance - lastDistance);
          
          if (difference <= DISTANCE_TOLERANCE_MM) {
            stableCount++;
            Serial.print("[PNEUMATIC] Stable reading ");
            Serial.print(stableCount);
            Serial.print("/");
            Serial.print(STABLE_READINGS_COUNT);
            Serial.print(" - Distance: ");
            Serial.print(currentDistance);
            Serial.println("mm");
          } else {
            // Readings not stable yet - only reset if change is significant
            if (difference > DISTANCE_TOLERANCE_MM * 3) {
              stableCount = 0;
            }
          }
        }
        lastDistance = currentDistance;
      } else {
        // Invalid reading
        invalidReadingCount++;
        if (invalidReadingCount >= MAX_INVALID_READINGS) {
          Serial.println("[PNEUMATIC] ✗ Too many invalid readings - operation failed");
          return false;
        }
      }
      lastReadTime = millis();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  
  Serial.print("[PNEUMATIC] ");
  Serial.print(operation);
  Serial.print(" complete - Final distance: ");
  Serial.print(lastDistance);
  Serial.println("mm");
  return true;
}

// Pneumatic control functions
void activateForwardStroke() {
  digitalWrite(RELAY_FORWARD, LOW);   // Relay ON (Active LOW)
  digitalWrite(RELAY_BACKWARD, HIGH); // Ensure backward is OFF
  Serial.println("[PNEUMATIC] Forward stroke activated");
}

void activateBackwardStroke() {
  digitalWrite(RELAY_BACKWARD, LOW);  // Relay ON (Active LOW)
  digitalWrite(RELAY_FORWARD, HIGH);  // Ensure forward is OFF
  Serial.println("[PNEUMATIC] Backward stroke activated");
}

void stopPneumaticStroke() {
  digitalWrite(RELAY_FORWARD, HIGH);  // Both relays OFF
  digitalWrite(RELAY_BACKWARD, HIGH);
  Serial.println("[PNEUMATIC] Pneumatic stroke stopped");
}

void activateSuction() {
  digitalWrite(RELAY_SUCTION, LOW);   // Relay ON (Active LOW)
  Serial.println("[PNEUMATIC] Suction activated");
}

void deactivateSuction() {
  digitalWrite(RELAY_SUCTION, HIGH);  // Relay OFF
  Serial.println("[PNEUMATIC] Suction deactivated");
}

// Complete pick sequence
void executePickSequence() {
  Serial.println("\n[PICK] ══════════════════════════════════════");
  Serial.println("[PICK] Starting pick sequence...");
  
  // Step 1: Forward stroke until contact
  activateForwardStroke();
  waitForStableDistance("Forward stroke");
  stopPneumaticStroke();
  
  // Step 2: Activate suction
  delay(200); // Brief pause
  activateSuction();
  delay(500); // Allow suction to establish
  
  // Step 3: Backward stroke to retract
  activateBackwardStroke();
  waitForStableDistance("Backward stroke");
  stopPneumaticStroke();
  
  Serial.println("[PICK] ✓ Pick sequence complete");
  Serial.println("[PICK] ══════════════════════════════════════\n");
}

// Complete place sequence  
void executePlaceSequence() {
  Serial.println("\n[PLACE] ═════════════════════════════════════");
  Serial.println("[PLACE] Starting place sequence...");
  
  // Step 1: Forward stroke until contact
  activateForwardStroke();
  waitForStableDistance("Forward stroke");
  stopPneumaticStroke();
  
  // Step 2: Deactivate suction to release part
  delay(200); // Brief pause
  deactivateSuction();
  delay(300); // Allow part to settle
  
  // Step 3: Backward stroke to retract
  activateBackwardStroke();
  waitForStableDistance("Backward stroke");
  stopPneumaticStroke();
  
  Serial.println("[PLACE] ✓ Place sequence complete");
  Serial.println("[PLACE] ═════════════════════════════════════\n");
}

// ===================== X-AXIS CONTROL TASK =====================
void xAxisTask(void* parameter) {
  Serial.println("\n[X-Task] ✓ Started on Core " + String(xPortGetCoreID()));
  
  const uint32_t STEPS_PER_CHUNK = 200;  // Move 200 steps at a time (~0.5mm)
  
  while (1) {
    if (xSemaphoreTake(xAxisMutex, portMAX_DELAY) == pdTRUE) {
      if (xAxis.isMoving && !xAxis.atTarget) {
        float delta = xAxis.targetPosition - xAxis.currentPosition;
        
        if (abs(delta) > 0.5) {  // 0.5mm tolerance
          bool forward = (delta > 0);
          uint32_t totalStepsRemaining = (uint32_t)(abs(delta) * STEPS_PER_MM);
          
          // Move in small chunks to avoid blocking
          uint32_t stepsThisIteration = min(STEPS_PER_CHUNK, totalStepsRemaining);
          
          if (forward) {
            digitalWrite(X_DIR_PIN, LOW);
          } else {
            digitalWrite(X_DIR_PIN, HIGH);
          }
          
          // Execute steps for this chunk
          for (uint32_t i = 0; i < stepsThisIteration; i++) {
            digitalWrite(X_STEP_PIN, HIGH);
            delayMicroseconds(STEP_DELAY_US);
            digitalWrite(X_STEP_PIN, LOW);
            delayMicroseconds(STEP_DELAY_US);
          }
          
          // Update current position based on actual steps moved
          float movedMM = (float)stepsThisIteration / STEPS_PER_MM;
          if (forward) {
            xAxis.currentPosition += movedMM;
          } else {
            xAxis.currentPosition -= movedMM;
          }
          
          // Check if we've reached target
          float remainingDelta = xAxis.targetPosition - xAxis.currentPosition;
          if (abs(remainingDelta) <= 0.5) {
            xAxis.currentPosition = xAxis.targetPosition;
            xAxis.atTarget = true;
            xAxis.isMoving = false;
            
            Serial.print("[X-Task] Reached: ");
            Serial.print(xAxis.currentPosition, 2);
            Serial.println(" mm");
          }
        } else {
          xAxis.atTarget = true;
          xAxis.isMoving = false;
        }
      }
      xSemaphoreGive(xAxisMutex);
    }
    
    vTaskDelay(pdMS_TO_TICKS(1));  // Yield more frequently
  }
}

// ===================== Y-AXIS CONTROL TASK =====================
void yAxisTask(void* parameter) {
  Serial.println("\n[Y-Task] ✓ Started on Core " + String(xPortGetCoreID()));
  
  unsigned long lastControlTime = millis();
  float lastPositionMM = 0.0;
  float velocity = 0.0;
  unsigned long settledStartTime = 0;
  bool isSettled = false;
  bool wasMoving = false;
  
  // Stuck detection variables
  unsigned long stuckCheckTime = 0;
  float lastStuckPosition = 0.0;
  int stuckCounter = 0;
  const float STUCK_THRESHOLD_MM = 0.1;  // Position must change by at least this much
  const unsigned long STUCK_CHECK_INTERVAL_MS = 1000;  // Check every 1 second
  const int BOOST_PWM = 191;  // Maximum PWM for breaking free
  
  while (1) {
    if (xSemaphoreTake(yAxisMutex, portMAX_DELAY) == pdTRUE) {
      
      // Detect start of new movement and reset PID state
      if (yAxis.isMoving && !wasMoving) {
        Serial.print("[Y-Task] New movement started. Current: ");
        Serial.print(yAxis.currentPosition, 2);
        Serial.print(" mm, Target: ");
        Serial.print(yAxis.targetPosition, 2);
        Serial.println(" mm");
        
        // Reset PID state exactly like original resetPID()
        myPID.SetMode(MANUAL);
        pidOutput = 0;
        myPID.SetMode(AUTOMATIC);
        
        velocity = 0.0;
        noInterrupts();
        long pulses = yEncoderCount;
        interrupts();
        lastPositionMM = pulses * MM_PER_PULSE;
        
        isSettled = false;
        settledStartTime = 0;
        lastControlTime = millis();
        wasMoving = true;
        
        // Reset stuck detection on new movement
        stuckCheckTime = 0;
        stuckCounter = 0;
      } else if (!yAxis.isMoving) {
        wasMoving = false;
      }
      
      if (yAxis.isMoving && !yAxis.atTarget) {
        // PID control loop - EXACT logic from original code
        unsigned long now = millis();
        float dt = (now - lastControlTime) / 1000.0;
        if (dt <= 0) dt = 0.01;
        lastControlTime = now;
        
        noInterrupts();
        long pulses = yEncoderCount;
        interrupts();
        
        yAxis.currentPosition = pulses * MM_PER_PULSE;
        pidInput = yAxis.currentPosition;
        pidSetpoint = yAxis.targetPosition;
        float errorMM = pidSetpoint - pidInput;
        
        velocity = (yAxis.currentPosition - lastPositionMM) / dt;
        lastPositionMM = yAxis.currentPosition;
        
        // Stuck detection - check if position hasn't changed significantly
        if (stuckCheckTime == 0) {
          stuckCheckTime = now;
          lastStuckPosition = yAxis.currentPosition;
        } else if (now - stuckCheckTime >= STUCK_CHECK_INTERVAL_MS) {
          float positionChange = abs(yAxis.currentPosition - lastStuckPosition);
          
          if (positionChange < STUCK_THRESHOLD_MM && abs(errorMM) > ERROR_TOLERANCE_MM) {
            // System is stuck! Apply boost PWM
            stuckCounter++;
            Serial.print("[Y-Task] STUCK DETECTED! Counter=");
            Serial.print(stuckCounter);
            Serial.print(" | Pos change=");
            Serial.print(positionChange, 3);
            Serial.println("mm - Applying BOOST PWM");
            
            // Apply maximum PWM in correct direction for 200ms
            if (errorMM > 0) {
              yMotorCW(BOOST_PWM);
            } else {
              yMotorCCW(BOOST_PWM);
            }
            delay(200);  // Short burst
            
          } else {
            stuckCounter = 0;  // Reset if moving
          }
          
          stuckCheckTime = now;
          lastStuckPosition = yAxis.currentPosition;
        }
        
        // Debug output every 100ms
        static unsigned long lastDebug = 0;
        if (now - lastDebug >= 100) {
          Serial.print("Y: Pos=");
          Serial.print(yAxis.currentPosition, 2);
          Serial.print(" | Target=");
          Serial.print(pidSetpoint, 2);
          Serial.print(" | Err=");
          Serial.print(errorMM, 2);
          Serial.print(" | PWM=");
          Serial.print((int)pidOutput);
          if (stuckCounter > 0) {
            Serial.print(" | STUCK:");
            Serial.print(stuckCounter);
          }
          Serial.println();
          lastDebug = now;
        }
        
        // Settling check - EXACT logic from original
        if (abs(errorMM) <= ERROR_TOLERANCE_MM) {
          if (!isSettled) {
            if (settledStartTime == 0) {
              settledStartTime = now;
            } else if (now - settledStartTime >= SETTLING_TIME_MS) {
              isSettled = true;
              yAxis.atTarget = true;
              yAxis.isMoving = false;
              yMotorStop();
              
              Serial.print("[Y-Task] Reached: ");
              Serial.print(yAxis.currentPosition, 2);
              Serial.println(" mm");
              
              xSemaphoreGive(yAxisMutex);
              continue;
            }
          }
        } else {
          settledStartTime = 0;
        }
        
        // Compute PID - EXACT logic from original
        myPID.Compute();
        int pwmValue = abs((int)pidOutput);
        
        // Increase minimum PWM if error is large to overcome friction
        int effectiveMinPWM = MIN_PWM;
        if (abs(errorMM) > ERROR_TOLERANCE_MM * 1.5) {
          effectiveMinPWM = MIN_PWM + 30;  // Boost minimum PWM for larger errors
        }
        
        if (pwmValue > 0 && pwmValue < effectiveMinPWM && abs(errorMM) > ERROR_TOLERANCE_MM / 2) {
          pwmValue = effectiveMinPWM;
        }
        
        // Apply motor control - EXACT logic from original
        if (abs(errorMM) <= ERROR_TOLERANCE_MM / 2) {
          yMotorStop();
        } else if (pidOutput > 0) {
          yMotorCW(pwmValue);
        } else {
          yMotorCCW(pwmValue);
        }
      }
      xSemaphoreGive(yAxisMutex);
    }
    
    vTaskDelay(pdMS_TO_TICKS(CONTROL_INTERVAL_MS));
  }
}

// ===================== MOTION COORDINATION =====================
void moveToPosition(Position2D target, const char* label) {
  Serial.print("\n[Motion] Moving to: ");
  Serial.print(label);
  Serial.print(" | X: ");
  Serial.print(target.x, 2);
  Serial.print(" mm, Y: ");
  Serial.print(target.y, 2);
  Serial.println(" mm");
  
  robotState = ROBOT_MOVING;
  
  // Set target positions
  if (xSemaphoreTake(xAxisMutex, portMAX_DELAY) == pdTRUE) {
    xAxis.targetPosition = target.x;
    xAxis.atTarget = false;
    xAxis.isMoving = true;
    xSemaphoreGive(xAxisMutex);
  }
  
  if (xSemaphoreTake(yAxisMutex, portMAX_DELAY) == pdTRUE) {
    yAxis.targetPosition = target.y;
    yAxis.atTarget = false;
    yAxis.isMoving = true;
    xSemaphoreGive(yAxisMutex);
  }
  
  // Wait for both axes to reach target
  bool xDone = false;
  bool yDone = false;
  
  while (!xDone || !yDone) {
    if (xSemaphoreTake(xAxisMutex, portMAX_DELAY) == pdTRUE) {
      xDone = xAxis.atTarget;
      xSemaphoreGive(xAxisMutex);
    }
    
    if (xSemaphoreTake(yAxisMutex, portMAX_DELAY) == pdTRUE) {
      yDone = yAxis.atTarget;
      xSemaphoreGive(yAxisMutex);
    }
    
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  
  robotState = ROBOT_AT_POSITION;
  Serial.println("[Motion] Position reached");
}

void homeXAxis() {
  Serial.println("[X-Home] Starting...");
  digitalWrite(X_DIR_PIN, HIGH);
  
  uint32_t stepCount = 0;
  const uint32_t STEPS_BEFORE_YIELD = 500;  // Yield every 500 steps (more frequent)
  
  while (digitalRead(X_LIMIT_PIN) == HIGH) {
    digitalWrite(X_STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
    
    stepCount++;
    
    // Yield more frequently to prevent watchdog timeout
    if (stepCount >= STEPS_BEFORE_YIELD) {
      vTaskDelay(1);  // Delay for 1 tick (more reliable than taskYIELD)
      stepCount = 0;
    }
  }
  
  if (xSemaphoreTake(xAxisMutex, portMAX_DELAY) == pdTRUE) {
    xAxis.currentPosition = 0.0;
    xAxis.targetPosition = 0.0;
    xAxis.isHomed = true;
    xAxis.atTarget = true;
    xSemaphoreGive(xAxisMutex);
  }
  
  Serial.println("[X-Home] ✓ Complete");
  delay(500);
}

void homeYAxis() {
  Serial.println("[Y-Home] Starting...");
  
  while (!isYLimitHit()) {
    yMotorCCW(HOMING_PWM);
    delay(10);
  }
  
  yMotorStop();
  delay(HOMING_SETTLE_MS);
  
  noInterrupts();
  yEncoderCount = 0;
  interrupts();
  
  if (xSemaphoreTake(yAxisMutex, portMAX_DELAY) == pdTRUE) {
    yAxis.currentPosition = 0.0;
    yAxis.targetPosition = 0.0;
    yAxis.isHomed = true;
    yAxis.atTarget = true;
    xSemaphoreGive(yAxisMutex);
  }
  
  Serial.println("[Y-Home] Complete");
  delay(500);
}

void homeAllAxes() {
  Serial.println("\n========== HOMING ALL AXES ==========");
  robotState = ROBOT_HOMING;
  
  homeXAxis();
  homeYAxis();
  
  robotState = ROBOT_IDLE;
  Serial.println("========== HOMING COMPLETE ==========\n");
}

// ===================== SUPERVISOR TASK =====================
void supervisorTask(void* parameter) {
  Serial.println("\n[Supervisor] ✓ Started on Core " + String(xPortGetCoreID()));
  
  // Suspend all other tasks during initial homing to prevent interference
  Serial.println("[Supervisor] Suspending tasks for initial homing...");
  vTaskSuspend(xAxisTaskHandle);
  vTaskSuspend(yAxisTaskHandle);
  vTaskSuspend(commandProcessorTaskHandle);
  
  // Initial homing
  homeAllAxes();
  
  // Resume tasks after homing
  Serial.println("[Supervisor] Resuming tasks...");
  vTaskResume(xAxisTaskHandle);
  vTaskResume(yAxisTaskHandle);
  vTaskResume(commandProcessorTaskHandle);
  
  // Move to pickup position
  Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
  moveToPosition(pickupPos, "Pickup");
  
  // Mark system as ready for commands
  systemReady = true;
  Serial.println("\n╔════════════════════════════════════════════════════════╗");
  Serial.println("║          SYSTEM READY - FULLY AUTOMATED MODE          ║");
  Serial.println("║     Waiting at pickup position for ESP-NOW data       ║");
  Serial.println("╚════════════════════════════════════════════════════════╝\n");
  Serial.println("[MONITOR] Listening for part data from sender ESP...\n");
  
  // Send READY signal to sender ESP
  if (senderRegistered) {
    Serial.println("[COMM-TX] Broadcasting READY signal to sender...");
    sendStatusToSender(MSG_READY);
    Serial.println("[COMM-TX] ✓ READY signal sent\n");
  } else {
    Serial.println("[COMM-TX] Sender not registered - waiting for first message\n");
  }
  
  while (1) {
    if (xSemaphoreTake(jobMutex, portMAX_DELAY) == pdTRUE) {
      if (currentJob.active && robotState == ROBOT_AT_POSITION) {
        robotState = ROBOT_PROCESSING;
        
        switch (currentJob.phase) {
          
          case PHASE_GO_PICKUP: {
            Serial.println("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
            Serial.println("[SUPERVISOR] Processing received part...");
            vTaskDelay(pdMS_TO_TICKS(400));
            
            // Execute pick sequence at pickup position
            executePickSequence();
            
            if (currentJob.type == PART_BASE) {
              int baseSlot = findFirstEmptyBaseSlot(currentJob.color);
              if (baseSlot < 0) {
                Serial.println("[Supervisor] No empty base slot - Job cancelled");
                // Release part back to pickup
                executePlaceSequence();
                currentJob.active = false;
                Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
                xSemaphoreGive(jobMutex);
                moveToPosition(pickupPos, "Return to Pickup");
                robotState = ROBOT_AT_POSITION;
                break;
              }
              
              currentJob.slotIndex = baseSlot;
              currentJob.phase = PHASE_STORE_BASE;
              currentJob.targetPos = getBasePosition(currentJob.color, baseSlot);
              
              Serial.print("[ACTION] → Moving BASE to slot ");
              Serial.println(baseSlot);
              
              xSemaphoreGive(jobMutex);
              moveToPosition(currentJob.targetPos, "Base Storage");
              
            } else { // PART_LID
              int baseIdx = findFirstUnassembledBaseSlot(currentJob.color);
              
              if (baseIdx >= 0) {
                currentJob.slotIndex = baseIdx;
                currentJob.phase = PHASE_ASSEMBLE_FROM_INPUT;
                currentJob.targetPos = getBasePosition(currentJob.color, baseIdx);
                
                Serial.print("[ACTION] → Moving LID to assemble at base slot ");
                Serial.println(baseIdx);
                
                xSemaphoreGive(jobMutex);
                moveToPosition(currentJob.targetPos, "Assembly from Input");
                
              } else {
                int tempIdx = findFirstEmptyTempLidSlot(currentJob.color);
                if (tempIdx < 0) {
                  Serial.println("[Supervisor] No temp lid slot - Job cancelled");
                  // Release part back to pickup
                  executePlaceSequence();
                  currentJob.active = false;
                  Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
                  xSemaphoreGive(jobMutex);
                  moveToPosition(pickupPos, "Return to Pickup");
                  robotState = ROBOT_AT_POSITION;
                  break;
                }
                
                currentJob.slotIndex = tempIdx;
                currentJob.phase = PHASE_STORE_LID_TEMP;
                currentJob.targetPos = getTempPosition(currentJob.color, tempIdx);
                
                Serial.print("[ACTION] → Moving LID to TEMP slot ");
                Serial.println(tempIdx);
                
                xSemaphoreGive(jobMutex);
                moveToPosition(currentJob.targetPos, "Temp Storage");
              }
            }
          } break;
          
          case PHASE_STORE_BASE: {
            Serial.println("[ACTION] ✓ Placing BASE in storage");
            executePlaceSequence();
            vTaskDelay(pdMS_TO_TICKS(400));
            markBaseStored(currentJob.color, currentJob.slotIndex);
            
            int tempIdx = findFirstOccupiedTempLid(currentJob.color);
            if (tempIdx >= 0) {
              Serial.print("[ACTION] → Lid found in TEMP - Moving to slot ");
              Serial.println(tempIdx);
              
              currentJob.slotIndex = tempIdx;
              currentJob.phase = PHASE_FETCH_LID_FROM_TEMP;
              currentJob.targetPos = getTempPosition(currentJob.color, tempIdx);
              
              xSemaphoreGive(jobMutex);
              moveToPosition(currentJob.targetPos, "Fetch Lid from Temp");
            } else {
              Serial.println("[ACTION] No matching lid found - Returning to pickup");
              currentJob.active = false;
              xSemaphoreGive(jobMutex);
              
              // Home Y-axis before returning to pickup
              homeYAxis();
              
              Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
              moveToPosition(pickupPos, "Return to Pickup");
              robotState = ROBOT_AT_POSITION;
            }
          } break;
          
          case PHASE_STORE_LID_TEMP: {
            Serial.println("[ACTION] ✓ Placing LID in TEMP storage");
            executePlaceSequence();
            vTaskDelay(pdMS_TO_TICKS(400));
            setTempLid(currentJob.color, currentJob.slotIndex, true);
            
            Serial.println("[Supervisor] Returning to pickup");
            currentJob.active = false;
            xSemaphoreGive(jobMutex);
            
            // Home Y-axis before returning to pickup
            homeYAxis();
            
            Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
            moveToPosition(pickupPos, "Return to Pickup");
            robotState = ROBOT_AT_POSITION;
          } break;
          
          case PHASE_FETCH_LID_FROM_TEMP: {
            Serial.println("[ACTION] ✓ Picking LID from TEMP");
            executePickSequence();
            vTaskDelay(pdMS_TO_TICKS(400));
            setTempLid(currentJob.color, currentJob.slotIndex, false);
            
            int baseIdx = findFirstUnassembledBaseSlot(currentJob.color);
            if (baseIdx < 0) {
              Serial.println("[Supervisor] ERROR: No unassembled base found");
              // Place lid back to temp position
              executePlaceSequence();
              currentJob.active = false;
              Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
              xSemaphoreGive(jobMutex);
              moveToPosition(pickupPos, "Return to Pickup");
              robotState = ROBOT_AT_POSITION;
              break;
            }
            
            currentJob.slotIndex = baseIdx;
            currentJob.phase = PHASE_ASSEMBLE_TO_BASE;
            currentJob.targetPos = getBasePosition(currentJob.color, baseIdx);
            
            Serial.print("[ACTION] → Moving to assemble LID at base slot ");
            Serial.println(baseIdx);
            
            xSemaphoreGive(jobMutex);
            moveToPosition(currentJob.targetPos, "Assembly from Temp");
          } break;
          
          case PHASE_ASSEMBLE_FROM_INPUT: {
            Serial.println("\n[RESULT] ✓✓✓ ASSEMBLY COMPLETE (Direct assembly) ✓✓✓");
            executePlaceSequence();
            vTaskDelay(pdMS_TO_TICKS(500));
            markBaseAssembled(currentJob.color, currentJob.slotIndex);
            
            Serial.println("[Supervisor] Returning to pickup");
            currentJob.active = false;
            xSemaphoreGive(jobMutex);
            
            // Home Y-axis before returning to pickup
            homeYAxis();
            
            Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
            moveToPosition(pickupPos, "Return to Pickup");
            robotState = ROBOT_AT_POSITION;
          } break;
          
          case PHASE_ASSEMBLE_TO_BASE: {
            Serial.println("\n[RESULT] ✓✓✓ ASSEMBLY COMPLETE (From temp storage) ✓✓✓");
            executePlaceSequence();
            vTaskDelay(pdMS_TO_TICKS(500));
            markBaseAssembled(currentJob.color, currentJob.slotIndex);
            
            Serial.println("[Supervisor] Returning to pickup");
            currentJob.active = false;
            xSemaphoreGive(jobMutex);
            
            // Home Y-axis before returning to pickup (after assembly)
            homeYAxis();
            
            Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
            moveToPosition(pickupPos, "Return to Pickup");
            robotState = ROBOT_AT_POSITION;
          } break;
          
          default:
            Serial.println("[Supervisor] Unknown phase - Stopping");
            currentJob.active = false;
            xSemaphoreGive(jobMutex);
            robotState = ROBOT_AT_POSITION;
            break;
        }
      } else {
        xSemaphoreGive(jobMutex);
      }
    }
    
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ===================== COMMAND PROCESSOR TASK =====================
void commandProcessorTask(void* parameter) {
  Serial.println("\n[Command Processor] ✓ Started on Core " + String(xPortGetCoreID()));
  delay(100);
  
  while (1) {
    // Check command queue (populated by ESP-NOW callback)
    Command cmd;
    if (xQueueReceive(commandQueue, &cmd, portMAX_DELAY) == pdTRUE) {
      if (systemReady && (robotState == ROBOT_IDLE || robotState == ROBOT_AT_POSITION)) {
        if (xSemaphoreTake(jobMutex, portMAX_DELAY) == pdTRUE) {
          currentJob.active = true;
          currentJob.type = cmd.type;
          currentJob.color = cmd.color;
          currentJob.phase = PHASE_GO_PICKUP;
          currentJob.slotIndex = -1;
          currentJob.targetPos = {X_PICKUP, Y_PICKUP, true};
          
          xSemaphoreGive(jobMutex);
          
          Serial.print("[ACTION] Job initiated for: ");
          Serial.print(cmd.color == COLOR_WHITE ? "WHITE " : "BLACK ");
          Serial.println(cmd.type == PART_BASE ? "BASE" : "LID");
        }
      } else {
        if (!systemReady) {
          Serial.println("[QUEUE] System not ready - command will be retried");
        } else {
          Serial.println("[QUEUE] Robot busy - command queued");
        }
        xQueueSendToFront(commandQueue, &cmd, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
      }
    }
  }
}

// ===================== UTILITY FUNCTIONS =====================
void printStorageStatus() {
  Serial.println("\n========== STORAGE STATUS ==========");
  
  Serial.println("\n--- WHITE BASE SLOTS ---");
  for (int i = 0; i < 4; i++) {
    Serial.print("Slot ");
    Serial.print(i);
    Serial.print(": ");
    if (whiteBaseSlots[i].occupied) {
      Serial.print("OCCUPIED");
      if (whiteBaseSlots[i].assembled) Serial.print(" + ASSEMBLED");
    } else {
      Serial.print("EMPTY");
    }
    Serial.print(" | Pos: X=");
    Serial.print(whiteBaseSlots[i].pos.x, 1);
    Serial.print(" Y=");
    Serial.println(whiteBaseSlots[i].pos.y, 1);
  }
  
  Serial.println("\n--- BLACK BASE SLOTS ---");
  for (int i = 0; i < 4; i++) {
    Serial.print("Slot ");
    Serial.print(i);
    Serial.print(": ");
    if (blackBaseSlots[i].occupied) {
      Serial.print("OCCUPIED");
      if (blackBaseSlots[i].assembled) Serial.print(" + ASSEMBLED");
    } else {
      Serial.print("EMPTY");
    }
    Serial.print(" | Pos: X=");
    Serial.print(blackBaseSlots[i].pos.x, 1);
    Serial.print(" Y=");
    Serial.println(blackBaseSlots[i].pos.y, 1);
  }
  
  Serial.println("\n--- WHITE TEMP LIDS ---");
  for (int i = 0; i < 4; i++) {
    Serial.print("Slot ");
    Serial.print(i);
    Serial.print(": ");
    Serial.print(whiteTempLidSlots[i].occupied ? "OCCUPIED" : "EMPTY");
    Serial.print(" | Pos: X=");
    Serial.print(whiteTempLidSlots[i].pos.x, 1);
    Serial.print(" Y=");
    Serial.println(whiteTempLidSlots[i].pos.y, 1);
  }
  
  Serial.println("\n--- BLACK TEMP LIDS ---");
  for (int i = 0; i < 4; i++) {
    Serial.print("Slot ");
    Serial.print(i);
    Serial.print(": ");
    Serial.print(blackTempLidSlots[i].occupied ? "OCCUPIED" : "EMPTY");
    Serial.print(" | Pos: X=");
    Serial.print(blackTempLidSlots[i].pos.x, 1);
    Serial.print(" Y=");
    Serial.println(blackTempLidSlots[i].pos.y, 1);
  }
  
  Serial.print("\nRobot State: ");
  switch(robotState) {
    case ROBOT_IDLE: Serial.println("IDLE"); break;
    case ROBOT_HOMING: Serial.println("HOMING"); break;
    case ROBOT_MOVING: Serial.println("MOVING"); break;
    case ROBOT_AT_POSITION: Serial.println("AT POSITION"); break;
    case ROBOT_PROCESSING: Serial.println("PROCESSING"); break;
  }
  
  Serial.print("Position: X=");
  Serial.print(xAxis.currentPosition, 2);
  Serial.print(" mm, Y=");
  Serial.print(yAxis.currentPosition, 2);
  Serial.println(" mm");
  
  Serial.println("====================================\n");
}

void resetStorage() {
  for (int i = 0; i < 4; i++) {
    whiteBaseSlots[i].occupied = false;
    whiteBaseSlots[i].assembled = false;
    whiteBaseSlots[i].pos = getBasePosition(COLOR_WHITE, i);
    
    blackBaseSlots[i].occupied = false;
    blackBaseSlots[i].assembled = false;
    blackBaseSlots[i].pos = getBasePosition(COLOR_BLACK, i);
    
    whiteTempLidSlots[i].occupied = false;
    whiteTempLidSlots[i].pos = getTempPosition(COLOR_WHITE, i);
    
    blackTempLidSlots[i].occupied = false;
    blackTempLidSlots[i].pos = getTempPosition(COLOR_BLACK, i);
  }
}

// ===================== ESP-NOW FUNCTIONS =====================
// Send status message to sender
void sendStatusToSender(uint8_t msgType, uint8_t data) {
  if (!senderRegistered) {
    Serial.println("[COMM-TX] Cannot send - sender not registered");
    return;
  }
  
  status_message msg;
  msg.messageType = msgType;
  msg.data = data;
  
  esp_err_t result = esp_now_send(senderMacAddress, (uint8_t*)&msg, sizeof(msg));
  
  if (result == ESP_OK) {
    const char* msgName[] = {"READY", "ACK", "BUSY", "ERROR"};
    Serial.print("[COMM-TX] Sent status: ");
    if (msgType <= 3) Serial.println(msgName[msgType]);
    else Serial.println(msgType);
  } else {
    Serial.println("[COMM-TX] ✗ Failed to send status");
  }
}

// ===================== ESP-NOW CALLBACK =====================
// Called automatically when data is received from sender ESP
void OnDataRecv(const esp_now_recv_info *recv_info, const uint8_t *incomingData, int len) {
  Serial.println("\n╔════════════════════════════════════════════════════════╗");
  Serial.println("║              ESP-NOW DATA RECEIVED                    ║");
  Serial.println("╚════════════════════════════════════════════════════════╝");
  
  // Auto-register sender on first message if not already registered
  if (!senderRegistered) {
    memcpy(senderMacAddress, recv_info->src_addr, 6);
    
    // Add sender as peer
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, senderMacAddress, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    
    if (esp_now_add_peer(&peerInfo) == ESP_OK) {
      Serial.print("[COMM] ✓ Sender auto-registered: ");
      for (int i = 0; i < 6; i++) {
        Serial.printf("%02X", senderMacAddress[i]);
        if (i < 5) Serial.print(":");
      }
      Serial.println();
      senderRegistered = true;
    } else {
      Serial.println("[COMM] ✗ Failed to register sender");
    }
  }
  
  // CHECK IF SYSTEM IS READY (homing complete and at pickup position)
  if (!systemReady) {
    Serial.println("[COMM-RX] ✗ REJECTED: System not ready (homing in progress)");
    Serial.println("[COMM-RX] Robot must complete homing before accepting data");
    Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    sendStatusToSender(MSG_BUSY);
    return;
  }
  
  // Show reception details
  Serial.print("[COMM] Bytes received: ");
  Serial.print(len);
  Serial.print(" (Expected: ");
  Serial.print(sizeof(espnow_message));
  Serial.println(" bytes)");
  
  // Show raw data in hex
  Serial.print("[COMM] Raw data (HEX): ");
  for (int i = 0; i < len && i < 20; i++) {
    if (incomingData[i] < 0x10) Serial.print("0");
    Serial.print(incomingData[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
  
  // Validate message size
  if (len != sizeof(espnow_message)) {
    Serial.println("[COMM] ✗ REJECTED: Invalid message size");
    Serial.println("[COMM] Check sender's espnow_message structure!");
    Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    return;
  }
  
  espnow_message receivedMsg;
  memcpy(&receivedMsg, incomingData, sizeof(receivedMsg));
  
  // Show decoded values
  Serial.print("[COMM] Decoded - Part Type: ");
  Serial.print(receivedMsg.partType);
  Serial.print(" (0=BASE, 1=LID), Color: ");
  Serial.print(receivedMsg.partColor);
  Serial.println(" (0=WHITE, 1=BLACK)");
  
  // Validate data ranges
  if (receivedMsg.partType > 1 || receivedMsg.partColor > 1) {
    Serial.println("[COMM] ✗ REJECTED: Invalid data values (out of range)");
    Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    return;
  }
  
  // Convert ESP-NOW message to Command structure
  Command cmd;
  cmd.type = (receivedMsg.partType == 0) ? PART_BASE : PART_LID;
  cmd.color = (receivedMsg.partColor == 0) ? COLOR_WHITE : COLOR_BLACK;
  
  // Log received part details
  Serial.print("[COMM] ✓ ACCEPTED: ");
  Serial.print(cmd.color == COLOR_WHITE ? "WHITE " : "BLACK ");
  Serial.println(cmd.type == PART_BASE ? "BASE" : "LID");
  
  // Add to command queue automatically
  if (xQueueSend(commandQueue, &cmd, 0) == pdTRUE) {
    Serial.println("[COMM-RX] ✓ Command queued for processing");
    sendStatusToSender(MSG_ACK);  // Send acknowledgment
  } else {
    Serial.println("[COMM-RX] ✗ Queue full - command DROPPED!");
    sendStatusToSender(MSG_BUSY);  // Send busy signal
  }
  
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n╔═════════════════════════════════════════════════╗");
  Serial.println("║  CARTESIAN ROBOT - RTOS SORTING & ASSEMBLY    ║");
  Serial.println("║  X-Axis: Stepper | Y-Axis: DC Motor + PID     ║");
  Serial.println("║  ESP-NOW: Automated Part Detection            ║");
  Serial.println("╚═════════════════════════════════════════════════╝\n");
  
  // ========== ESP-NOW INITIALIZATION ==========
  Serial.println("Initializing ESP-NOW...");
  
  // Set device as WiFi Station
  WiFi.mode(WIFI_STA);
  
  // Print MAC address for reference
  Serial.print("Receiver MAC Address: ");
  Serial.println(WiFi.macAddress());
  
  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("✗ ERROR: ESP-NOW init failed!");
    Serial.println("System will continue with manual input only...");
  } else {
    Serial.println("✓ ESP-NOW initialized successfully");
    
    // Register receive callback
    esp_now_register_recv_cb(OnDataRecv);
    Serial.println("✓ ESP-NOW receive callback registered");
    
    // Add sender ESP as peer (MAC: 14:33:5C:31:73:C4)
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, senderMacAddress, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    
    if (esp_now_add_peer(&peerInfo) == ESP_OK) {
      Serial.print("✓ Sender ESP registered: ");
      for (int i = 0; i < 6; i++) {
        Serial.printf("%02X", senderMacAddress[i]);
        if (i < 5) Serial.print(":");
      }
      Serial.println();
      senderRegistered = true;
      Serial.println("Ready to send READY signal after homing...\n");
    } else {
      Serial.println("✗ Failed to register sender peer");
      Serial.println("Will auto-register on first message...\n");
    }
  }
  
  // Pin setup - X-Axis
  pinMode(X_STEP_PIN, OUTPUT);
  pinMode(X_DIR_PIN, OUTPUT);
  pinMode(X_LIMIT_PIN, INPUT_PULLUP);
  
  // Pin setup - Pneumatic Relays
  pinMode(RELAY_SUCTION, OUTPUT);
  pinMode(RELAY_FORWARD, OUTPUT);
  pinMode(RELAY_BACKWARD, OUTPUT);
  digitalWrite(RELAY_SUCTION, HIGH);  // All relays OFF initially (Active LOW)
  digitalWrite(RELAY_FORWARD, HIGH);
  digitalWrite(RELAY_BACKWARD, HIGH);
  Serial.println("✓ Pneumatic relays initialized (all OFF)");
  
  // Pin setup - Y-Axis
  pinMode(Y_DIR1_PIN, OUTPUT);
  pinMode(Y_DIR2_PIN, OUTPUT);
  digitalWrite(Y_DIR1_PIN, LOW);
  digitalWrite(Y_DIR2_PIN, LOW);
  
  ledcAttach(Y_PWM_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcWrite(Y_PWM_PIN, 0);
  
  pinMode(Y_ENC_A, INPUT_PULLUP);
  pinMode(Y_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(Y_ENC_A), yEncoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Y_ENC_B), yEncoderISR_B, CHANGE);
  
  pinMode(Y_LIMIT_PIN, INPUT_PULLUP);
  
  // PID setup
  myPID.SetOutputLimits(-MAX_PWM, MAX_PWM);
  myPID.SetSampleTime(CONTROL_INTERVAL_MS);
  myPID.SetMode(AUTOMATIC);
  
  // Initialize distance sensor
  if (initDistanceSensor()) {
    Serial.println("✓ Distance sensor ready for pick/place operations");
  } else {
    Serial.println("⚠ Warning: Distance sensor failed - pneumatics will use time delays");
  }
  
  // Initialize storage
  resetStorage();
  
  // Create RTOS objects
  xAxisMutex = xSemaphoreCreateMutex();
  yAxisMutex = xSemaphoreCreateMutex();
  jobMutex = xSemaphoreCreateMutex();
  commandQueue = xQueueCreate(10, sizeof(Command));
  
  if (xAxisMutex == NULL || yAxisMutex == NULL || jobMutex == NULL || commandQueue == NULL) {
    Serial.println("ERROR: Failed to create RTOS objects!");
    while (1) { delay(1000); }
  }
  
  Serial.println("✓ RTOS objects created");
  Serial.println("\nCreating tasks...");
  
  // Create tasks with reduced stack sizes to prevent memory errors
  Serial.print("Creating X-Axis task on Core 0... ");
  xTaskCreatePinnedToCore(
    xAxisTask,
    "X-Axis Control",
    2048,
    NULL,
    2,
    &xAxisTaskHandle,
    0  // Core 0
  );
  Serial.println("Done");
  
  Serial.print("Creating Y-Axis task on Core 1... ");
  xTaskCreatePinnedToCore(
    yAxisTask,
    "Y-Axis Control",
    2048,
    NULL,
    2,
    &yAxisTaskHandle,
    1  // Core 1 - Dedicated for continuous PID control
  );
  Serial.println("Done");
  
  Serial.print("Creating Supervisor task on Core 0... ");
  xTaskCreatePinnedToCore(
    supervisorTask,
    "Supervisor",
    4096,
    NULL,
    3,
    &supervisorTaskHandle,
    0  // Core 0
  );
  Serial.println("Done");
  
  Serial.print("Creating Command Processor task on Core 0... ");
  xTaskCreatePinnedToCore(
    commandProcessorTask,
    "Command Processor",
    2048,
    NULL,
    1,
    &commandProcessorTaskHandle,
    0  // Core 0
  );
  Serial.println("Done");
  
  Serial.println("\n✓ All 4 tasks created successfully!");
  Serial.println("\nSystem initializing...\n");
}

// ===================== LOOP =====================
void loop() {
  // Empty - all work done by RTOS tasks
  vTaskDelay(pdMS_TO_TICKS(1000));
}
