// =====================================================================
// CARTESIAN ROBOT - RTOS-BASED SORTING & ASSEMBLY SYSTEM
// X-Axis: Stepper Motor | Y-Axis: DC Motor with PID Control
// FreeRTOS task-based coordination for multi-axis motion
// =====================================================================

#include <Arduino.h>
#include <PID_v1.h>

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

// ===================== POSITION MATRICES =====================
// X-axis positions (measured from X home)
const float X_PICKUP = 355.71;
const float X_BLACK_SLOTS[4] = {232.795, 167.795, 232.795, 167.795};  // pickup - offsets
const float X_WHITE_SLOTS[4] = {232.795, 167.795, 232.795, 167.795};
const float X_BLACK_TEMP[4]  = {72.67, 72.67, 12.67, 12.67};
const float X_WHITE_TEMP[4]  = {72.67, 72.67, 12.67, 12.67};

// Y-axis positions (measured from Y home)
const float Y_PICKUP = 148.5;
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
TaskHandle_t inputTaskHandle = NULL;

SemaphoreHandle_t xAxisMutex;
SemaphoreHandle_t yAxisMutex;
SemaphoreHandle_t jobMutex;
QueueHandle_t commandQueue;

// Command structure for queue
struct Command {
  PartType type;
  PartColor color;
};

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
  if (c == COLOR_WHITE) {
    return {X_WHITE_SLOTS[idx], Y_WHITE_SLOTS[idx], true};
  } else {
    return {X_BLACK_SLOTS[idx], Y_BLACK_SLOTS[idx], true};
  }
}

Position2D getTempPosition(PartColor c, int idx) {
  if (c == COLOR_WHITE) {
    return {X_WHITE_TEMP[idx], Y_WHITE_TEMP[idx], true};
  } else {
    return {X_BLACK_TEMP[idx], Y_BLACK_TEMP[idx], true};
  }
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
  
  while (digitalRead(X_LIMIT_PIN) == HIGH) {
    digitalWrite(X_STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
  
  if (xSemaphoreTake(xAxisMutex, portMAX_DELAY) == pdTRUE) {
    xAxis.currentPosition = 0.0;
    xAxis.targetPosition = 0.0;
    xAxis.isHomed = true;
    xAxis.atTarget = true;
    xSemaphoreGive(xAxisMutex);
  }
  
  Serial.println("[X-Home] Complete");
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
  vTaskSuspend(inputTaskHandle);
  
  // Initial homing
  homeAllAxes();
  
  // Resume tasks after homing
  Serial.println("[Supervisor] Resuming tasks...");
  vTaskResume(xAxisTaskHandle);
  vTaskResume(yAxisTaskHandle);
  vTaskResume(inputTaskHandle);
  
  // Move to pickup position
  Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
  moveToPosition(pickupPos, "Pickup");
  
  // Mark system as ready for commands
  systemReady = true;
  Serial.println("\n✓✓✓ SYSTEM READY - Waiting at pickup position ✓✓✓");
  Serial.println("You can now enter commands: 'white base', 'black base', 'white lid', 'black lid'\n");
  
  while (1) {
    if (xSemaphoreTake(jobMutex, portMAX_DELAY) == pdTRUE) {
      if (currentJob.active && robotState == ROBOT_AT_POSITION) {
        robotState = ROBOT_PROCESSING;
        
        switch (currentJob.phase) {
          
          case PHASE_GO_PICKUP: {
            Serial.println("\n[Supervisor] At Pickup - Waiting for part");
            vTaskDelay(pdMS_TO_TICKS(400));
            
            if (currentJob.type == PART_BASE) {
              int baseSlot = findFirstEmptyBaseSlot(currentJob.color);
              if (baseSlot < 0) {
                Serial.println("[Supervisor] No empty base slot - Job cancelled");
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
              
              Serial.print("[Supervisor] Storing BASE at slot ");
              Serial.println(baseSlot);
              
              xSemaphoreGive(jobMutex);
              moveToPosition(currentJob.targetPos, "Base Storage");
              
            } else { // PART_LID
              int baseIdx = findFirstUnassembledBaseSlot(currentJob.color);
              
              if (baseIdx >= 0) {
                currentJob.slotIndex = baseIdx;
                currentJob.phase = PHASE_ASSEMBLE_FROM_INPUT;
                currentJob.targetPos = getBasePosition(currentJob.color, baseIdx);
                
                Serial.print("[Supervisor] Assembling LID from INPUT to base slot ");
                Serial.println(baseIdx);
                
                xSemaphoreGive(jobMutex);
                moveToPosition(currentJob.targetPos, "Assembly from Input");
                
              } else {
                int tempIdx = findFirstEmptyTempLidSlot(currentJob.color);
                if (tempIdx < 0) {
                  Serial.println("[Supervisor] No temp lid slot - Job cancelled");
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
                
                Serial.print("[Supervisor] Storing LID in TEMP slot ");
                Serial.println(tempIdx);
                
                xSemaphoreGive(jobMutex);
                moveToPosition(currentJob.targetPos, "Temp Storage");
              }
            }
          } break;
          
          case PHASE_STORE_BASE: {
            Serial.println("[Supervisor] BASE placed");
            vTaskDelay(pdMS_TO_TICKS(400));
            markBaseStored(currentJob.color, currentJob.slotIndex);
            
            int tempIdx = findFirstOccupiedTempLid(currentJob.color);
            if (tempIdx >= 0) {
              Serial.print("[Supervisor] Lid found in TEMP - Fetching from slot ");
              Serial.println(tempIdx);
              
              currentJob.slotIndex = tempIdx;
              currentJob.phase = PHASE_FETCH_LID_FROM_TEMP;
              currentJob.targetPos = getTempPosition(currentJob.color, tempIdx);
              
              xSemaphoreGive(jobMutex);
              moveToPosition(currentJob.targetPos, "Fetch Lid from Temp");
            } else {
              Serial.println("[Supervisor] No matching lid - Returning to pickup");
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
            Serial.println("[Supervisor] LID placed in TEMP");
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
            Serial.println("[Supervisor] Fetched LID from TEMP");
            vTaskDelay(pdMS_TO_TICKS(400));
            setTempLid(currentJob.color, currentJob.slotIndex, false);
            
            int baseIdx = findFirstUnassembledBaseSlot(currentJob.color);
            if (baseIdx < 0) {
              Serial.println("[Supervisor] ERROR: No unassembled base found");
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
            
            Serial.print("[Supervisor] Assembling to base slot ");
            Serial.println(baseIdx);
            
            xSemaphoreGive(jobMutex);
            moveToPosition(currentJob.targetPos, "Assembly from Temp");
          } break;
          
          case PHASE_ASSEMBLE_FROM_INPUT: {
            Serial.println("[Supervisor] ✓ BASE ASSEMBLED (from Input)");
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
            Serial.println("[Supervisor] ✓ BASE ASSEMBLED (from Temp)");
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

// ===================== INPUT TASK =====================
void inputTask(void* parameter) {
  Serial.println("\n[Input] ✓ Started on Core " + String(xPortGetCoreID()));
  delay(100);
  
  while (1) {
    if (Serial.available() > 0) {
      Command cmd;
      String input = Serial.readStringUntil('\n');
      input.trim();
      input.toLowerCase();
      
      if (input == "white base") {
        cmd.type = PART_BASE;
        cmd.color = COLOR_WHITE;
        xQueueSend(commandQueue, &cmd, portMAX_DELAY);
        Serial.println("\n>>> Command: WHITE BASE");
      }
      else if (input == "black base") {
        cmd.type = PART_BASE;
        cmd.color = COLOR_BLACK;
        xQueueSend(commandQueue, &cmd, portMAX_DELAY);
        Serial.println("\n>>> Command: BLACK BASE");
      }
      else if (input == "white lid") {
        cmd.type = PART_LID;
        cmd.color = COLOR_WHITE;
        xQueueSend(commandQueue, &cmd, portMAX_DELAY);
        Serial.println("\n>>> Command: WHITE LID");
      }
      else if (input == "black lid") {
        cmd.type = PART_LID;
        cmd.color = COLOR_BLACK;
        xQueueSend(commandQueue, &cmd, portMAX_DELAY);
        Serial.println("\n>>> Command: BLACK LID");
      }
      else if (input == "home") {
        Serial.println("\n>>> Command: HOMING");
        systemReady = false;
        homeAllAxes();
        Position2D pickupPos = {X_PICKUP, Y_PICKUP, true};
        moveToPosition(pickupPos, "Pickup");
        systemReady = true;
        Serial.println("\n✓✓✓ SYSTEM READY ✓✓✓\n");
      }
      else if (input == "status") {
        printStorageStatus();
      }
      else if (input == "reset") {
        resetStorage();
        Serial.println(">>> Storage RESET");
      }
      else if (input == "help") {
        printMenu();
      }
      else if (input.length() > 0) {
        Serial.print("Unknown command: ");
        Serial.println(input);
        printMenu();
      }
    }
    
    // Check command queue
    Command cmd;
    if (xQueueReceive(commandQueue, &cmd, 0) == pdTRUE) {
      if (systemReady && (robotState == ROBOT_IDLE || robotState == ROBOT_AT_POSITION)) {
        if (xSemaphoreTake(jobMutex, portMAX_DELAY) == pdTRUE) {
          currentJob.active = true;
          currentJob.type = cmd.type;
          currentJob.color = cmd.color;
          currentJob.phase = PHASE_GO_PICKUP;
          currentJob.slotIndex = -1;
          currentJob.targetPos = {X_PICKUP, Y_PICKUP, true};
          
          xSemaphoreGive(jobMutex);
          
          Serial.println("[Input] Job initiated");
        }
      } else {
        if (!systemReady) {
          Serial.println("[Input] System not ready - please wait for homing to complete");
        } else {
          Serial.println("[Input] Robot busy - command queued");
        }
        xQueueSendToFront(commandQueue, &cmd, 0);
      }
    }
    
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ===================== UTILITY FUNCTIONS =====================
void printMenu() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║   CARTESIAN ROBOT - COMMAND MENU     ║");
  Serial.println("╠════════════════════════════════════════╣");
  Serial.println("║  Commands (type exactly):             ║");
  Serial.println("║  'white base'  - Process white base   ║");
  Serial.println("║  'black base'  - Process black base   ║");
  Serial.println("║  'white lid'   - Process white lid    ║");
  Serial.println("║  'black lid'   - Process black lid    ║");
  Serial.println("║  'home'        - Home all axes        ║");
  Serial.println("║  'status'      - Show storage state   ║");
  Serial.println("║  'reset'       - Clear all storage    ║");
  Serial.println("║  'help'        - Show this menu       ║");
  Serial.println("╚════════════════════════════════════════╝\n");
}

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
    whiteBaseSlots[i].pos = {X_WHITE_SLOTS[i], Y_WHITE_SLOTS[i], true};
    
    blackBaseSlots[i].occupied = false;
    blackBaseSlots[i].assembled = false;
    blackBaseSlots[i].pos = {X_BLACK_SLOTS[i], Y_BLACK_SLOTS[i], true};
    
    whiteTempLidSlots[i].occupied = false;
    whiteTempLidSlots[i].pos = {X_WHITE_TEMP[i], Y_WHITE_TEMP[i], true};
    
    blackTempLidSlots[i].occupied = false;
    blackTempLidSlots[i].pos = {X_BLACK_TEMP[i], Y_BLACK_TEMP[i], true};
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n╔═════════════════════════════════════════════════╗");
  Serial.println("║  CARTESIAN ROBOT - RTOS SORTING & ASSEMBLY    ║");
  Serial.println("║  X-Axis: Stepper | Y-Axis: DC Motor + PID     ║");
  Serial.println("╚═════════════════════════════════════════════════╝\n");
  
  // Pin setup - X-Axis
  pinMode(X_STEP_PIN, OUTPUT);
  pinMode(X_DIR_PIN, OUTPUT);
  pinMode(X_LIMIT_PIN, INPUT_PULLUP);
  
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
  
  Serial.print("Creating Input task on Core 0... ");
  xTaskCreatePinnedToCore(
    inputTask,
    "Input Handler",
    2048,
    NULL,
    1,
    &inputTaskHandle,
    0  // Core 0
  );
  Serial.println("Done");
  
  Serial.println("\n✓ All 4 tasks created successfully!");
  Serial.println("\nSystem ready!\n");
  
  printMenu();
}

// ===================== LOOP =====================
void loop() {
  // Empty - all work done by RTOS tasks
  vTaskDelay(pdMS_TO_TICKS(1000));
}
