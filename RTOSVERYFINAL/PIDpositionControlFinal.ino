// =====================================================================
// P Position Control + Storage/Assembly Supervisor - ESP32 (Single Axis)
// Flow: auto-home -> pickup (148.5) -> storage/assembly -> auto-home
// Added delays + clear Serial tracing; keeps your P-only PID intact
// =====================================================================

#include <PID_v1.h>

// ===================== PIN DEFINITIONS =====================
const int PWM_PIN   = 25;
const int DIR1_PIN  = 23;
const int DIR2_PIN  = 4;
const int ENC_A     = 32;
const int ENC_B     = 33;
const int LIMIT_PIN = 16;   // Active LOW

// ===================== PWM CONFIGURATION =====================
const int PWM_FREQ = 20000;      // 20 kHz
const int PWM_RESOLUTION = 8;    // 8-bit
const int MAX_PWM = 191;         // ~75% duty
const int MIN_PWM = 40;

// ===================== ENCODER CONFIGURATION =====================
const float PULSES_PER_MM = 52.3898;
const float MM_PER_PULSE  = 1.0 / PULSES_PER_MM;

// ===================== P-ONLY PID GAINS =====================
double Kp = 50.0, Ki = 0.0, Kd = 0.0;
double pidInput = 0.0, pidOutput = 0.0, pidSetpoint = 0.0;
PID myPID(&pidInput, &pidOutput, &pidSetpoint, Kp, Ki, Kd, DIRECT);

// ===================== CONTROL PARAMETERS =====================
const float ERROR_TOLERANCE_MM = 1.0;
const unsigned long CONTROL_INTERVAL_MS = 10;
const unsigned long SETTLING_TIME_MS    = 500;

// ===================== HOMING PARAMETERS =====================
const int HOMING_PWM = 180;
const unsigned long HOMING_SETTLE_MS = 1000;

// ===================== TRACE DELAYS =====================
const unsigned long DELAY_AFTER_HOME_MS   = 500;
const unsigned long DELAY_AT_PICKUP_MS    = 400;
const unsigned long DELAY_AT_STORAGE_MS   = 400;
const unsigned long DELAY_AT_ASSEMBLY_MS  = 500;

// ===================== GLOBALS =====================
volatile long encoderCount = 0;
unsigned long lastControlTime = 0;
float currentPositionMM = 0.0, errorMM = 0.0;
float velocity = 0.0, lastPositionMM = 0.0;
bool isSettled = false, isHomed = false;
unsigned long settledStartTime = 0;

enum SystemState { STATE_IDLE, STATE_HOMING, STATE_HOMING_SETTLE, STATE_MOVING_TO_TARGET, STATE_AT_TARGET };
SystemState currentState = STATE_IDLE;

// ===================== SUPERVISORY LOGIC =====================
// All positions measured from HOME = 0 mm
const float PICKUP_POS = 148.5;

const float BLACK_BASE_POS[4] = {73.0, 123.0, 73.0, 123.0};
const float WHITE_BASE_POS[4] = {191, 256, 191, 256};

const float BLACK_TEMP_POS[4] = {88.0, 150.0, 210.0, 272.5};
const float WHITE_TEMP_POS[4] = {67.0, 110.0, 174.0, 235.0};

struct BaseSlot { bool occupied=false; bool assembled=false; float posMM=0.0; };
struct LidSlot  { bool occupied=false; float posMM=0.0; };

BaseSlot whiteBaseSlots[4], blackBaseSlots[4];
LidSlot  whiteTempLidSlots[4], blackTempLidSlots[4];

enum PartType  { PART_BASE, PART_LID };
enum PartColor { COLOR_WHITE, COLOR_BLACK };
enum JobPhase  { PHASE_NONE, PHASE_GO_PICKUP, PHASE_STORE_BASE, PHASE_STORE_LID_TEMP, PHASE_ASSEMBLE_FROM_INPUT, PHASE_FETCH_LID_FROM_TEMP, PHASE_ASSEMBLE_TO_BASE };

struct Job {
  bool active=false;
  PartType type;
  PartColor color;
  JobPhase phase=PHASE_NONE;
  int slotIndex=-1;     // base or temp slot index depending on phase
  float targetMM=0.0;   // current move target
} job;

// ===================== ENCODER ISR (4x quadrature) =====================
void IRAM_ATTR encoderISR_A(){ int a=digitalRead(ENC_A), b=digitalRead(ENC_B); if(a==b) encoderCount--; else encoderCount++; }
void IRAM_ATTR encoderISR_B(){ int a=digitalRead(ENC_A), b=digitalRead(ENC_B); if(a==b) encoderCount++; else encoderCount--; }

// ===================== MOTOR CONTROL =====================
void motorClockwise(int v){ digitalWrite(DIR1_PIN,LOW);  digitalWrite(DIR2_PIN,HIGH); ledcWrite(PWM_PIN,constrain(v,0,MAX_PWM)); }
void motorCounterClockwise(int v){ digitalWrite(DIR1_PIN,HIGH); digitalWrite(DIR2_PIN,LOW);  ledcWrite(PWM_PIN,constrain(v,0,MAX_PWM)); }
void motorStop(){ digitalWrite(DIR1_PIN,LOW); digitalWrite(DIR2_PIN,LOW); ledcWrite(PWM_PIN,0); }

// ===================== LIMIT SWITCH (debounced) =====================
const int DEBOUNCE_SAMPLES = 5;
const unsigned long DEBOUNCE_DELAY = 2;
bool isLimitSwitchHit(){
  int lowCount=0;
  for(int i=0;i<DEBOUNCE_SAMPLES;i++){ if(digitalRead(LIMIT_PIN)==LOW) lowCount++; delay(DEBOUNCE_DELAY); }
  return (lowCount==DEBOUNCE_SAMPLES);
}

// ===================== PID UTILITIES =====================
void setupPID(){ myPID.SetOutputLimits(-MAX_PWM,MAX_PWM); myPID.SetSampleTime(CONTROL_INTERVAL_MS); myPID.SetMode(AUTOMATIC); }
void resetPID(){ myPID.SetMode(MANUAL); pidOutput=0; myPID.SetMode(AUTOMATIC); velocity=0.0; lastPositionMM=0.0; }
void updatePIDTunings(){ myPID.SetTunings(Kp,Ki,Kd); }

// ===================== HOMING =====================
void startHoming(){ Serial.println("\n>>> START HOMING"); currentState=STATE_HOMING; isHomed=false; }
void performHoming(){
  static unsigned long settleStart=0;
  if(currentState==STATE_HOMING){
    if(isLimitSwitchHit()){ motorStop(); settleStart=millis(); currentState=STATE_HOMING_SETTLE; }
    else motorCounterClockwise(HOMING_PWM);
  } else if(currentState==STATE_HOMING_SETTLE){
    if(millis()-settleStart>=HOMING_SETTLE_MS){
      noInterrupts(); encoderCount=0; interrupts();
      motorStop(); isHomed=true; currentState=STATE_IDLE;
      Serial.println("HOMING COMPLETE (encoder=0)");
      delay(DELAY_AFTER_HOME_MS);
    }
  }
}

// ===================== MOTION (closed-loop P control) =====================
void moveTo(float mm){
  if(!isHomed){ startHoming(); return; }
  pidSetpoint=mm;
  Serial.print(">>> MoveTo "); Serial.print(mm,1); Serial.println(" mm");
  currentState=STATE_MOVING_TO_TARGET;
  resetPID(); isSettled=false; settledStartTime=0; lastControlTime=millis();
}

void positionControl(){
  unsigned long now=millis(); float dt=(now-lastControlTime)/1000.0; if(dt<=0) dt=0.01; lastControlTime=now;
  noInterrupts(); long pulses=encoderCount; interrupts(); currentPositionMM=pulses*MM_PER_PULSE;
  pidInput=currentPositionMM; errorMM=pidSetpoint-pidInput;
  velocity=(currentPositionMM-lastPositionMM)/dt; lastPositionMM=currentPositionMM;

  if(abs(errorMM)<=ERROR_TOLERANCE_MM){
    if(!isSettled){
      if(settledStartTime==0) settledStartTime=now;
      else if(now-settledStartTime>=SETTLING_TIME_MS){
        isSettled=true; currentState=STATE_AT_TARGET; motorStop();
        onMoveSettled(); return;
      }
    }
  } else settledStartTime=0;

  myPID.Compute();
  int pwmValue=abs((int)pidOutput);
  if(pwmValue>0 && pwmValue<MIN_PWM && abs(errorMM)>ERROR_TOLERANCE_MM/2) pwmValue=MIN_PWM;

  if(abs(errorMM)<=ERROR_TOLERANCE_MM/2) motorStop();
  else if(pidOutput>0) motorClockwise(pwmValue);
  else motorCounterClockwise(pwmValue);
}

// ===================== STORAGE HELPERS =====================
int findFirstEmptyBaseSlot(PartColor c){ BaseSlot* arr=(c==COLOR_WHITE)?whiteBaseSlots:blackBaseSlots; for(int i=0;i<4;i++) if(!arr[i].occupied) return i; return -1; }
int findFirstUnassembledBaseSlot(PartColor c){ BaseSlot* arr=(c==COLOR_WHITE)?whiteBaseSlots:blackBaseSlots; for(int i=0;i<4;i++) if(arr[i].occupied && !arr[i].assembled) return i; return -1; }
int findFirstEmptyTempLidSlot(PartColor c){ LidSlot* arr=(c==COLOR_WHITE)?whiteTempLidSlots:blackTempLidSlots; for(int i=0;i<4;i++) if(!arr[i].occupied) return i; return -1; }
int findFirstOccupiedTempLid(PartColor c){ LidSlot* arr=(c==COLOR_WHITE)?whiteTempLidSlots:blackTempLidSlots; for(int i=0;i<4;i++) if(arr[i].occupied) return i; return -1; }

void markBaseStored(PartColor c,int idx){ BaseSlot* arr=(c==COLOR_WHITE)?whiteBaseSlots:blackBaseSlots; arr[idx].occupied=true; arr[idx].assembled=false; }
void markBaseAssembled(PartColor c,int idx){ BaseSlot* arr=(c==COLOR_WHITE)?whiteBaseSlots:blackBaseSlots; arr[idx].assembled=true; }
void setTempLid(PartColor c,int idx,bool occ){ LidSlot* arr=(c==COLOR_WHITE)?whiteTempLidSlots:blackTempLidSlots; arr[idx].occupied=occ; }

// ===================== JOB FLOW =====================
void startJob(PartType t, PartColor c){
  job = {};
  job.active = true;
  job.type   = t;
  job.color  = c;
  job.phase  = PHASE_GO_PICKUP;
  job.targetMM = PICKUP_POS;

  Serial.println("\n=== JOB START ===");
  Serial.print("Part: "); Serial.print(t==PART_BASE?"BASE":"LID");
  Serial.print(" | Color: "); Serial.println(c==COLOR_WHITE?"WHITE":"BLACK");

  if(!isHomed) startHoming(); else moveTo(PICKUP_POS);
}

void onMoveSettled(){
  if(!job.active){ currentState=STATE_IDLE; return; }

  switch(job.phase){

    case PHASE_GO_PICKUP: {
      Serial.println("[Pickup] Arrived at 148.5 mm");
      delay(DELAY_AT_PICKUP_MS);

      if(job.type==PART_BASE){
        int baseSlot = findFirstEmptyBaseSlot(job.color);
        if(baseSlot<0){ Serial.println("No empty base slot. Homing."); startHoming(); job.active=false; return; }
        job.slotIndex = baseSlot;
        job.phase     = PHASE_STORE_BASE;
        job.targetMM  = (job.color==COLOR_WHITE)? WHITE_BASE_POS[baseSlot] : BLACK_BASE_POS[baseSlot];
        Serial.print("[Decision] Store BASE at slot "); Serial.print(baseSlot);
        Serial.print(" ("); Serial.print(job.targetMM,1); Serial.println(" mm)");
        moveTo(job.targetMM);
      } else { // PART_LID
        int baseIdx = findFirstUnassembledBaseSlot(job.color);
        if(baseIdx>=0){
          job.slotIndex = baseIdx;
          job.phase     = PHASE_ASSEMBLE_FROM_INPUT;
          job.targetMM  = (job.color==COLOR_WHITE)? WHITE_BASE_POS[baseIdx] : BLACK_BASE_POS[baseIdx];
          Serial.print("[Decision] Assemble LID from INPUT onto base slot "); Serial.print(baseIdx);
          Serial.print(" ("); Serial.print(job.targetMM,1); Serial.println(" mm)");
          moveTo(job.targetMM);
        } else {
          int tempIdx = findFirstEmptyTempLidSlot(job.color);
          if(tempIdx<0){ Serial.println("No empty temp lid slot. Homing."); startHoming(); job.active=false; return; }
          job.slotIndex = tempIdx;
          job.phase     = PHASE_STORE_LID_TEMP;
          job.targetMM  = (job.color==COLOR_WHITE)? WHITE_TEMP_POS[tempIdx] : BLACK_TEMP_POS[tempIdx];
          Serial.print("[Decision] Store LID in TEMP slot "); Serial.print(tempIdx);
          Serial.print(" ("); Serial.print(job.targetMM,1); Serial.println(" mm)");
          moveTo(job.targetMM);
        }
      }
    } break;

    case PHASE_STORE_BASE: {
      Serial.print("[Action] Placing BASE at slot "); Serial.println(job.slotIndex);
      delay(DELAY_AT_STORAGE_MS);
      markBaseStored(job.color, job.slotIndex);
      Serial.println("[Result] BASE stored.");

      int tempIdx = findFirstOccupiedTempLid(job.color);
      if(tempIdx>=0){
        job.phase     = PHASE_FETCH_LID_FROM_TEMP;
        job.slotIndex = tempIdx;
        job.targetMM  = (job.color==COLOR_WHITE)? WHITE_TEMP_POS[tempIdx] : BLACK_TEMP_POS[tempIdx];
        Serial.print("[Exception] Lid exists in TEMP. Fetch from slot "); Serial.print(tempIdx);
        Serial.print(" ("); Serial.print(job.targetMM,1); Serial.println(" mm) — skipping homing.");
        moveTo(job.targetMM);
      } else {
        Serial.println("[Next] No lid in TEMP. Homing.");
        startHoming(); job.active=false;
      }
    } break;

    case PHASE_STORE_LID_TEMP: {
      Serial.print("[Action] Placing LID in TEMP slot "); Serial.println(job.slotIndex);
      delay(DELAY_AT_STORAGE_MS);
      setTempLid(job.color, job.slotIndex, true);
      Serial.println("[Result] LID stored in TEMP.");
      Serial.println("[Next] Homing.");
      startHoming(); job.active=false;
    } break;

    case PHASE_FETCH_LID_FROM_TEMP: {
      Serial.print("[Action] Fetching LID from TEMP slot "); Serial.println(job.slotIndex);
      delay(DELAY_AT_STORAGE_MS);
      setTempLid(job.color, job.slotIndex, false);
      int baseIdx = findFirstUnassembledBaseSlot(job.color);
      if(baseIdx<0){ Serial.println("[Error] No unassembled base found. Homing."); startHoming(); job.active=false; return; }
      job.slotIndex = baseIdx;
      job.phase     = PHASE_ASSEMBLE_TO_BASE;
      job.targetMM  = (job.color==COLOR_WHITE)? WHITE_BASE_POS[baseIdx] : BLACK_BASE_POS[baseIdx];
      Serial.print("[Next] Go assemble onto base slot "); Serial.print(baseIdx);
      Serial.print(" ("); Serial.print(job.targetMM,1); Serial.println(" mm)");
      moveTo(job.targetMM);
    } break;

    case PHASE_ASSEMBLE_FROM_INPUT: {
      Serial.print("[Action] Assembling LID (from INPUT) onto base slot "); Serial.println(job.slotIndex);
      delay(DELAY_AT_ASSEMBLY_MS);
      markBaseAssembled(job.color, job.slotIndex);
      Serial.println("[Result] Base assembled.");
      Serial.println("[Next] Homing.");
      startHoming(); job.active=false;
    } break;

    case PHASE_ASSEMBLE_TO_BASE: {
      Serial.print("[Action] Assembling LID (from TEMP) onto base slot "); Serial.println(job.slotIndex);
      delay(DELAY_AT_ASSEMBLY_MS);
      markBaseAssembled(job.color, job.slotIndex);
      Serial.println("[Result] Base assembled.");
      Serial.println("[Next] Homing.");
      startHoming(); job.active=false;
    } break;

    default:
      Serial.println("[Supervisor] Unknown phase. Stopping.");
      currentState=STATE_IDLE; job.active=false; break;
  }
}

// ===================== STATUS PRINT (your original style) =====================
unsigned long lastPrintTime = 0;
const unsigned long PRINT_INTERVAL_MS = 100;

void printStatus(){
  if (currentState != STATE_MOVING_TO_TARGET && currentState != STATE_AT_TARGET) return;
  unsigned long now = millis();
  if (now - lastPrintTime < PRINT_INTERVAL_MS) return;
  lastPrintTime = now;

  noInterrupts(); long pulses = encoderCount; interrupts();
  Serial.print("Pos: ");    Serial.print(currentPositionMM, 2);
  Serial.print(" mm | Target: "); Serial.print(pidSetpoint, 2);
  Serial.print(" mm | Error: ");  Serial.print(errorMM, 3);
  Serial.print(" mm | Vel: ");    Serial.print(velocity, 1);
  Serial.print(" mm/s | PWM: ");  Serial.println((int)pidOutput);
}

// ===================== FINAL RESULTS (optional call sites) =====================
void printFinalResults(){
  Serial.println("\n========================================");
  Serial.println("         POSITION CONTROL COMPLETE      ");
  Serial.println("========================================");

  noInterrupts(); long finalPulses = encoderCount; interrupts();
  float finalPositionMM = finalPulses * MM_PER_PULSE;
  float finalErrorMM    = pidSetpoint - finalPositionMM;

  Serial.print("Target Position:    "); Serial.print(pidSetpoint, 2); Serial.println(" mm");
  Serial.print("Final Position:     "); Serial.print(finalPositionMM, 2); Serial.println(" mm");
  Serial.print("Final Error:        "); Serial.print(finalErrorMM, 3); Serial.println(" mm");
  Serial.print("Kp = "); Serial.println(Kp, 3);
  Serial.println("========================================\n");
}

// ===================== SIMPLE COMMANDS =====================
String readLineTrimmed(){
  String line = Serial.readStringUntil('\n');
  line.trim(); line.toLowerCase();
  return line;
}

void printMenu(){
  Serial.println("\n---------- COMMANDS ----------");
  Serial.println("Type exactly: 'white base', 'black base', 'white lid', 'black lid'");
  Serial.println("'home'   - Force homing");
  Serial.println("'status' - Print storage/assembly state");
  Serial.println("'reset'  - Clear storage arrays");
  Serial.println("------------------------------\n");
}

void printArrays(){
  Serial.println("\n--- STORAGE STATE ---");
  Serial.println("White bases:");
  for(int i=0;i<4;i++){
    Serial.print("  ["); Serial.print(i); Serial.print("] pos "); Serial.print(WHITE_BASE_POS[i],1);
    Serial.print(" | occ "); Serial.print(whiteBaseSlots[i].occupied);
    Serial.print(" | asm "); Serial.println(whiteBaseSlots[i].assembled);
  }
  Serial.println("Black bases:");
  for(int i=0;i<4;i++){
    Serial.print("  ["); Serial.print(i); Serial.print("] pos "); Serial.print(BLACK_BASE_POS[i],1);
    Serial.print(" | occ "); Serial.print(blackBaseSlots[i].occupied);
    Serial.print(" | asm "); Serial.println(blackBaseSlots[i].assembled);
  }
  Serial.println("White temp lids:");
  for(int i=0;i<4;i++){
    Serial.print("  ["); Serial.print(i); Serial.print("] pos "); Serial.print(WHITE_TEMP_POS[i],1);
    Serial.print(" | occ "); Serial.println(whiteTempLidSlots[i].occupied);
  }
  Serial.println("Black temp lids:");
  for(int i=0;i<4;i++){
    Serial.print("  ["); Serial.print(i); Serial.print("] pos "); Serial.print(BLACK_TEMP_POS[i],1);
    Serial.print(" | occ "); Serial.println(blackTempLidSlots[i].occupied);
  }
  Serial.println("----------------------\n");
}

void processCommands(){
  if(!Serial.available()) return;
  String cmd = readLineTrimmed();
  if(cmd.length()==0) return;

  if(cmd=="white base"){
    if(!isHomed) startHoming(); else startJob(PART_BASE, COLOR_WHITE);
  } else if(cmd=="black base"){
    if(!isHomed) startHoming(); else startJob(PART_BASE, COLOR_BLACK);
  } else if(cmd=="white lid"){
    if(!isHomed) startHoming(); else startJob(PART_LID, COLOR_WHITE);
  } else if(cmd=="black lid"){
    if(!isHomed) startHoming(); else startJob(PART_LID, COLOR_BLACK);
  } else if(cmd=="home"){
    startHoming();
  } else if(cmd=="status"){
    Serial.print("\nHomed: "); Serial.println(isHomed);
    Serial.print("State: "); Serial.println(currentState);
    printArrays();
  } else if(cmd=="reset"){
    for(int i=0;i<4;i++){
      whiteBaseSlots[i] = BaseSlot{}; blackBaseSlots[i] = BaseSlot{};
      whiteBaseSlots[i].posMM = WHITE_BASE_POS[i]; blackBaseSlots[i].posMM = BLACK_BASE_POS[i];
      whiteTempLidSlots[i] = LidSlot{}; blackTempLidSlots[i] = LidSlot{};
      whiteTempLidSlots[i].posMM = WHITE_TEMP_POS[i]; blackTempLidSlots[i].posMM = BLACK_TEMP_POS[i];
    }
    Serial.println("Storage arrays reset.");
  } else {
    Serial.print("Unknown command: "); Serial.println(cmd);
    printMenu();
  }
}

// ===================== SETUP =====================
void setup(){
  Serial.begin(115200);
  while(!Serial){ delay(10); }

  Serial.println("\n=============================================");
  Serial.println("  P Position Control - Linear Carriage (ESP32)");
  Serial.println("=============================================");

  pinMode(DIR1_PIN,OUTPUT); pinMode(DIR2_PIN,OUTPUT);
  digitalWrite(DIR1_PIN,LOW); digitalWrite(DIR2_PIN,LOW);

  // ESP32 Arduino Core 3.x pin-based LEDC API
  ledcAttach(PWM_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcWrite(PWM_PIN, 0);

  pinMode(ENC_A,INPUT_PULLUP); pinMode(ENC_B,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR_B, CHANGE);

  pinMode(LIMIT_PIN,INPUT_PULLUP);

  setupPID();

  // Initialize storage positions
  for(int i=0;i<4;i++){
    whiteBaseSlots[i].posMM = WHITE_BASE_POS[i];
    blackBaseSlots[i].posMM = BLACK_BASE_POS[i];
    whiteTempLidSlots[i].posMM = WHITE_TEMP_POS[i];
    blackTempLidSlots[i].posMM = BLACK_TEMP_POS[i];
  }

  printMenu();

  // Auto-start homing
  Serial.println("Auto-homing...");
  delay(800);
  startHoming();
}

// ===================== LOOP =====================
void loop(){
  processCommands();

  if(currentState==STATE_HOMING || currentState==STATE_HOMING_SETTLE){
    performHoming();
  }

  if(currentState==STATE_MOVING_TO_TARGET){
    positionControl();
    printStatus();
  }

  delay(1);
}