// =====================================================================
// ESP32 Dual-Axis Cartesian Robot - RTOS (X homes once; Y homes per cycle)
// X: Stepper — homes once at startup, then NEVER auto-homes again
// Y: DC Motor + PID — homes after each product cycle or on 'home' command
// Core 0: X motion, one-shot homing, supervisor
// Core 1: Y PID
// =====================================================================

#include <Arduino.h>
#include <PID_v1.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

// ===================== ENUMS =====================
enum PartType { PART_BASE, PART_LID };
enum PartColor { COLOR_WHITE, COLOR_BLACK };

// ===================== RTOS Objects =====================
QueueHandle_t xCmdQueue, yCmdQueue;
EventGroupHandle_t axisEvents;

#define BIT_Y_HOMING    (1<<0)
#define BIT_Y_READY     (1<<1)
#define BIT_X_HOMING    (1<<2)
#define BIT_X_READY     (1<<3)
#define BIT_Y_AT_TARGET (1<<4)
#define BIT_X_AT_TARGET (1<<5)
#define BIT_X_BUSY      (1<<6)
#define BIT_Y_BUSY      (1<<7)

// ===================== Axis Command =====================
struct AxisCmd { enum Type { MoveTo, Home, Stop } type; float targetMM; };

// ===================== Limit polarity (match wiring) =====================
#define LIMIT_ACTIVE_LOW_X  1
#define LIMIT_ACTIVE_LOW_Y  1

inline bool xLimitRaw(){ int v=digitalRead(17); return LIMIT_ACTIVE_LOW_X ? (v==LOW):(v==HIGH); }
inline bool yLimitRaw(){ int v=digitalRead(16); return LIMIT_ACTIVE_LOW_Y ? (v==LOW):(v==HIGH); }

// ===================== X-AXIS (STEPPER) =====================
#define X_STEP_PIN   12
#define X_DIR_PIN    14
#define X_LIMIT_PIN  17

#define STEP_DELAY_US 100

#define LEAD_SCREW_PITCH_MM   2.0
#define LEAD_SCREW_STARTS     4
#define LEAD_SCREW_LEAD_MM    (LEAD_SCREW_PITCH_MM * LEAD_SCREW_STARTS)  // 8mm
#define STEPS_PER_REVOLUTION  3200
#define STEPS_PER_MM          (STEPS_PER_REVOLUTION / LEAD_SCREW_LEAD_MM) // 400 steps/mm

const float X_PICKUP_ABS = 355.71;
const float X_BLACK_SLOT_OFFSETS[4] = {122.915, 187.915, 122.915, 187.915};
const float X_WHITE_SLOT_OFFSETS[4] = {122.915, 187.915, 122.915, 187.915};
const float X_TEMP_SLOT_OFFSETS[8]  = {283.040,283.040,283.040,283.040,343.040,343.040,343.040,343.040};

int x_black_storage[4]={0,0,0,0}, x_white_storage[4]={0,0,0,0};
int x_black_assembled[4]={0,0,0,0}, x_white_assembled[4]={0,0,0,0};
int x_temp_lid_storage[8]={0,0,0,0,0,0,0,0};
int x_temp_lid_color[8]={0,0,0,0,0,0,0,0}; // 0=BLACK, 1=WHITE

float xCurrentPosMM=0.0;
bool  xIsHomed=false;

// X limit handling
unsigned long xLastLimitSampleMs=0;
int  xLimitHitCount=0;
const int X_DEBOUNCE_SAMPLES=6;
const int X_DEBOUNCE_INTERVAL_MS=2;
bool xLimitStableHit=false;

// Homing guards
bool xHomingLock=false;                 // true only inside explicit X homing
bool xStartupHomed=false;               // set true after startup homing completes
bool xAutoHomeDisabled=true;            // hard kill-switch: never auto-home X after startup
unsigned long xPostHomeIgnoreUntilMs=0; // ignore limit briefly after homing
const unsigned long X_POST_HOME_IGNORE_MS=3000; // extended to ensure switch clears

// After homing, move away to clear the switch
const float X_SWITCH_CLEAR_MM = 5.0;    // move away from home by 5 mm

// ===================== Y-AXIS (DC + PID) =====================
const int Y_PWM_PIN=25, Y_DIR1_PIN=23, Y_DIR2_PIN=4, Y_ENC_A=32, Y_ENC_B=33, Y_LIMIT_PIN=16;
const int Y_PWM_FREQ=20000, Y_PWM_RESOLUTION=8, Y_MAX_PWM=191, Y_MIN_PWM=40;

const float Y_PULSES_PER_MM=52.3898, Y_MM_PER_PULSE=1.0/52.3898;
double Y_Kp=50.0, Y_Ki=0.0, Y_Kd=0.0;
double yPidInput=0.0, yPidOutput=0.0, yPidSetpoint=0.0;
PID yPID(&yPidInput,&yPidOutput,&yPidSetpoint,Y_Kp,Y_Ki,Y_Kd,DIRECT);

const float Y_ERROR_TOLERANCE_MM=1.0;
const unsigned long Y_CONTROL_INTERVAL_MS=10, Y_SETTLING_TIME_MS=500;
const int Y_HOMING_PWM=180;
const unsigned long Y_HOMING_SETTLE_MS=800;

const float Y_BLACK_BASE_POS[4]={73.0,73.0,123.0,123.0};
const float Y_WHITE_BASE_POS[4]={256.0,256.0,191.0,191.0};
const float Y_BLACK_TEMP_POS[4]={88.0,150.0,210.0,272.5};
const float Y_WHITE_TEMP_POS[4]={67.0,110.0,174.0,235.0};

volatile long yEncoderCount=0;
float yCurrentPosMM=0.0, yLastPosMM=0.0, yVelocity=0.0, yErrorMM=0.0;
bool  yIsHomed=false;
unsigned long yLastControlTime=0;
bool yIsSettled=false; unsigned long ySettledStart=0;

// ===================== Helpers =====================
float xOffsetToAbsolute(float off){ return X_PICKUP_ABS - off; }
float yBasePos(PartColor c,int i){ return (c==COLOR_WHITE)? Y_WHITE_BASE_POS[i] : Y_BLACK_BASE_POS[i]; }
float yTempPos(PartColor c,int i){ return (c==COLOR_WHITE)? Y_WHITE_TEMP_POS[i] : Y_BLACK_TEMP_POS[i]; }
float xBaseAbs(PartColor c,int i){ float off=(c==COLOR_WHITE)?X_WHITE_SLOT_OFFSETS[i]:X_BLACK_SLOT_OFFSETS[i]; return xOffsetToAbsolute(off); }
float xTempAbs(PartColor /*c*/,int t){ return xOffsetToAbsolute(X_TEMP_SLOT_OFFSETS[t]); }

int xFindFirstEmptyBaseSlot(PartColor c){ int* s=(c==COLOR_WHITE)?x_white_storage:x_black_storage; for(int i=0;i<4;i++) if(s[i]==0) return i; return -1; }
int xFindFirstUnassembledBaseSlot(PartColor c){ int* s=(c==COLOR_WHITE)?x_white_storage:x_black_storage; int* a=(c==COLOR_WHITE)?x_white_assembled:x_black_assembled; for(int i=0;i<4;i++) if(s[i]==1 && a[i]==0) return i; return -1; }
int xFindFirstTempLid(PartColor c){ int st=(c==COLOR_WHITE)?4:0, en=(c==COLOR_WHITE)?8:4, flag=(c==COLOR_WHITE)?1:0; for(int t=st;t<en;t++) if(x_temp_lid_storage[t]==1 && x_temp_lid_color[t]==flag) return t; return -1; }
int xFindFirstEmptyTempSlot(PartColor c){ int st=(c==COLOR_WHITE)?4:0, en=(c==COLOR_WHITE)?8:4; for(int t=st;t<en;t++) if(x_temp_lid_storage[t]==0) return t; return -1; }

void xMarkBaseStored(PartColor c,int i){ if(c==COLOR_WHITE){ x_white_storage[i]=1; x_white_assembled[i]=0; } else { x_black_storage[i]=1; x_black_assembled[i]=0; } }
void xMarkBaseAssembled(PartColor c,int i){ if(c==COLOR_WHITE) x_white_assembled[i]=1; else x_black_assembled[i]=1; }
void xSetTempLid(PartColor c,int i,bool occ){ x_temp_lid_storage[i]=occ?1:0; x_temp_lid_color[i]=(c==COLOR_WHITE)?1:0; }

// ===================== Y hardware =====================
void yMotorClockwise(int v){ digitalWrite(Y_DIR1_PIN,LOW); digitalWrite(Y_DIR2_PIN,HIGH); ledcWrite(Y_PWM_PIN,constrain(v,0,Y_MAX_PWM)); }
void yMotorCounterClockwise(int v){ digitalWrite(Y_DIR1_PIN,HIGH); digitalWrite(Y_DIR2_PIN,LOW); ledcWrite(Y_PWM_PIN,constrain(v,0,Y_MAX_PWM)); }
void yMotorStop(){ digitalWrite(Y_DIR1_PIN,LOW); digitalWrite(Y_DIR2_PIN,LOW); ledcWrite(Y_PWM_PIN,0); }

void IRAM_ATTR yEncoderISR_A(){ int a=digitalRead(Y_ENC_A), b=digitalRead(Y_ENC_B); if(a==b) yEncoderCount--; else yEncoderCount++; }
void IRAM_ATTR yEncoderISR_B(){ int a=digitalRead(Y_ENC_A), b=digitalRead(Y_ENC_B); if(a==b) yEncoderCount++; else yEncoderCount--; }

bool yLimitHit(){ const int samples=5,dly=2; int hit=0; for(int i=0;i<samples;i++){ if(yLimitRaw()) hit++; delay(dly);} return hit==samples; }

void ySetupPID(){ yPID.SetOutputLimits(-Y_MAX_PWM,Y_MAX_PWM); yPID.SetSampleTime(Y_CONTROL_INTERVAL_MS); yPID.SetMode(AUTOMATIC); }
void yResetPID(){ yPID.SetMode(MANUAL); yPidOutput=0; yPID.SetMode(AUTOMATIC); yVelocity=0.0; yLastPosMM=yCurrentPosMM; yIsSettled=false; ySettledStart=0; }

// ===================== X motion =====================
void xStepBlocking(uint32_t steps,bool forward){
  digitalWrite(X_DIR_PIN, forward ? LOW : HIGH);
  for(uint32_t i=0;i<steps;i++){
    // During normal moves, never trigger homing—only stop if limit is hit and we are NOT in homing
    if(millis() > xPostHomeIgnoreUntilMs){
      unsigned long now=millis();
      if(now - xLastLimitSampleMs >= X_DEBOUNCE_INTERVAL_MS){
        xLastLimitSampleMs=now;
        if(xLimitRaw()){ if(xLimitHitCount<X_DEBOUNCE_SAMPLES) xLimitHitCount++; } else { xLimitHitCount=0; }
        xLimitStableHit = (xLimitHitCount>=X_DEBOUNCE_SAMPLES);
      }
      if(xLimitStableHit && !xHomingLock){
        Serial.println("[X] Limit hit during normal move—STOP (no homing).");
        break;
      }
    }
    digitalWrite(X_STEP_PIN,HIGH); delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN,LOW);  delayMicroseconds(STEP_DELAY_US);
  }
}

void xMoveTo(float targetMM){
  float delta=targetMM - xCurrentPosMM;
  bool forward=(delta>=0);
  if(delta<0) delta=-delta;
  uint32_t steps=(uint32_t)(delta*STEPS_PER_MM);

  Serial.print("[X] Move "); Serial.print(xCurrentPosMM);
  Serial.print(" -> "); Serial.print(targetMM);
  Serial.print(" mm ("); Serial.print(steps); Serial.println(" steps)");

  xStepBlocking(steps,forward);
  xCurrentPosMM=targetMM;
  Serial.println("[X] ✅ Finished");
}

// ===================== Y control loop =====================
void yPositionControlStep(){
  unsigned long now=millis();
  float dt=(now - yLastControlTime)/1000.0f; if(dt<=0) dt=0.01f;
  yLastControlTime=now;

  noInterrupts(); long pulses=yEncoderCount; interrupts();
  yCurrentPosMM = pulses * Y_MM_PER_PULSE;

  yPidInput = yCurrentPosMM;
  yErrorMM  = yPidSetpoint - yPidInput;

  yVelocity = (yCurrentPosMM - yLastPosMM)/dt;
  yLastPosMM = yCurrentPosMM;

  if(fabs(yErrorMM) <= Y_ERROR_TOLERANCE_MM){
    if(!yIsSettled){
      if(ySettledStart==0) ySettledStart=now;
      else if(now - ySettledStart >= Y_SETTLING_TIME_MS){
        yIsSettled=true; yMotorStop();
        xEventGroupSetBits(axisEvents,BIT_Y_AT_TARGET);
        xEventGroupClearBits(axisEvents,BIT_Y_BUSY);
      }
    }
  } else {
    ySettledStart=0; yIsSettled=false;
    xEventGroupClearBits(axisEvents,BIT_Y_AT_TARGET);
    xEventGroupSetBits(axisEvents,BIT_Y_BUSY);
  }

  yPID.Compute();
  int pwm=abs((int)yPidOutput);
  if(pwm>0 && pwm<Y_MIN_PWM && fabs(yErrorMM)>Y_ERROR_TOLERANCE_MM/2) pwm=Y_MIN_PWM;

  if(fabs(yErrorMM)<=Y_ERROR_TOLERANCE_MM/2) yMotorStop();
  else if(yPidOutput>0) yMotorClockwise(pwm);
  else yMotorCounterClockwise(pwm);
}

// ===================== Tasks =====================

// --- Y PID Task (Core 1) ---
void yPidTask(void*){
  pinMode(Y_DIR1_PIN,OUTPUT); pinMode(Y_DIR2_PIN,OUTPUT);
  digitalWrite(Y_DIR1_PIN,LOW); digitalWrite(Y_DIR2_PIN,LOW);
  ledcAttach(Y_PWM_PIN, Y_PWM_FREQ, Y_PWM_RESOLUTION); ledcWrite(Y_PWM_PIN,0);

  pinMode(Y_ENC_A,INPUT_PULLUP); pinMode(Y_ENC_B,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(Y_ENC_A), yEncoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Y_ENC_B), yEncoderISR_B, CHANGE);

  pinMode(Y_LIMIT_PIN,INPUT_PULLUP);

  ySetupPID(); yLastControlTime=millis();
  xEventGroupSetBits(axisEvents,BIT_Y_READY);

  AxisCmd cmd;
  for(;;){
    if(xQueueReceive(yCmdQueue,&cmd,0)==pdTRUE){
      if(cmd.type==AxisCmd::Home){
        EventBits_t b=xEventGroupGetBits(axisEvents);
        if(b & BIT_Y_BUSY){ Serial.println("[Y] Home ignored: busy."); }
        else {
          xEventGroupSetBits(axisEvents,BIT_Y_HOMING|BIT_Y_BUSY);
          yMotorCounterClockwise(Y_HOMING_PWM);
          while(!yLimitHit()){ yPositionControlStep(); vTaskDelay(pdMS_TO_TICKS(2)); }
          yMotorStop(); vTaskDelay(pdMS_TO_TICKS(Y_HOMING_SETTLE_MS));
          noInterrupts(); yEncoderCount=0; interrupts();
          yCurrentPosMM=0.0; yPidSetpoint=0.0; yResetPID(); yIsHomed=true;
          xEventGroupClearBits(axisEvents,BIT_Y_HOMING|BIT_Y_BUSY);
          xEventGroupSetBits(axisEvents,BIT_Y_READY|BIT_Y_AT_TARGET);
          Serial.println("[Y] HOMING COMPLETE");
        }
      } else if(cmd.type==AxisCmd::MoveTo){
        yPidSetpoint=cmd.targetMM; yResetPID();
        xEventGroupClearBits(axisEvents,BIT_Y_AT_TARGET);
        xEventGroupSetBits(axisEvents,BIT_Y_BUSY);
        Serial.print("[Y] MoveTo "); Serial.print(cmd.targetMM); Serial.println(" mm");
      } else if(cmd.type==AxisCmd::Stop){
        yMotorStop(); yResetPID(); xEventGroupClearBits(axisEvents,BIT_Y_BUSY);
        Serial.println("[Y] STOP");
      }
    }

    yPositionControlStep();

    static unsigned long lastPrint=0; unsigned long now=millis();
    if(now-lastPrint>=200){
      lastPrint=now;
      Serial.print("[Y] Pos "); Serial.print(yCurrentPosMM,2);
      Serial.print(" | Set "); Serial.print(yPidSetpoint,2);
      Serial.print(" | Err "); Serial.print(yErrorMM,3);
      Serial.print(" | Vel "); Serial.print(yVelocity,1);
      Serial.print(" | PWM "); Serial.println((int)yPidOutput);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// --- X Motion Task (Core 0) ---
void xMotionTask(void*){
  pinMode(X_STEP_PIN,OUTPUT);
  pinMode(X_DIR_PIN,OUTPUT);
  pinMode(X_LIMIT_PIN,INPUT_PULLUP);

  xEventGroupSetBits(axisEvents,BIT_X_READY);

  AxisCmd cmd;
  for(;;){
    if(xQueueReceive(xCmdQueue,&cmd,portMAX_DELAY)==pdTRUE){
      if(cmd.type==AxisCmd::Home){
        // HARD GUARD: after startup, ignore any X home requests
        if(xStartupHomed && xAutoHomeDisabled){
          Serial.println("[X] Home blocked: X auto-homing disabled after startup.");
          continue;
        }
        EventBits_t b=xEventGroupGetBits(axisEvents);
        if(b & BIT_X_BUSY){ Serial.println("[X] Home ignored: busy."); }
        else {
          xHomingLock=true;
          xEventGroupSetBits(axisEvents,BIT_X_HOMING|BIT_X_BUSY);
          digitalWrite(X_DIR_PIN,HIGH); // toward home (adjust if needed)
          while(!xLimitRaw()){
            digitalWrite(X_STEP_PIN,HIGH); delayMicroseconds(STEP_DELAY_US);
            digitalWrite(X_STEP_PIN,LOW);  delayMicroseconds(STEP_DELAY_US);
          }
          vTaskDelay(pdMS_TO_TICKS(400));
          xCurrentPosMM=0.0; xIsHomed=true;
          // Move away to clear the switch
          digitalWrite(X_DIR_PIN,LOW); // away from home
          for(uint32_t i=0;i<(uint32_t)(X_SWITCH_CLEAR_MM*STEPS_PER_MM); i++){
            digitalWrite(X_STEP_PIN,HIGH); delayMicroseconds(STEP_DELAY_US);
            digitalWrite(X_STEP_PIN,LOW);  delayMicroseconds(STEP_DELAY_US);
          }
          xCurrentPosMM = X_SWITCH_CLEAR_MM;

          xEventGroupClearBits(axisEvents,BIT_X_HOMING|BIT_X_BUSY);
          xEventGroupSetBits(axisEvents,BIT_X_READY|BIT_X_AT_TARGET);
          xPostHomeIgnoreUntilMs = millis() + X_POST_HOME_IGNORE_MS;
          xHomingLock=false; xLimitHitCount=0; xLimitStableHit=false;
          Serial.println("[X] HOMING COMPLETE (switch cleared)");
        }
      } else if(cmd.type==AxisCmd::MoveTo){
        xEventGroupSetBits(axisEvents,BIT_X_BUSY);
        xEventGroupClearBits(axisEvents,BIT_X_AT_TARGET);
        xMoveTo(cmd.targetMM);
        xEventGroupClearBits(axisEvents,BIT_X_BUSY);
        xEventGroupSetBits(axisEvents,BIT_X_AT_TARGET);
      } else if(cmd.type==AxisCmd::Stop){
        Serial.println("[X] STOP");
        xEventGroupClearBits(axisEvents,BIT_X_BUSY);
      }
    }
  }
}

// --- One-shot Startup Homing Task (Core 0) ---
void homingTask(void*){
  Serial.println("[SYS] Startup homing: X & Y...");
  AxisCmd yHome{AxisCmd::Home,0};
  AxisCmd xHome{AxisCmd::Home,0};
  xQueueSend(yCmdQueue,&yHome,portMAX_DELAY);
  xQueueSend(xCmdQueue,&xHome,portMAX_DELAY);

  // Wait until both axes are READY and not BUSY
  for(;;){
    EventBits_t bits=xEventGroupGetBits(axisEvents);
    bool yReady=bits & BIT_Y_READY, xReady=bits & BIT_X_READY;
    bool yBusy=bits & BIT_Y_BUSY,  xBusy=bits & BIT_X_BUSY;
    if(yReady && xReady && !yBusy && !xBusy) break;
    vTaskDelay(pdMS_TO_TICKS(50));
  }

  xStartupHomed=true; xAutoHomeDisabled=true; // lock X homing forever (unless you change code)
  Serial.println("[SYS] Startup homing complete. System ready—waiting for commands.");
  vTaskDelete(NULL); // self-delete
}

// --- Supervisor Task (Core 0) ---
String readLineTrimmed(){ String s=Serial.readStringUntil('\n'); s.trim(); s.toLowerCase(); return s; }

void printMenu(){
  Serial.println("\n========== COMMANDS ==========");
  Serial.println("  'white base'  | 'black base'");
  Serial.println("  'white lid'   | 'black lid'");
  Serial.println("  'home'        -> Home Y axis ONLY");
  Serial.println("  'status'      | 'reset'");
  Serial.println("==============================\n");
}

void printStatus(){
  Serial.println("\n--- STATUS ---");
  EventBits_t b=xEventGroupGetBits(axisEvents);
  Serial.print("Y homing: "); Serial.println((b & BIT_Y_HOMING)?"yes":"no");
  Serial.print("Y ready:  "); Serial.println((b & BIT_Y_READY) ?"yes":"no");
  Serial.print("Y busy:   "); Serial.println((b & BIT_Y_BUSY)  ?"yes":"no");
  Serial.print("Y at tgt: "); Serial.println((b & BIT_Y_AT_TARGET)?"yes":"no");
  Serial.print("X ready:  "); Serial.println((b & BIT_X_READY) ?"yes":"no");
  Serial.print("X busy:   "); Serial.println((b & BIT_X_BUSY)  ?"yes":"no");
  Serial.print("X at tgt: "); Serial.println((b & BIT_X_AT_TARGET)?"yes":"no");
  Serial.print("Y pos: "); Serial.print(yCurrentPosMM,2);
  Serial.print(" | set: "); Serial.print(yPidSetpoint,2);
  Serial.print(" | err: "); Serial.println(yErrorMM,3);
  Serial.print("X pos: "); Serial.println(xCurrentPosMM,2);
}

void supervisorTask(void*){
  Serial.println("[SUPERVISOR] Waiting for homing to complete...");
  xEventGroupWaitBits(axisEvents, BIT_X_READY | BIT_Y_READY, pdFALSE, pdTRUE, portMAX_DELAY);
  vTaskDelay(pdMS_TO_TICKS(100));
  printMenu();
  Serial.println("System ready. Type a command and press Enter.");

  for(;;){
    if(Serial.available()){
      String cmd=readLineTrimmed();
      if(cmd.length()==0) continue;

      if(cmd=="home"){
        // Home Y ONLY
        EventBits_t b=xEventGroupGetBits(axisEvents);
        if(b & BIT_Y_BUSY){ Serial.println("[CMD] Cannot home: Y busy."); continue; }
        Serial.println("[CMD] Homing Y axis...");
        AxisCmd yHome{AxisCmd::Home,0};
        xQueueSend(yCmdQueue,&yHome,portMAX_DELAY);
        xEventGroupWaitBits(axisEvents,BIT_Y_AT_TARGET,pdTRUE,pdTRUE,portMAX_DELAY);
        Serial.println("[CMD] Y homing complete.");
      }
      else if(cmd=="status"){ printStatus(); }
      else if(cmd=="reset"){
        for(int i=0;i<4;i++){ x_white_storage[i]=0; x_black_storage[i]=0; x_white_assembled[i]=0; x_black_assembled[i]=0; }
        for(int i=0;i<8;i++){ x_temp_lid_storage[i]=0; x_temp_lid_color[i]=0; }
        Serial.println("[CMD] Storage arrays reset.");
      }
      else if(cmd=="white base" || cmd=="black base" || cmd=="white lid" || cmd=="black lid"){
        bool isLid=(cmd.indexOf("lid")>=0);
        PartColor color=(cmd.indexOf("white")>=0)?COLOR_WHITE:COLOR_BLACK;

        if(!xIsHomed || !yIsHomed){ Serial.println("[CMD] Axes not homed yet."); continue; }

        EventBits_t b=xEventGroupGetBits(axisEvents);
        if((b & BIT_X_BUSY) || (b & BIT_Y_BUSY)){ Serial.println("[SUP] Busy—wait for current motion to finish."); continue; }

        if(!isLid){
          // BASE FLOW
          int baseIdx=xFindFirstEmptyBaseSlot(color);
          if(baseIdx<0){ Serial.println("[SUP] No empty base slot."); continue; }

          AxisCmd xToBase{AxisCmd::MoveTo, xBaseAbs(color,baseIdx)};
          AxisCmd yToBase{AxisCmd::MoveTo, yBasePos(color,baseIdx)};
          xQueueSend(xCmdQueue,&xToBase,portMAX_DELAY);
          xQueueSend(yCmdQueue,&yToBase,portMAX_DELAY);

          xEventGroupWaitBits(axisEvents, BIT_X_AT_TARGET | BIT_Y_AT_TARGET, pdTRUE, pdTRUE, portMAX_DELAY);

          xMarkBaseStored(color,baseIdx);
          Serial.print("[SUP] Base stored at slot "); Serial.println(baseIdx);

          int tempIdx=xFindFirstTempLid(color);
          if(tempIdx!=-1){
            AxisCmd xToTemp{AxisCmd::MoveTo, xTempAbs(color,tempIdx)};
            xQueueSend(xCmdQueue,&xToTemp,portMAX_DELAY);
            xEventGroupWaitBits(axisEvents,BIT_X_AT_TARGET,pdTRUE,pdTRUE,portMAX_DELAY);

            AxisCmd yBackToBase{AxisCmd::MoveTo, yBasePos(color,baseIdx)};
            xQueueSend(yCmdQueue,&yBackToBase,portMAX_DELAY);
            xEventGroupWaitBits(axisEvents,BIT_Y_AT_TARGET,pdTRUE,pdTRUE,portMAX_DELAY);

            xSetTempLid(color,tempIdx,false);

            AxisCmd xBackToBase{AxisCmd::MoveTo, xBaseAbs(color,baseIdx)};
            xQueueSend(xCmdQueue,&xBackToBase,portMAX_DELAY);
            xEventGroupWaitBits(axisEvents,BIT_X_AT_TARGET,pdTRUE,pdTRUE,portMAX_DELAY);

            xMarkBaseAssembled(color,baseIdx);
            Serial.print("[SUP] ✅ Assembled base+lid at slot "); Serial.println(baseIdx);

            AxisCmd yHome{AxisCmd::Home,0}; xQueueSend(yCmdQueue,&yHome,portMAX_DELAY);
          } else {
            AxisCmd yHome{AxisCmd::Home,0}; xQueueSend(yCmdQueue,&yHome,portMAX_DELAY);
          }

          AxisCmd xToPickup{AxisCmd::MoveTo, X_PICKUP_ABS};
          xQueueSend(xCmdQueue,&xToPickup,portMAX_DELAY);
        }
        else {
          // LID FLOW
          int baseIdx=xFindFirstUnassembledBaseSlot(color);
          if(baseIdx!=-1){
            AxisCmd xToBase{AxisCmd::MoveTo, xBaseAbs(color,baseIdx)};
            AxisCmd yToBase{AxisCmd::MoveTo, yBasePos(color,baseIdx)};
            xQueueSend(xCmdQueue,&xToBase,portMAX_DELAY);
            xQueueSend(yCmdQueue,&yToBase,portMAX_DELAY);

            xEventGroupWaitBits(axisEvents, BIT_X_AT_TARGET | BIT_Y_AT_TARGET, pdTRUE, pdTRUE, portMAX_DELAY);

            xMarkBaseAssembled(color,baseIdx);
            Serial.print("[SUP] ✅ Lid placed on base slot "); Serial.println(baseIdx);

            AxisCmd yHome{AxisCmd::Home,0}; xQueueSend(yCmdQueue,&yHome,portMAX_DELAY);

            AxisCmd xToPickup{AxisCmd::MoveTo, X_PICKUP_ABS};
            xQueueSend(xCmdQueue,&xToPickup,portMAX_DELAY);
          } else {
            int tIdx=xFindFirstEmptyTempSlot(color);
            if(tIdx<0){ Serial.println("[SUP] No space in temp storage for this color."); continue; }

            xSetTempLid(color,tIdx,true);

            AxisCmd xToTemp{AxisCmd::MoveTo, xTempAbs(color,tIdx)};
            xQueueSend(xCmdQueue,&xToTemp,portMAX_DELAY);
            xEventGroupWaitBits(axisEvents,BIT_X_AT_TARGET,pdTRUE,pdTRUE,portMAX_DELAY);

            Serial.print("[SUP] Lid stored temporarily at temp slot "); Serial.println(tIdx);

            AxisCmd yHome{AxisCmd::Home,0}; xQueueSend(yCmdQueue,&yHome,portMAX_DELAY);

            AxisCmd xToPickup{AxisCmd::MoveTo, X_PICKUP_ABS};
            xQueueSend(xCmdQueue,&xToPickup,portMAX_DELAY);
          }
        }
      }
      else { Serial.print("[CMD] Unknown: "); Serial.println(cmd); printMenu(); }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ===================== Setup & Loop =====================
void setup(){
  Serial.begin(115200); while(!Serial){ delay(10); }
  Serial.println("\n=============================================");
  Serial.println("  ESP32 Dual-Axis Cartesian Robot (RTOS)");
  Serial.println("=============================================");

  axisEvents=xEventGroupCreate();
  xCmdQueue=xQueueCreate(16,sizeof(AxisCmd));
  yCmdQueue=xQueueCreate(16,sizeof(AxisCmd));

  xTaskCreatePinnedToCore(yPidTask,       "Y_PID",       8192,NULL,configMAX_PRIORITIES-1,NULL,1);
  xTaskCreatePinnedToCore(xMotionTask,    "X_MOTION",    8192,NULL,configMAX_PRIORITIES-2,NULL,0);
  xTaskCreatePinnedToCore(homingTask,     "HOMING",      4096,NULL,configMAX_PRIORITIES-3,NULL,0);
  xTaskCreatePinnedToCore(supervisorTask, "SUPERVISOR",  6144,NULL,configMAX_PRIORITIES-3,NULL,0);

  pinMode(X_STEP_PIN,OUTPUT); pinMode(X_DIR_PIN,OUTPUT); pinMode(X_LIMIT_PIN,INPUT_PULLUP);

  Serial.println("[System] RTOS started. Homing in progress...");
}

void loop(){ /* RTOS runs everything */ }