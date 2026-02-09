#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <esp_now.h>
#include <WiFi.h>

// =========================================================
// 1. PIN DEFINITIONS
// =========================================================

// Stepper Motor (TB6600 driver)
#define DIR_PIN 14
#define STEP_PIN 12
#define STEPS_PER_REVOLUTION 32000

// Stepper Control Parameters
#define MICROSECONDS_PER_STEP 1500  // Increased from 900 for slower, smoother motion
#define SLOTS_IN_MAGAZINE 8
#define STEPS_PER_SLOT (STEPS_PER_REVOLUTION / SLOTS_IN_MAGAZINE)

// Laser Receivers (ACTIVE LOW - Product detected when pin is LOW)
#define LOWER_RECEIVER_PIN 32      // Lower laser receiver
#define IR1_RECEIVER_PIN 33        // IR sensor for object detection at magazine
#define UPPER_RECEIVER_PIN 34      // Upper laser receiver

// IR Color Sensor Pin
#define IR_COLOR_SENSOR_PIN 35     // IR sensor for black/white detection

// Laser Emitters (Turned ON in setup)
#define UPPER_EMITTER_PIN 25
#define IR1_EMITTER_PIN 26
#define LOWER_EMITTER_PIN 27

// Pneumatic Relay
#define PNEUMATIC_RELAY_PIN 23     // Relay for pneumatic actuator

// LCD I2C Configuration
#define SDA_PIN 21
#define SCL_PIN 22
#define LCD_ADDRESS 0x27
#define LCD_COLUMNS 16
#define LCD_ROWS 2

// Magazine Capacity (slots in one revolution)
#define MAGAZINE_CAPACITY 8

// Timer duration in seconds (reload time)
#define TIMER_DURATION_SEC 20

// =========================================================
// ESP-NOW CONFIGURATION
// =========================================================

// Receiver ESP MAC Address (Cartesian Robot)
uint8_t receiverMacAddress[] = {0x5C, 0x01, 0x3B, 0x34, 0x56, 0x80};

// Part data message structure (matches receiver)
typedef struct espnow_message {
  uint8_t partType;   // 0=BASE, 1=LID
  uint8_t partColor;  // 0=WHITE, 1=BLACK
} espnow_message;

// Status message structure for two-way communication
typedef struct status_message {
  uint8_t messageType;  // 0=READY, 1=ACK, 2=BUSY, 3=ERROR
  uint8_t data;         // Additional data
} status_message;

#define MSG_READY 0
#define MSG_ACK   1
#define MSG_BUSY  2
#define MSG_ERROR 3

// Receiver status tracking
volatile bool receiverReady = false;
volatile bool lastAckReceived = false;

// =========================================================
// 2. GLOBAL STRUCTURES AND COMMUNICATION HANDLES
// =========================================================

// Create LCD object
LiquidCrystal_I2C lcd(LCD_ADDRESS, LCD_COLUMNS, LCD_ROWS);

// Product classification structure
typedef struct {
    bool isBlack;       // true = black, false = white
    bool isBase;        // true = base, false = lid
} ProductState_t;

// System state for LCD display
typedef enum {
    STATE_INIT,
    STATE_LOADING,           // Timer countdown for loading magazine
    STATE_ROTATING,          // Magazine rotating to find product
    STATE_PRODUCT_DETECTED,  // Back sensor cut, waiting for punch
    STATE_PUNCHING,          // Relay activated, punching in progress
    STATE_SORTING,           // Product being sorted
    STATE_IDLE               // Waiting
} SystemState_t;

// Semaphores for task synchronization (as per flowchart)
SemaphoreHandle_t xMagazineSemaphore;
SemaphoreHandle_t xTimerTaskSemaphore;
SemaphoreHandle_t xPunchingSemaphore;
SemaphoreHandle_t xSortingSemaphore;
SemaphoreHandle_t xLcdMutex;  // Mutex for LCD access

// Task Handles
TaskHandle_t xMagazineTaskHandle = NULL;
TaskHandle_t xTimerTaskHandle = NULL;
TaskHandle_t xPunchingTaskHandle = NULL;
TaskHandle_t xSortingTaskHandle = NULL;
TaskHandle_t xLcdTaskHandle = NULL;

// Global counter for magazine slots
volatile int magazineCounter = 0;

// Counter for empty slots (to detect full extra revolution with no objects)
volatile int emptySlotCounter = 0;

// Product state
volatile ProductState_t currentProduct = {false, false};

// System state for LCD
volatile SystemState_t systemState = STATE_INIT;
volatile int timerSeconds = 0;  // For LCD to display countdown

// =========================================================
// 3. TASK IMPLEMENTATIONS (Following Flowchart)
// =========================================================

// ---------------------------------------------------------
// LCD TASK - Dedicated task for LCD display (no flickering)
// ---------------------------------------------------------
void LcdTask(void* parameter) {
    Serial.println("LCD: Task started.");
    SystemState_t lastState = STATE_INIT;
    int lastTimerSeconds = -1;
    bool lastBackSensor = false;
    bool lastUpperSensor = false;
    bool lastLowerSensor = false;
    
    for (;;) {
        // Read current sensor states
        bool backSensor = (digitalRead(IR1_RECEIVER_PIN) == HIGH);
        bool upperSensor = (digitalRead(UPPER_RECEIVER_PIN) == HIGH);
        bool lowerSensor = (digitalRead(LOWER_RECEIVER_PIN) == HIGH);
        
        // Only update LCD if something changed
        bool stateChanged = (systemState != lastState) || 
                           (timerSeconds != lastTimerSeconds) ||
                           (backSensor != lastBackSensor) ||
                           (upperSensor != lastUpperSensor) ||
                           (lowerSensor != lastLowerSensor);
        
        if (stateChanged) {
            if (xSemaphoreTake(xLcdMutex, pdMS_TO_TICKS(100)) == pdPASS) {
                lcd.clear();
                vTaskDelay(pdMS_TO_TICKS(10));  // Small delay after clear to prevent artifacts
                
                switch (systemState) {
                    case STATE_INIT:
                        lcd.setCursor(0, 0);
                        lcd.print("Initializing...");
                        break;
                        
                    case STATE_LOADING:
                        lcd.setCursor(0, 0);
                        lcd.print("Load Magazine   ");  // Pad with spaces to clear line
                        lcd.setCursor(0, 1);
                        {
                            int mins = timerSeconds / 60;
                            int secs = timerSeconds % 60;
                            char timeStr[17];
                            snprintf(timeStr, sizeof(timeStr), "Time: %02d:%02d     ", mins, secs);
                            lcd.print(timeStr);
                        }
                        break;
                        
                    case STATE_ROTATING:
                        lcd.setCursor(0, 0);
                        lcd.print("Feeding...      ");  // Pad with spaces
                        lcd.setCursor(0, 1);
                        {
                            char slotStr[17];
                            snprintf(slotStr, sizeof(slotStr), "Slot: %d/%d       ", magazineCounter, MAGAZINE_CAPACITY);
                            lcd.print(slotStr);
                        }
                        break;
                        
                    case STATE_PRODUCT_DETECTED:
                        lcd.setCursor(0, 0);
                        lcd.print("Product Detected");
                        lcd.setCursor(0, 1);
                        lcd.print("Relay: ON       ");  // Pad with spaces
                        break;
                        
                    case STATE_PUNCHING:
                        lcd.setCursor(0, 0);
                        lcd.print("Punching...     ");  // Pad with spaces
                        lcd.setCursor(0, 1);
                        lcd.print("Please wait     ");  // Pad with spaces
                        break;
                        
                    case STATE_SORTING:
                        lcd.setCursor(0, 0);
                        lcd.print(currentProduct.isBlack ? "BLACK           " : "WHITE           ");
                        lcd.setCursor(0, 1);
                        lcd.print(currentProduct.isBase ? "BASE            " : "LID             ");
                        break;
                        
                    case STATE_IDLE:
                    default:
                        lcd.setCursor(0, 0);
                        lcd.print("Ready           ");  // Pad with spaces
                        lcd.setCursor(0, 1);
                        if (backSensor) lcd.print("Back:CUT        ");
                        else lcd.print("Back:CLR        ");
                        break;
                }
                
                xSemaphoreGive(xLcdMutex);
            }
            
            lastState = systemState;
            lastTimerSeconds = timerSeconds;
            lastBackSensor = backSensor;
            lastUpperSensor = upperSensor;
            lastLowerSensor = lowerSensor;
        }
        
        vTaskDelay(pdMS_TO_TICKS(100));  // Update LCD every 100ms max
    }
}

// ---------------------------------------------------------
// MAGAZINE TASK (Priority 4)
// - Rotates disk slot by slot
// - When back sensor reads HIGH: STOP disk, energize relay
// - If full revolution with no products: activate timer for reload
// ---------------------------------------------------------
void MagazineTask(void* parameter) {
    Serial.println("MAGAZINE: Task started.");
    
    for (;;) {
        // Take Magazine semaphore
        if (xSemaphoreTake(xMagazineSemaphore, portMAX_DELAY) == pdPASS) {
            Serial.println("MAGAZINE: Semaphore acquired.");
            
            // Check if we've done a full revolution with no objects found
            if (emptySlotCounter >= MAGAZINE_CAPACITY) {
                Serial.println("MAGAZINE: Full revolution with no objects. Time to reload.");
                systemState = STATE_LOADING;
                
                // Reset counters
                emptySlotCounter = 0;
                magazineCounter = 0;
                
                // Resume TimerTask for reload
                vTaskResume(xTimerTaskHandle);
                // Give TimerTask semaphore
                xSemaphoreGive(xTimerTaskSemaphore);
                // Suspend Magazine task
                vTaskSuspend(NULL);
                continue;
            }
            
            systemState = STATE_ROTATING;
            
            // Rotate stepper motor one slot, checking back sensor during rotation
            Serial.printf("MAGAZINE: Rotating stepper (slot %d, empty count: %d)...\n", 
                         magazineCounter + 1, emptySlotCounter);
            
            digitalWrite(DIR_PIN, HIGH);
            bool objectDetected = false;
            
            for (int i = 0; i < STEPS_PER_SLOT; i++) {
                digitalWrite(STEP_PIN, HIGH);
                ets_delay_us(MICROSECONDS_PER_STEP);
                digitalWrite(STEP_PIN, LOW);
                ets_delay_us(MICROSECONDS_PER_STEP);
                
                // Check back sensor every 50 steps to detect object during rotation
                if (i % 50 == 0) {
                    if (digitalRead(IR1_RECEIVER_PIN) == HIGH) {
                        objectDetected = true;
                        Serial.printf("MAGAZINE: Back sensor HIGH detected at step %d - STOPPING DISK!\n", i);
                        break;  // Stop rotation immediately
                    }
                }
            }
            
            // Increment counter only if we completed the slot
            if (!objectDetected) {
                magazineCounter++;
                if (magazineCounter >= MAGAZINE_CAPACITY) {
                    magazineCounter = 0;  // Reset after full revolution
                }
                Serial.printf("MAGAZINE: Rotation complete. Counter = %d\n", magazineCounter);
            }
            
            // Small delay to let object settle
            vTaskDelay(pdMS_TO_TICKS(200));
            
            // Check if back sensor detects object
            if (objectDetected || digitalRead(IR1_RECEIVER_PIN) == HIGH) {
                Serial.println("MAGAZINE: Object detected! DISK STOPPED.");
                systemState = STATE_PRODUCT_DETECTED;
                
                // Reset empty slot counter (we found an object)
                emptySlotCounter = 0;
                
                // Energize relay to push product
                digitalWrite(PNEUMATIC_RELAY_PIN, LOW);
                Serial.println("MAGAZINE: Relay ENERGIZED - Pushing product.");
                
                // Resume Punching task to wait for lower sensor
                vTaskResume(xPunchingTaskHandle);
                // Give Punching semaphore
                xSemaphoreGive(xPunchingSemaphore);
                // Suspend Magazine task - wait for punching/sorting to complete
                vTaskSuspend(NULL);
            } else {
                // No object detected at this slot
                emptySlotCounter++;
                Serial.printf("MAGAZINE: Back sensor LOW - Slot empty. Empty count = %d\n", emptySlotCounter);
                
                // Give semaphore back to continue rotating
                xSemaphoreGive(xMagazineSemaphore);
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ---------------------------------------------------------
// TIMER TASK (Priority 1)
// - Display 1-minute timer to wait for user to put the parts
// - When time elapsed: counter = 0, resume Magazine
// ---------------------------------------------------------
void TimerTask(void* parameter) {
    Serial.println("TIMER: Task started.");
    
    for (;;) {
        // Take TimerTask semaphore
        if (xSemaphoreTake(xTimerTaskSemaphore, portMAX_DELAY) == pdPASS) {
            Serial.println("TIMER: Semaphore acquired. Starting countdown.");
            systemState = STATE_LOADING;
            
            // Countdown timer
            for (int seconds = TIMER_DURATION_SEC; seconds >= 0; seconds--) {
                timerSeconds = seconds;  // Update for LCD task
                Serial.printf("TIMER: %02d:%02d remaining\n", seconds / 60, seconds % 60);
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            
            Serial.println("TIMER: Time elapsed. Resetting counter.");
            
            // Reset counter to 0
            magazineCounter = 0;
            
            // Resume Magazine task
            vTaskResume(xMagazineTaskHandle);
            // Give Magazine semaphore
            xSemaphoreGive(xMagazineSemaphore);
            // Suspend TimerTask
            vTaskSuspend(NULL);
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ---------------------------------------------------------
// PUNCHING TASK (Priority 3)
// - Relay stays ON until lower sensor reads HIGH (product passing)
// - When lower sensor HIGH: de-energize relay (retract piston)
// - Then proceeds to sorting
// ---------------------------------------------------------
void PunchingTask(void* parameter) {
    Serial.println("PUNCHING: Task started.");
    
    for (;;) {
        // Take Punching semaphore
        if (xSemaphoreTake(xPunchingSemaphore, portMAX_DELAY) == pdPASS) {
            Serial.println("PUNCHING: Semaphore acquired. Relay ON, waiting for lower sensor HIGH.");
            systemState = STATE_PUNCHING;
            
            // Wait for lower sensor to read HIGH (beam blocked = product passing)
            bool lowerHigh = false;
            
            // Poll until lower sensor reads HIGH (product detected)
            while (!lowerHigh) {
                lowerHigh = (digitalRead(LOWER_RECEIVER_PIN) == HIGH);
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            
            Serial.println("PUNCHING: Lower sensor HIGH - Product passing through.");
            
            // De-energize relay when lower sensor reads HIGH (retract piston)
            digitalWrite(PNEUMATIC_RELAY_PIN, HIGH);
            Serial.println("PUNCHING: Relay OFF - Piston retracted.");
            
            // Small delay after de-energizing
            vTaskDelay(pdMS_TO_TICKS(200));
            
            // Resume Sorting task
            Serial.println("PUNCHING: Switching to Sorting.");
            vTaskResume(xSortingTaskHandle);
            // Give Sorting semaphore
            xSemaphoreGive(xSortingSemaphore);
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ---------------------------------------------------------
// SORTING TASK (Priority 2)
// - Wait for lower sensor HIGH, then read IR color sensor
// - Determine black/white from IR color sensor (LOW=white, HIGH=black)
// - Determine base/lid: Lower HIGH only = LID, Both HIGH = BASE
// - Resume Magazine
// ---------------------------------------------------------
void SortingTask(void* parameter) {
    Serial.println("SORTING: Task started.");
    
    for (;;) {
        // Take Sorting semaphore
        if (xSemaphoreTake(xSortingSemaphore, portMAX_DELAY) == pdPASS) {
            Serial.println("SORTING: Semaphore acquired.");
            systemState = STATE_SORTING;
            
            // Suspend Punching task
            vTaskSuspend(xPunchingTaskHandle);
            
            // Reset product state
            currentProduct.isBlack = false;
            currentProduct.isBase = false;
            
            // Lower sensor should already be HIGH at this point
            // Read IR color sensor for black/white (LOW = white, HIGH = black)
            if (digitalRead(IR_COLOR_SENSOR_PIN) == HIGH) {
                currentProduct.isBlack = true;
                Serial.println("SORTING: BLACK product detected.");
            } else {
                currentProduct.isBlack = false;
                Serial.println("SORTING: WHITE product detected.");
            }
            
            // Check upper sensor for base/lid determination
            // Lower HIGH + Upper LOW = LID (only lower blocked)
            // Lower HIGH + Upper HIGH = BASE (both blocked - taller object)
            if (digitalRead(UPPER_RECEIVER_PIN) == HIGH) {
                currentProduct.isBase = true;
                Serial.println("SORTING: BASE detected (both upper and lower HIGH).");
            } else {
                currentProduct.isBase = false;
                Serial.println("SORTING: LID detected (only lower HIGH, upper LOW).");
            }
            
            Serial.printf("SORTING: Product classified - %s %s\n", 
                         currentProduct.isBlack ? "BLACK" : "WHITE",
                         currentProduct.isBase ? "BASE" : "LID");
            
            // ---------------------------------------------------------
            // RELIABLE DATA TRANSMISSION LOOP
            // Retry until robot acknowledges receipt (MSG_ACK)
            // ---------------------------------------------------------
            Serial.println("SORTING: Transmitting data to robot...");
            bool dataDelivered = false;
            
            while (!dataDelivered) {
                // Reset ACK flag before attempt
                lastAckReceived = false;
                
                // Send data (will warn if receiverReady is false, but still send)
                sendPartData(currentProduct.isBlack, currentProduct.isBase);
                
                // Wait for ACK (up to 1 second)
                unsigned long startWait = millis();
                while (millis() - startWait < 1000) {
                    if (lastAckReceived) {
                        dataDelivered = true;
                        break;
                    }
                    vTaskDelay(pdMS_TO_TICKS(50));
                }
                
                if (!dataDelivered) {
                    Serial.println("SORTING: Delivery failed (No ACK or Receiver Busy). Retrying in 2s...");
                    vTaskDelay(pdMS_TO_TICKS(2000));
                }
            }
            Serial.println("SORTING: ✓ Data confirmed delivered.");
            
            // Display result for a moment
            vTaskDelay(pdMS_TO_TICKS(1500));
            
            // Wait for lower sensor to go LOW (product removed by robotic arm)
            Serial.println("SORTING: Waiting for robotic arm to pick up product...");
            while (digitalRead(LOWER_RECEIVER_PIN) == HIGH) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            
            Serial.println("SORTING: Product removed! Lower sensor LOW.");
            vTaskDelay(pdMS_TO_TICKS(200));  // Small delay for stability
            
            // Resume Magazine task
            Serial.println("SORTING: Resuming disk rotation.");
            vTaskResume(xMagazineTaskHandle);
            // Give Magazine semaphore
            xSemaphoreGive(xMagazineSemaphore);
            // Suspend Sorting task
            vTaskSuspend(NULL);
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ---------------------------------------------------------
// ESP-NOW CALLBACK - Called when data is sent
// ---------------------------------------------------------
void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) {
        Serial.println("[ESP-NOW-TX] ✓ Data transmitted successfully");
        lastAckReceived = false;  // Wait for ACK
    } else {
        Serial.println("[ESP-NOW-TX] ✗ Transmission FAILED");
        Serial.println("[ESP-NOW-TX] Check receiver connection\n");
    }
}

// ---------------------------------------------------------
// ESP-NOW RECEIVE CALLBACK - Called when status received from receiver
// ---------------------------------------------------------
void OnDataRecv(const esp_now_recv_info *recv_info, const uint8_t *incomingData, int len) {
    if (len == sizeof(status_message)) {
        status_message msg;
        memcpy(&msg, incomingData, sizeof(msg));
        
        switch (msg.messageType) {
            case MSG_READY:
                receiverReady = true;
                Serial.println("\n[ESP-NOW-RX] ✓✓✓ RECEIVER IS READY ✓✓✓");
                Serial.println("[ESP-NOW-RX] Can now send part data\n");
                break;
                
            case MSG_ACK:
                lastAckReceived = true;
                receiverReady = true; // Ensure we know receiver is ready if they ACKed
                Serial.println("[ESP-NOW-RX] ✓ Receiver acknowledged - part queued\n");
                break;
                
            case MSG_BUSY:
                Serial.println("[ESP-NOW-RX] ⚠ Receiver is BUSY (homing or processing)");
                Serial.println("[ESP-NOW-RX] Will retry automatically...\n");
                receiverReady = false;
                break;
                
            case MSG_ERROR:
                Serial.println("[ESP-NOW-RX] ✗ Receiver reported ERROR\n");
                break;
        }
    }
}

// ---------------------------------------------------------
// SEND PART DATA TO CARTESIAN ROBOT
// ---------------------------------------------------------
void sendPartData(bool isBlack, bool isBase) {
    if (!receiverReady) {
        Serial.println("\n[ESP-NOW-TX] ⚠ WARNING: Receiver not ready yet");
        Serial.println("[ESP-NOW-TX] Waiting for receiver to complete homing...");
        // Will still send, but receiver may reject
    }
    
    espnow_message msg;
    msg.partType = isBase ? 0 : 1;      // 0=BASE, 1=LID
    msg.partColor = isBlack ? 1 : 0;    // 0=WHITE, 1=BLACK
    
    Serial.println("\n[ESP-NOW-TX] ═══════════════════════════════════════════════════");
    Serial.print("[ESP-NOW-TX] Sending: ");
    Serial.print(isBlack ? "BLACK " : "WHITE ");
    Serial.print(isBase ? "BASE" : "LID");
    Serial.print(" | Receiver status: ");
    Serial.println(receiverReady ? "READY" : "NOT READY");
    
    esp_err_t result = esp_now_send(receiverMacAddress, (uint8_t*)&msg, sizeof(msg));
    
    if (result == ESP_OK) {
        Serial.println("[ESP-NOW-TX] Data sent - waiting for acknowledgment...");
    } else {
        Serial.println("[ESP-NOW-TX] ✗ Send error!");
    }
    Serial.println("[ESP-NOW-TX] ═══════════════════════════════════════════════════\n");
}

// ---------------------------------------------------------
// SERIAL MONITOR TASK (Debug output)
// ---------------------------------------------------------
void SerialMonitorTask(void* parameter) {
    Serial.println("MONITOR: Task started.");
    
    for (;;) {
        const char* stateStr;
        switch (systemState) {
            case STATE_INIT: stateStr = "INIT"; break;
            case STATE_LOADING: stateStr = "LOADING"; break;
            case STATE_ROTATING: stateStr = "ROTATING"; break;
            case STATE_PRODUCT_DETECTED: stateStr = "PRODUCT_DETECTED"; break;
            case STATE_PUNCHING: stateStr = "PUNCHING"; break;
            case STATE_SORTING: stateStr = "SORTING"; break;
            case STATE_IDLE: stateStr = "IDLE"; break;
            default: stateStr = "UNKNOWN"; break;
        }
        
        Serial.printf("\n--- System Status ---\n");
        Serial.printf("System State:     %s\n", stateStr);
        Serial.printf("Magazine Counter: %d / %d\n", magazineCounter, MAGAZINE_CAPACITY);
        Serial.printf("Empty Slot Count: %d / %d\n", emptySlotCounter, MAGAZINE_CAPACITY);
        Serial.printf("Back Sensor(IR1): %s\n", digitalRead(IR1_RECEIVER_PIN) == HIGH ? "HIGH (Object)" : "LOW (Empty)");
        Serial.printf("Lower Receiver:   %s\n", digitalRead(LOWER_RECEIVER_PIN) == HIGH ? "HIGH (Blocked)" : "LOW (Clear)");
        Serial.printf("Upper Receiver:   %s\n", digitalRead(UPPER_RECEIVER_PIN) == HIGH ? "HIGH (Blocked)" : "LOW (Clear)");
        Serial.printf("IR Color Sensor:  %s\n", digitalRead(IR_COLOR_SENSOR_PIN) == HIGH ? "BLACK" : "WHITE");
        Serial.printf("Pneumatic Relay:  %s\n", digitalRead(PNEUMATIC_RELAY_PIN) == LOW ? "ON" : "OFF");
        Serial.printf("Current Product:  %s %s\n", 
                     currentProduct.isBlack ? "BLACK" : "WHITE",
                     currentProduct.isBase ? "BASE" : "LID");
        Serial.println("---------------------");
        
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

// =========================================================
// 4. ARDUINO SETUP AND LOOP
// =========================================================

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Starting RTOS Magazine Sorting System...");
    
    // ========== ESP-NOW INITIALIZATION ==========
    Serial.println("Initializing ESP-NOW...");
    
    // Set device as WiFi Station
    WiFi.mode(WIFI_STA);
    
    // Print MAC address for reference
    Serial.print("Sender MAC Address: ");
    Serial.println(WiFi.macAddress());
    Serial.print("Receiver MAC Address: 5C:01:3B:34:56:80\n");
    
    // Initialize ESP-NOW
    if (esp_now_init() != ESP_OK) {
        Serial.println("✗ ERROR: ESP-NOW init failed!");
        Serial.println("System will continue without wireless transmission...");
    } else {
        Serial.println("✓ ESP-NOW initialized successfully");
        
        // Register send callback
        esp_now_register_send_cb(OnDataSent);
        
        // Register receive callback (for status messages from receiver)
        esp_now_register_recv_cb(OnDataRecv);
        Serial.println("✓ Receive callback registered (awaiting READY signal from receiver)");
        
        // Register peer (Receiver ESP)
        esp_now_peer_info_t peerInfo;
        memset(&peerInfo, 0, sizeof(peerInfo));
        memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
        peerInfo.channel = 0;
        peerInfo.encrypt = false;
        
        if (esp_now_add_peer(&peerInfo) != ESP_OK) {
            Serial.println("✗ Failed to add peer!");
        } else {
            Serial.println("✓ Receiver peer added");
            Serial.println("Waiting for receiver to complete homing and send READY signal...\n");
        }
    }

    // Initialize I2C and LCD
    Wire.begin(SDA_PIN, SCL_PIN);
    // Initialize LCD with proper delays to prevent random characters
    delay(100);  // Allow I2C to stabilize
    lcd.init();
    delay(50);
    lcd.backlight();
    delay(50);
    lcd.clear();
    delay(50);
    lcd.setCursor(0, 0);
    lcd.print("Initializing...");
    delay(100);
    Serial.println("LCD initialized on GPIO 21(SDA) and 22(SCL)");

    // Stepper Motor pins
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    digitalWrite(DIR_PIN, HIGH);

    // Laser emitters (power on)
    pinMode(UPPER_EMITTER_PIN, OUTPUT);
    pinMode(IR1_EMITTER_PIN, OUTPUT);
    pinMode(LOWER_EMITTER_PIN, OUTPUT);
    digitalWrite(UPPER_EMITTER_PIN, HIGH);
    digitalWrite(IR1_EMITTER_PIN, HIGH);
    digitalWrite(LOWER_EMITTER_PIN, HIGH);

    // Receivers as INPUT_PULLUP (active LOW)
    pinMode(LOWER_RECEIVER_PIN, INPUT_PULLUP);
    pinMode(IR1_RECEIVER_PIN, INPUT_PULLUP);
    pinMode(UPPER_RECEIVER_PIN, INPUT_PULLUP);
    pinMode(IR_COLOR_SENSOR_PIN, INPUT_PULLUP);
    
    // Enable ESP32 pull-up resistors explicitly for reliability
    gpio_pullup_en((gpio_num_t)LOWER_RECEIVER_PIN);
    gpio_pullup_en((gpio_num_t)IR1_RECEIVER_PIN);
    gpio_pullup_en((gpio_num_t)UPPER_RECEIVER_PIN);
    gpio_pullup_en((gpio_num_t)IR_COLOR_SENSOR_PIN);

    // Pneumatic relay pin
    pinMode(PNEUMATIC_RELAY_PIN, OUTPUT);
    digitalWrite(PNEUMATIC_RELAY_PIN, HIGH); // Start with relay OFF (HIGH = OFF)

    // ---------------------------------------------------------
    // Create semaphores (as per flowchart)
    // ---------------------------------------------------------
    xMagazineSemaphore = xSemaphoreCreateBinary();
    xTimerTaskSemaphore = xSemaphoreCreateBinary();
    xPunchingSemaphore = xSemaphoreCreateBinary();
    xSortingSemaphore = xSemaphoreCreateBinary();
    xLcdMutex = xSemaphoreCreateMutex();  // Mutex for LCD access
    
    if (xMagazineSemaphore == NULL || xTimerTaskSemaphore == NULL || 
        xPunchingSemaphore == NULL || xSortingSemaphore == NULL ||
        xLcdMutex == NULL) {
        Serial.println("ERROR: Failed to create semaphores!");
        lcd.clear();
        lcd.print("Semaphore Error!");
        for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); }
    }
    Serial.println("Semaphores created successfully.");

    // ---------------------------------------------------------
    // Create tasks with priorities as per flowchart:
    // Magazine: Priority 4 (highest)
    // Punching: Priority 3
    // Sorting:  Priority 2
    // Timer:    Priority 1 (lowest)
    // LCD:      Priority 1 (display)
    // Monitor:  Priority 1 (debug)
    // ---------------------------------------------------------
    xTaskCreate(MagazineTask,  "Magazine", 4096, NULL, 4, &xMagazineTaskHandle);
    xTaskCreate(PunchingTask,  "Punching", 4096, NULL, 3, &xPunchingTaskHandle);
    xTaskCreate(SortingTask,   "Sorting",  4096, NULL, 2, &xSortingTaskHandle);
    xTaskCreate(TimerTask,     "Timer",    4096, NULL, 1, &xTimerTaskHandle);
    xTaskCreate(LcdTask,       "LCD",      2048, NULL, 1, &xLcdTaskHandle);
    xTaskCreate(SerialMonitorTask, "Monitor", 3072, NULL, 1, NULL);

    Serial.println("Tasks created successfully.");

    // ---------------------------------------------------------
    // Initial state:
    // - Suspend all tasks except Magazine
    // - Start with Magazine task (disk rotation)
    // ---------------------------------------------------------
    
    // Suspend all main tasks initially
    vTaskSuspend(xMagazineTaskHandle);
    vTaskSuspend(xPunchingTaskHandle);
    vTaskSuspend(xSortingTaskHandle);
    vTaskSuspend(xTimerTaskHandle);
    
    Serial.println("All tasks suspended.");
    
    // Start with Timer task for initial 20-second loading period
    vTaskResume(xTimerTaskHandle);
    xSemaphoreGive(xTimerTaskSemaphore);
    
    Serial.println("TimerTask resumed for initial loading period. System ready.");
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("System Ready");
    lcd.setCursor(0, 1);
    lcd.print("Starting...");
    
    delay(1000);
}

void loop() {
    // Empty: program runs entirely in RTOS tasks
}
