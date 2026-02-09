#include "Adafruit_VL53L0X.h"

Adafruit_VL53L0X lox = Adafruit_VL53L0X();

// Moving average filter variables
const int numReadings = 5;
int readings[numReadings] = {0};
int readIndex = 0;
long total = 0;
bool bufferFilled = false;

void setup() {
  Serial.begin(115200);
  Serial.println("Adafruit VL53L0X test");
  
  if (!lox.begin()) {
    Serial.println(F("Failed to boot VL53L0X"));
    while (1);
  }
  
  // Set high accuracy mode for more stable readings
  lox.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_ACCURACY);
  
  Serial.println(F("VL53L0X API Simple Ranging example\n\n"));
}

void loop() {
  VL53L0X_RangingMeasurementData_t measure;

  lox.rangingTest(&measure, false); 
  
  if (measure.RangeStatus != 4) { // Status 4 is valid range
    // Apply moving average filter
    total = total - readings[readIndex];
    readings[readIndex] = measure.RangeMilliMeter;
    total = total + readings[readIndex];
    readIndex = (readIndex + 1) % numReadings;
    
    if (readIndex == 0) bufferFilled = true;
    
    int average;
    if (bufferFilled) {
      average = total / numReadings;
    } else {
      average = total / readIndex; // Use available readings until buffer is full
    }
    
    Serial.print("Distance (mm): ");
    Serial.println(average);
  } else {
    Serial.println("Out of range");
  }
  
  delay(100);
}