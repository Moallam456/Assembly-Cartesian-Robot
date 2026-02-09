// ===== PIN DEFINITIONS =====

// Laser Receivers (ACTIVE LOW)
#define LOWER_RECEIVER_PIN 32
#define BACK_RECEIVER_PIN 33
#define UPPER_RECEIVER_PIN 34

// Laser Emitters
#define UPPER_EMITTER_PIN 25
#define BACK_EMITTER_PIN 26
#define LOWER_EMITTER_PIN 27

// IR Sensor (White object detection)
#define IR_SENSOR_PIN 35



void setup() {
  Serial.begin(115200);

  // Laser receivers
  pinMode(LOWER_RECEIVER_PIN, INPUT);
  pinMode(LOWER_RECEIVER_PIN, INPUT_PULLUP);
  pinMode(BACK_RECEIVER_PIN, INPUT);
  pinMode(BACK_RECEIVER_PIN, INPUT_PULLUP);
  pinMode(UPPER_RECEIVER_PIN, INPUT);
  pinMode(UPPER_RECEIVER_PIN, INPUT_PULLUP);

  // Laser emitters
  pinMode(UPPER_EMITTER_PIN, OUTPUT);
  pinMode(BACK_EMITTER_PIN, OUTPUT);
  pinMode(LOWER_EMITTER_PIN, OUTPUT);

  // IR Sensor
  pinMode(IR_SENSOR_PIN, INPUT);

  // Turn ON all laser emitters
  digitalWrite(UPPER_EMITTER_PIN, HIGH);
  digitalWrite(BACK_EMITTER_PIN, HIGH);
  digitalWrite(LOWER_EMITTER_PIN, HIGH);

  Serial.println("Multi-laser");
}



void loop() {

  // === Read Laser Receivers (ACTIVE LOW) ===
  int laser1 = digitalRead(LOWER_RECEIVER_PIN);
  int laser2 = digitalRead(BACK_RECEIVER_PIN);
  int laser3 = digitalRead(UPPER_RECEIVER_PIN);

  // === Read IR Sensor ===
  int irState = digitalRead(IR_SENSOR_PIN);

  // === Print Laser Status ===
  Serial.println("Laser 1: ");
  Serial.println(laser1 == LOW ? "✓ Laser detected" : "✗ No laser");

  Serial.println(" | Laser 2: ");
  Serial.println(laser2 == LOW ? "✓ Laser detected" : "✗ No laser");

  Serial.println(" | Laser 3: ");
  Serial.println(laser3 == LOW ? "✓ Laser detected" : "✗ No laser");

  // === Print IR Sensor Status ===
  Serial.print(" | IR Sensor: ");
  if (irState == LOW) {
    Serial.println("White detected ✓");
  } else {
    Serial.println("No white ✗");
  }

  delay(200);
}