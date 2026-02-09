#include <Arduino.h>

// ================= HARDWARE CONFIGURATION =================
#define X_STEP_PIN   12
#define X_DIR_PIN    14
#define X_LIMIT_PIN  17    // Active-LOW limit switchgo


#define STEP_DELAY_US 100  // Step pulse delay

// ================= LEAD SCREW SPECS =================
#define LEAD_SCREW_PITCH_MM   2.0
#define LEAD_SCREW_STARTS     4
#define LEAD_SCREW_LEAD_MM    (LEAD_SCREW_PITCH_MM * LEAD_SCREW_STARTS)  // 8mm per revolution
#define STEPS_PER_REVOLUTION  3200
#define STEPS_PER_MM          (STEPS_PER_REVOLUTION / LEAD_SCREW_LEAD_MM)  // 400 steps/mm

// ================= STORAGE ARRAYS =================
// 0 = empty, 1 = occupied
int black_storage[4];
int white_storage[4];
int black_assembled[4];
int white_assembled[4];

int temp_lid_storage[8];
int temp_lid_color[8]; // BLACK=0, WHITE=1

// ================= DISTANCES AND POSITIONS =================
float pickup_position = 355.71;

// Your order: [122.915, 187.915, 122.915, 187.915]
float black_slot_offsets[4] = {122.915, 187.915, 122.915, 187.915};
float white_slot_offsets[4] = {122.915, 187.915, 122.915, 187.915};
float temp_slot_offsets[8]  = {283.040, 283.040, 283.040, 283.040,
                               343.040, 343.040, 343.040, 343.040};

enum Color { BLACK, WHITE };
struct Product {
  bool isLid;
  Color color;
};

// ================= POSITION TRACKING =================
float current_position = 0.0;

// ================= HELPERS =================
float fromPickupOffsetToAbsolute(float offset_mm) {
  // Offsets are measured from pickup, opposite direction
  return pickup_position - offset_mm;
}

void debugPos(const char* label, float target) {
  Serial.print(label);
  Serial.print(": target abs = ");
  Serial.print(target);
  Serial.print(" mm, current = ");
  Serial.print(current_position);
  Serial.println(" mm");
}

// ================= MOVEMENT FUNCTION =================
void moveXTo(float target_mm) {
  float delta = target_mm - current_position;
  bool forward = (delta >= 0);
  if (delta < 0) delta = -delta;

  uint32_t steps_to_move = (uint32_t)(delta * STEPS_PER_MM);

  Serial.print("Moving X axis from ");
  Serial.print(current_position);
  Serial.print(" mm to ");
  Serial.print(target_mm);
  Serial.print(" mm (");
  Serial.print(steps_to_move);
  Serial.println(" steps)");

  digitalWrite(X_DIR_PIN, forward ? LOW : HIGH);

  for (uint32_t i = 0; i < steps_to_move; i++) {
    digitalWrite(X_STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }

  current_position = target_mm;
  Serial.println("✅ Movement finished");
}

// ================= PAUSE FUNCTION =================
void waitForGo() {
  Serial.println("⏸ Paused. Type 'go' and press Enter to continue...");
  String input;
  while (true) {
    while (Serial.available() == 0) {}
    input = Serial.readStringUntil('\n');
    input.trim();
    if (input.equalsIgnoreCase("go")) {
      Serial.println("▶ Continuing...");
      break;
    } else {
      Serial.println("⚠️ Invalid input. Please type 'go' to continue.");
    }
  }
}

// ================= STORAGE LOGIC =================
void placeBase(Product p) {
  int* storage   = (p.color == BLACK) ? black_storage : white_storage;
  int* assembled = (p.color == BLACK) ? black_assembled : white_assembled;
  float* offsets = (p.color == BLACK) ? black_slot_offsets : white_slot_offsets;

  // Pre-check: is there a matching lid in the correct temp segment?
  int segStart = (p.color == BLACK) ? 0 : 4;
  int segEnd   = (p.color == BLACK) ? 4 : 8;
  int lidIndex = -1;
  for (int t = segStart; t < segEnd; t++) {
    if (temp_lid_storage[t] == 1 && temp_lid_color[t] == p.color) {
      lidIndex = t; // pick the first matching lid in segment
      break;
    }
  }

  // Find first empty base slot
  for (int i = 0; i < 4; i++) {
    if (storage[i] == 0) {
      float base_abs = fromPickupOffsetToAbsolute(offsets[i]);
      storage[i] = 1;
      assembled[i] = 0;

      Serial.print("Place base color ");
      Serial.print(p.color == BLACK ? "BLACK" : "WHITE");
      Serial.print(" in slot ");
      Serial.println(i);
      debugPos("Base slot", base_abs);

      // 1) Place base
      moveXTo(base_abs);

      if (lidIndex != -1) {
        // Matching lid exists in temp:
        // 2) Pause at base (inspection)
        waitForGo();

        // 3) Go directly to temp lid (do not return to pickup)
        float temp_abs = fromPickupOffsetToAbsolute(temp_slot_offsets[lidIndex]);
        Serial.print("Go to matching lid in temp slot ");
        Serial.println(lidIndex);
        debugPos("Temp lid", temp_abs);
        moveXTo(temp_abs);

        // 4) Pause at temp lid
        waitForGo();

        // Mark lid removed from temp
        temp_lid_storage[lidIndex] = 0;

        // 5) Return to the same base to assemble
        moveXTo(base_abs);
        assembled[i] = 1;
        Serial.print("✅ Assembled base+lid at slot ");
        Serial.println(i);

        // 6) Pause at assembled base
        waitForGo();

        // 7) Return to pickup to start next sort
        moveXTo(pickup_position);
      } else {
        // No matching lid available:
        // Pause at base, then return to pickup
        waitForGo();
        moveXTo(pickup_position);
      }
      return;
    }
  }

  Serial.println("⚠️ No empty slot for base");
}

void placeLid(Product p) {
  int* storage   = (p.color == BLACK) ? black_storage : white_storage;
  int* assembled = (p.color == BLACK) ? black_assembled : white_assembled;
  float* offsets = (p.color == BLACK) ? black_slot_offsets : white_slot_offsets;

  // Try to place on first base of same color that is present and not assembled
  for (int i = 0; i < 4; i++) {
    if (storage[i] == 1 && assembled[i] == 0) {
      float abs_target = fromPickupOffsetToAbsolute(offsets[i]);
      Serial.print("Place lid color ");
      Serial.print(p.color == BLACK ? "BLACK" : "WHITE");
      Serial.print(" on base slot ");
      Serial.println(i);
      debugPos("Place lid on base slot", abs_target);

      moveXTo(abs_target);
      assembled[i] = 1;

      waitForGo();
      moveXTo(pickup_position);
      return;
    }
  }

  // Otherwise store lid temporarily in the correct segment
  int startIndex = (p.color == BLACK) ? 0 : 4;
  int endIndex   = (p.color == BLACK) ? 4 : 8;

  for (int t = startIndex; t < endIndex; t++) {
    if (temp_lid_storage[t] == 0) {
      temp_lid_storage[t] = 1;
      temp_lid_color[t]   = p.color;
      float temp_abs      = fromPickupOffsetToAbsolute(temp_slot_offsets[t]);

      Serial.print("Stored lid temporarily in slot ");
      Serial.println(t);
      debugPos("Temp store lid", temp_abs);

      moveXTo(temp_abs);
      waitForGo();
      moveXTo(pickup_position);
      return;
    }
  }

  Serial.println("⚠️ No space for lid in temporary storage for this color");
}

// ================= PRODUCT PROCESSING =================
void processProduct(Product p) {
  if (!p.isLid) {
    placeBase(p);
  } else {
    placeLid(p);
  }
}

// ================= INTERACTIVE INPUT (VALIDATED) =================
Product getProductFromSerial() {
  Product p;
  String input;

  // Wait for type
  Serial.println("Enter product type (lid/base): ");
  while (true) {
    while (Serial.available() == 0) {}
    input = Serial.readStringUntil('\n');
    input.trim();
    if (input.equalsIgnoreCase("lid") || input.equalsIgnoreCase("base")) {
      p.isLid = (input.equalsIgnoreCase("lid"));
      break;
    } else {
      Serial.println("⚠️ Invalid input. Please enter 'lid' or 'base': ");
    }
  }

  // Wait for color
  Serial.println("Enter product color (black/white): ");
  while (true) {
    while (Serial.available() == 0) {}
    input = Serial.readStringUntil('\n');
    input.trim();
    if (input.equalsIgnoreCase("black") || input.equalsIgnoreCase("white")) {
      p.color = (input.equalsIgnoreCase("black")) ? BLACK : WHITE;
      break;
    } else {
      Serial.println("⚠️ Invalid input. Please enter 'black' or 'white': ");
    }
  }

  // Echo for confirmation
  Serial.print("You entered: ");
  Serial.print(p.isLid ? "lid" : "base");
  Serial.print(", ");
  Serial.println(p.color == BLACK ? "black" : "white");

  return p;
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);

  // Explicitly reset arrays at startup
  for (int i = 0; i < 4; i++) {
    black_storage[i]   = 0;
    white_storage[i]   = 0;
    black_assembled[i] = 0;
    white_assembled[i] = 0;
  }
  for (int i = 0; i < 8; i++) {
    temp_lid_storage[i] = 0;
    temp_lid_color[i]   = 0;
  }

  pinMode(X_STEP_PIN, OUTPUT);
  pinMode(X_DIR_PIN, OUTPUT);
  pinMode(X_LIMIT_PIN, INPUT_PULLUP);

  // HOMING (toward limit switch)
  Serial.println("Homing X...");
  digitalWrite(X_DIR_PIN, HIGH);   // set direction toward home/limit
  while (digitalRead(X_LIMIT_PIN) == HIGH) {
    digitalWrite(X_STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(X_STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
  Serial.println("X homed");
  delay(500);

  current_position = 0.0;  // origin at home

  // Move to pickup position (away from home)
  moveXTo(pickup_position);
  Serial.println("✅ At pickup position. Waiting for product details...");
}

// ================= LOOP =================
void loop() {
  Product p = getProductFromSerial();  // waits for validated inputs
  processProduct(p);                   // execute sorting/assembly flow
}