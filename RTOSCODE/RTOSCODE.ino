#define RELAY 23

void setup() {
  pinMode(RELAY, OUTPUT);
  digitalWrite(RELAY, HIGH);  // relay OFF at start
}

void loop() {
  digitalWrite(RELAY, LOW);   // relay ON
  delay(1000);

  digitalWrite(RELAY, HIGH);  // relay OFF
  delay(1000);
}