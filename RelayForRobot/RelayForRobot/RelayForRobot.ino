#define RELAYsuction 2
#define RELAYValve1  19
#define RELAYValve2  18

void setup() {
  pinMode(RELAYsuction, OUTPUT);
  digitalWrite(RELAYsuction, HIGH);  // relay OFF at start

  //pinMode(RELAYValve1, OUTPUT);
  //digitalWrite(RELAYValve1, HIGH);  // relay OFF at start

    //pinMode(RELAYValve2, OUTPUT);
  //digitalWrite(RELAYValve2, HIGH);  // relay OFF at start
}

void loop() {
  digitalWrite(RELAYsuction, LOW);   // relay ON
  delay(10000);

  digitalWrite(RELAYsuction, HIGH);  // relay OFF
  delay(1000);

  //digitalWrite(RELAYValve1, LOW);   // relay ON
  //delay(1000);

  //digitalWrite(RELAYValve1, HIGH);  // relay OFF
  //delay(1000);

  //digitalWrite(RELAYValve2, LOW);   // relay ON
  //delay(1000);

  //digitalWrite(RELAYValve2, HIGH);  // relay OFF
  //delay(1000);
}