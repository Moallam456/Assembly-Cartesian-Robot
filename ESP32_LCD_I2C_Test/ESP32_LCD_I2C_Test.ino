#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// I2C pins for ESP32
#define SDA_PIN 21
#define SCL_PIN 22

// LCD address (default is 0x27, change if your LCD uses a different address)
#define LCD_ADDRESS 0x27
#define LCD_COLUMNS 16
#define LCD_ROWS 2

// Create LCD object
LiquidCrystal_I2C lcd(LCD_ADDRESS, LCD_COLUMNS, LCD_ROWS);

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("Starting ESP32 LCD I2C Test...");
  
  // Initialize I2C on specified pins
  Wire.begin(SDA_PIN, SCL_PIN);
  
  // Initialize LCD
  lcd.init();
  lcd.backlight(); // Turn on backlight
  
  Serial.println("LCD initialized successfully!");
  
  // Clear and display initial message
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("ESP32 LCD Test");
  lcd.setCursor(0, 1);
  lcd.print("I2C Connected!");
  
  Serial.println("Initial message displayed on LCD");
  delay(3000);
}

void loop() {
  // Display current time/counter
  static unsigned long startTime = millis();
  unsigned long elapsedSeconds = (millis() - startTime) / 1000;
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Time: ");
  lcd.print(elapsedSeconds);
  lcd.print("s");
  
  lcd.setCursor(0, 1);
  lcd.print("Status: OK");
  
  Serial.print("Elapsed time: ");
  Serial.print(elapsedSeconds);
  Serial.println(" seconds");
  
  delay(1000);
}
