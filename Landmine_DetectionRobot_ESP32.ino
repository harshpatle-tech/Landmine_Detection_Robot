// ====== Includes ======
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include "BluetoothSerial.h"

// ====== LCD configuration ======
LiquidCrystal_I2C lcd(0x27, 16, 2);  // Change 0x27 to 0x3F if needed

// ====== Bluetooth ======
BluetoothSerial SerialBT;            // Bluetooth SPP

// ====== Pin Definitions ======
// Motor driver (2 DC motors, differential drive)
const int IN1 = 26;      // Left motor
const int IN2 = 25;
const int IN3 = 33;      // Right motor
const int IN4 = 32;

const int SERVO_PIN = 14;

// Metal detector signal from buzzer (through voltage divider)
// Buzzer + (0/5V) -> 1k -> GPIO34 -> 2k -> GND
const int METAL_PIN = 34;                // input-only pin, safe as sensor input
const int METAL_ACTIVE_LEVEL = HIGH;     // line goes HIGH when buzzer is ON

// Robot's own buzzer & relay
const int BUZZER_PIN = 15;  // Active HIGH buzzer
const int RELAY_PIN  = 5;   // Pump relay control

// ====== Relay logic levels ======
// Your relay is active-LOW, so:
const int RELAY_ON_LEVEL  = LOW;   // drive LOW to turn relay ON
const int RELAY_OFF_LEVEL = HIGH;  // drive HIGH to turn relay OFF

// ====== Servo sweeping parameters ======
Servo scanServo;
int servoAngle = 0;
int servoDir   = 1;        // +1 or -1
const int SERVO_MIN_ANGLE = 0;
const int SERVO_MAX_ANGLE = 180;
unsigned long lastServoUpdate = 0;
const unsigned long SERVO_INTERVAL = 30; // ms between each 1° step

// ====== State ======
enum RobotState { NORMAL, ALERT };
RobotState state = NORMAL;

// Current Bluetooth command
char currentCommand = 'S'; // Start stopped

// ====== Function Declarations ======
void updateServoSweep();
void handleBluetooth();
void handleMotors();
void stopRobot();
void forward();
void backward();
void turnLeft();
void turnRight();
void checkMetal();
void handleDetection();
void showIdleScreen();
void lcdPrintTwoLines(const char* line1, const char* line2);

// =======================================================
//      Helper: print to LCD *and* Serial Monitor
// =======================================================
void lcdPrintTwoLines(const char* line1, const char* line2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);

  Serial.println("LCD:");
  Serial.println(line1);
  Serial.println(line2);
}

// =======================================================
//                    SETUP
// =======================================================
void setup() {
  // Serial for debugging
  Serial.begin(115200);

  // I2C for ESP32 (SDA=21, SCL=22)
  Wire.begin(21, 22);

  // Init LCD
  lcd.init();
  lcd.backlight();
  lcdPrintTwoLines("Landmine", "Detection Robot");

  // Init Bluetooth
  SerialBT.begin("LandmineRobot"); // Name shown on phone
  Serial.println("Bluetooth started as 'LandmineRobot'");

  // Motor pins
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopRobot();

  // Buzzer & relay
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF_LEVEL); // ensure relay is OFF at start

  // Metal detector input from buzzer via divider (GPIO34)
  pinMode(METAL_PIN, INPUT);   // divider provides pulldown via R2

  // Servo
  scanServo.attach(SERVO_PIN);
  scanServo.write(servoAngle); // start at 0°

  delay(2000); // Show startup message for a moment
  showIdleScreen();
}

// =======================================================
//                    MAIN LOOP
// =======================================================
void loop() {
  handleBluetooth(); // Read commands from phone

  if (state == NORMAL) {
    // Normal operation: obey user commands + sweep servo
    handleMotors();
    updateServoSweep();
  }
  // In ALERT state, robot & servo are held; nothing here

  // Always check metal detector
  checkMetal();
}

// =======================================================
//              SERVO SWEEP (non-blocking)
// =======================================================
void updateServoSweep() {
  unsigned long now = millis();
  if (now - lastServoUpdate >= SERVO_INTERVAL) {
    lastServoUpdate = now;

    servoAngle += servoDir;
    if (servoAngle >= SERVO_MAX_ANGLE) {
      servoAngle = SERVO_MAX_ANGLE;
      servoDir = -1;
    } else if (servoAngle <= SERVO_MIN_ANGLE) {
      servoAngle = SERVO_MIN_ANGLE;
      servoDir = 1;
    }

    scanServo.write(servoAngle);
  }
}

// =======================================================
//              BLUETOOTH HANDLING
// =======================================================
void handleBluetooth() {
  while (SerialBT.available()) {
    char c = SerialBT.read();
    currentCommand = c;
    Serial.print("BT cmd: ");
    Serial.println(c);
  }
}

// =======================================================
//              MOTOR CONTROL
// =======================================================
void handleMotors() {
  switch (currentCommand) {
    case 'F':
    case 'f':
      forward();
      break;
    case 'B':
    case 'b':
      backward();
      break;
    case 'L':
    case 'l':
      turnLeft();
      break;
    case 'R':
    case 'r':
      turnRight();
      break;
    case 'S':
    case 's':
    default:
      stopRobot();
      break;
  }
}

void stopRobot() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void forward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void backward() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turnLeft() {
  // Left motor backward, right motor forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  // Left motor forward, right motor backward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

// =======================================================
//              METAL DETECTION & ALERT
// =======================================================
void checkMetal() {
  int metalSignal = digitalRead(METAL_PIN);

  // Line goes HIGH when metal detector buzzer is active
  if (state == NORMAL && metalSignal == METAL_ACTIVE_LEVEL) {
    handleDetection();
  }
}

void handleDetection() {
  state = ALERT;
  Serial.println("Metal detected! Entering ALERT state.");

  // Stop robot and hold servo at current angle
  stopRobot();

  // LCD + Serial message
  lcdPrintTwoLines("Landmine", "Detected!!");

  // Robot's buzzer for 4 seconds
  digitalWrite(BUZZER_PIN, HIGH);
  delay(4000);
  digitalWrite(BUZZER_PIN, LOW);

  // Pump ON via relay for 3 seconds (active-LOW)
  Serial.println("Relay ON (pump)");
  digitalWrite(RELAY_PIN, RELAY_ON_LEVEL);   // LOW for ON
  delay(3000);
  digitalWrite(RELAY_PIN, RELAY_OFF_LEVEL);  // HIGH for OFF
  Serial.println("Relay OFF (pump)");

  // Return to idle screen and resume scanning
  showIdleScreen();
  state = NORMAL;
  Serial.println("Back to NORMAL state.");
}

// =======================================================
//              LCD SCREENS
// =======================================================
void showIdleScreen() {
  lcdPrintTwoLines("Landmine Robot", "Ready & Scanning");
}