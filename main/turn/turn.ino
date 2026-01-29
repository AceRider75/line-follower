// ===== SHARP TURN TEST CODE =====
// Motor Driver Pins (L298N)
const int ENA = 9;
const int IN1 = 3;
const int IN2 = 4;
const int ENB = 5;
const int IN3 = 6;
const int IN4 = 7;


const int BASE_SPEED = 160;
const int MAX_SPEED = 255;
const int TURN_DURATION = 600;  // milliseconds
const int FORWARD_DURATION = 1500;  // milliseconds
const int PAUSE_DURATION = 1000;  // milliseconds

void setup() {
  Serial.begin(9600);

  // Configure motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();
  
  Serial.println("===================================");
  Serial.println("  SHARP TURN TEST - NO SENSORS");
  Serial.println("===================================");
  Serial.println("Starting in 3 seconds...");
  Serial.println("PLACE ROBOT ON GROUND!");
  delay(3000);
  
  runTurnTests();
  
  Serial.println("\n===================================");
  Serial.println("  ALL TESTS COMPLETE");
  Serial.println("===================================");
}

void loop() {
  // Test runs once in setup, then stops
}

void runTurnTests() {
  // ====== BASE SPEED TESTS ======
  Serial.println("\n========== BASE SPEED TESTS (160) ==========");
  
  // Test 1: Base speed right turn
  Serial.println("\n[TEST 1] Base Speed + Sharp RIGHT Turn");
  goForward(BASE_SPEED, FORWARD_DURATION);
  sharpRightTurn(BASE_SPEED, TURN_DURATION);
  goForward(BASE_SPEED, FORWARD_DURATION);
  stopAndPause();
  
  // Test 2: Base speed left turn
  Serial.println("\n[TEST 2] Base Speed + Sharp LEFT Turn");
  goForward(BASE_SPEED, FORWARD_DURATION);
  sharpLeftTurn(BASE_SPEED, TURN_DURATION);
  goForward(BASE_SPEED, FORWARD_DURATION);
  stopAndPause();
  
  // ====== MAX SPEED TESTS ======
  Serial.println("\n========== MAX SPEED TESTS (255) ==========");
  
  // Test 3: Max speed right turn
  Serial.println("\n[TEST 3] Max Speed + Sharp RIGHT Turn");
  goForward(MAX_SPEED, FORWARD_DURATION);
  sharpRightTurn(MAX_SPEED, TURN_DURATION);
  goForward(MAX_SPEED, FORWARD_DURATION);
  stopAndPause();
  
  // Test 4: Max speed left turn
  Serial.println("\n[TEST 4] Max Speed + Sharp LEFT Turn");
  goForward(MAX_SPEED, FORWARD_DURATION);
  sharpLeftTurn(MAX_SPEED, TURN_DURATION);
  goForward(MAX_SPEED, FORWARD_DURATION);
  stopAndPause();
}

void goForward(int speed, int duration) {
  Serial.print("  → Going FORWARD at speed ");
  Serial.print(speed);
  Serial.print(" for ");
  Serial.print(duration);
  Serial.println(" ms");
  
  setMotorSpeed(speed, speed);
  
  unsigned long startTime = millis();
  while (millis() - startTime < duration) {
    printMotorStatus("FORWARD", speed, speed);
    delay(100);
  }
}

void sharpRightTurn(int baseSpeed, int duration) {
  Serial.print("  → Turning SHARP RIGHT for ");
  Serial.print(duration);
  Serial.println(" ms");
  Serial.println("     (Right motor slower, Left motor faster)");
  
  // Right turn: slow down right motor, speed up left motor
  int leftSpeed = constrain(baseSpeed * 1.2, 0, 255);
  int rightSpeed = constrain(baseSpeed * 0.3, 0, 255);
  
  setMotorSpeed(leftSpeed, rightSpeed);
  
  unsigned long startTime = millis();
  while (millis() - startTime < duration) {
    printMotorStatus("TURN-RIGHT", leftSpeed, rightSpeed);
    delay(100);
  }
}

void sharpLeftTurn(int baseSpeed, int duration) {
  Serial.print("  → Turning SHARP LEFT for ");
  Serial.print(duration);
  Serial.println(" ms");
  Serial.println("     (Left motor slower, Right motor faster)");
  
  // Left turn: slow down left motor, speed up right motor
  int leftSpeed = constrain(baseSpeed * 0.3, 0, 255);
  int rightSpeed = constrain(baseSpeed * 1.2, 0, 255);
  
  setMotorSpeed(leftSpeed, rightSpeed);
  
  unsigned long startTime = millis();
  while (millis() - startTime < duration) {
    printMotorStatus("TURN-LEFT", leftSpeed, rightSpeed);
    delay(100);
  }
}

void stopAndPause() {
  Serial.println("  → STOPPING...");
  stopMotors();
  printMotorStatus("STOPPED", 0, 0);
  Serial.print("  → Pausing for ");
  Serial.print(PAUSE_DURATION);
  Serial.println(" ms\n");
  delay(PAUSE_DURATION);
}

void setMotorSpeed(int leftSpeed, int rightSpeed) {
  // Left Motor
  if (leftSpeed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, constrain(leftSpeed, 0, 255));
  } else if (leftSpeed < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, constrain(abs(leftSpeed), 0, 255));
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  // Right Motor
  if (rightSpeed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, constrain(rightSpeed, 0, 255));
  } else if (rightSpeed < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, constrain(abs(rightSpeed), 0, 255));
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 0);
}

void printMotorStatus(String action, int leftSpeed, int rightSpeed) {
  Serial.print("     Status: ");
  Serial.print(action);
  Serial.print(" | L=");
  Serial.print(leftSpeed);
  Serial.print(" | R=");
  Serial.print(rightSpeed);
  Serial.print(" | Vcc=");
  Serial.print(readVcc());
  Serial.println(" mV");
}

long readVcc() {
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  uint8_t low = ADCL;
  uint8_t high = ADCH;
  long result = (high << 8) | low;
  return 1125300L / result;
}