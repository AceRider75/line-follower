// ===== COMPLETE MAZE SOLVER - PID LINE FOLLOWER + INTERSECTION DETECTION + SD LOGGING =====
// Combines calibrated centroid line following with left-hand rule maze solving
// Hardware: Arduino Nano/Uno, 8x QTR sensors, L298N, SD card module

#include <SD.h>

// ===== PIN CONFIGURATION =====
// IR Sensor Array (8 QTR Analog Sensors)
const int irPins[] = {A0, A1, A2, A3, A4, A5, A6, A7};
const int numSensors = 8;
int sensorValues[numSensors];

// Motor Driver Pins (L298N)
const int ENA = 3;
const int IN1 = 7;
const int IN2 = 6;
const int ENB = 5;
const int IN3 = 4;
const int IN4 = 2;

// SD Card Module (SPI pins)
const int SD_CS = 10;  // Chip Select
// MOSI = 11, MISO = 12, SCK = 13 (hardware SPI)

// ===== MAZE SOLVING CONFIGURATION =====
enum JunctionType {
  NO_JUNCTION,
  LEFT_ONLY,
  RIGHT_ONLY,
  T_JUNCTION,
  CROSS_JUNCTION,
  DEAD_END,
  FINISH_MARKER
};

String mazePath = "";           // Stores path: L=left, R=right, S=straight, B=back
bool mazeCompleted = false;
bool isFirstRun = true;         // First exploration run
unsigned long junctionDebounce = 0;
const unsigned long junctionDebounceTime = 800;  // Prevent multiple detections

// ===== PID CONFIGURATION =====
float Kp = 3.5;
float Ki = 0.01;
float Kd = 12.0;

float error = 0;
float P = 0;
float I = 0;
float D = 0;
float previousError = 0;
float pidValue = 0;

// ===== LINE FOLLOWING VARIABLES =====
int linePosition = 0;
int linePositionScaled = 0;
int lastValidPosition = 0;
int setPoint = 0;

int baseSpeed = 140;           // Slower for maze accuracy
int minSpeed = 70;
int maxSpeed = 200;
int motorSpeedL = 0;
int motorSpeedR = 0;

int prevMotorSpeedL = 0;
int prevMotorSpeedR = 0;
const float speedSmoothFactor = 0.35;

bool isSharpTurn = false;
int sharpTurnCounter = 0;
const int positionThresholdSharp = 2000;
const float derivativeThresholdSharp = 800.0;

int lostLineCounter = 0;
const int lostLineThreshold = 40;
const int lostLineThresholdCritical = 120;

enum RecoveryState {
  NORMAL,
  MEMORY_SEARCH,
  BACKUP_SWEEP,
  ROTATE_SEARCH
};
RecoveryState recoveryState = NORMAL;
unsigned long recoveryStartTime = 0;

// ===== SENSOR CALIBRATION =====
int sensorMin[numSensors];
int sensorMax[numSensors];
const int noiseFloor = 30;

// ===== TIMING =====
unsigned long lastVccCheck = 0;
const unsigned long vccCheckInterval = 1000;
unsigned long lastPIDUpdate = 0;
const unsigned long pidUpdateInterval = 5;

// ===== SD CARD =====
File mazeFile;
bool sdInitialized = false;

// ===== SETUP =====
void setup() {
  Serial.begin(9600);

  // Configure sensor pins
  for (int i = 0; i < numSensors; i++) {
    pinMode(irPins[i], INPUT);
  }

  // Configure motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();
  
  Serial.println("=== MAZE SOLVER - PID + JUNCTION DETECTION + SD LOGGING ===");
  
  // Initialize SD card
  Serial.print("Initializing SD card...");
  if (SD.begin(SD_CS)) {
    sdInitialized = true;
    Serial.println(" OK");
    
    // Create new log file
    int fileNum = 0;
    String filename;
    do {
      filename = "maze" + String(fileNum) + ".txt";
      fileNum++;
    } while (SD.exists(filename));
    
    mazeFile = SD.open(filename, FILE_WRITE);
    if (mazeFile) {
      Serial.print("Logging to: ");
      Serial.println(filename);
      mazeFile.println("=== MAZE SOLVER LOG ===");
      mazeFile.print("Start Time: ");
      mazeFile.println(millis());
      mazeFile.close();
    }
  } else {
    Serial.println(" FAILED");
    Serial.println("SD card not found. Continuing without logging.");
  }
  
  calibrateSensors();
  Serial.println("\nStarting maze solver in 2 seconds...");
  delay(2000);
  Serial.println("GO! Following line and detecting junctions...\n");
}

// ===== MAIN LOOP =====
void loop() {
  if (mazeCompleted) {
    stopMotors();
    return;
  }

  // Monitor battery voltage
  if (millis() - lastVccCheck >= vccCheckInterval) {
    long vcc = readVcc();
    Serial.print("Vcc (mV): ");
    Serial.println(vcc);
    lastVccCheck = millis();
  }

  // Check for junctions (with debounce)
  if (millis() - junctionDebounce > junctionDebounceTime) {
    JunctionType junction = detectJunction();
    if (junction != NO_JUNCTION) {
      junctionDebounce = millis();
      handleJunction(junction);
      
      if (junction == FINISH_MARKER) {
        finishMaze();
        return;
      }
    }
  }

  // PID line following
  if (millis() - lastPIDUpdate >= pidUpdateInterval) {
    lastPIDUpdate = millis();
    
    readLineSensors();
    calculateLinePositionCentroid();

    float positionChange = abs(linePosition - lastValidPosition);
    isSharpTurn = (abs(linePosition) > positionThresholdSharp) || 
                  (positionChange > derivativeThresholdSharp);
    
    if (isSharpTurn) sharpTurnCounter++;
    else sharpTurnCounter = max(0, sharpTurnCounter - 1);

    if (linePosition == 9999) {
      lostLineCounter++;
      handleLineRecovery();
    } else {
      lostLineCounter = 0;
      recoveryState = NORMAL;
    }

    error = linePositionScaled - setPoint;
    P = error;
    
    if (isSharpTurn || lostLineCounter > lostLineThreshold) {
      I *= 0.8;
    } else {
      I += error;
    }
    I = constrain(I, -50, 50);
    
    D = error - previousError;
    previousError = error;

    pidValue = -((Kp * P) + (Ki * I) + (Kd * D));

    int adjustedBaseSpeed = baseSpeed;
    
    if (isSharpTurn && sharpTurnCounter > 2) {
      adjustedBaseSpeed = baseSpeed * 0.7;
    } 
    else if (abs(error) < 3 && lostLineCounter == 0) {
      adjustedBaseSpeed = baseSpeed * 1.1;
      adjustedBaseSpeed = constrain(adjustedBaseSpeed, 0, 180);
    }
    
    if (lostLineCounter > lostLineThreshold) {
      adjustedBaseSpeed = baseSpeed * 0.6;
    }

    motorSpeedL = adjustedBaseSpeed - pidValue;
    motorSpeedR = adjustedBaseSpeed + pidValue;
    motorSpeedL = constrain(motorSpeedL, -200, 200);
    motorSpeedR = constrain(motorSpeedR, -200, 200);

    motorSpeedL = (speedSmoothFactor * prevMotorSpeedL) + 
                  ((1 - speedSmoothFactor) * motorSpeedL);
    motorSpeedR = (speedSmoothFactor * prevMotorSpeedR) + 
                  ((1 - speedSmoothFactor) * motorSpeedR);
    prevMotorSpeedL = motorSpeedL;
    prevMotorSpeedR = motorSpeedR;

    if (abs(motorSpeedL) > 0 && abs(motorSpeedL) < minSpeed) {
      motorSpeedL = (motorSpeedL > 0) ? minSpeed : -minSpeed;
    }
    if (abs(motorSpeedR) > 0 && abs(motorSpeedR) < minSpeed) {
      motorSpeedR = (motorSpeedR > 0) ? minSpeed : -minSpeed;
    }

    setMotorSpeed(motorSpeedL, motorSpeedR);
  }
}

// ===== JUNCTION DETECTION =====
JunctionType detectJunction() {
  readLineSensors();
  
  // Count how many sensors see black (normalized > 500)
  int blackCount = 0;
  bool leftSide = false;   // Sensors 0-1
  bool center = false;     // Sensors 3-4
  bool rightSide = false;  // Sensors 6-7
  
  for (int i = 0; i < numSensors; i++) {
    int raw = sensorValues[i];
    int mn = sensorMin[i];
    int mx = sensorMax[i];
    if (mx <= mn) mx = mn + 1;
    int clipped = constrain(raw, mn, mx);
    int normalized = map(mx - clipped, 0, mx - mn, 0, 1000);
    
    if (normalized > 500) {
      blackCount++;
      if (i <= 1) leftSide = true;
      if (i >= 3 && i <= 4) center = true;
      if (i >= 6) rightSide = true;
    }
  }
  
  // All sensors black = finish marker
  if (blackCount >= 7) {
    return FINISH_MARKER;
  }
  
  // Check if it's a wide junction (perpendicular lines detected)
  if (blackCount >= 5) {
    // Move forward slightly to confirm junction type
    setMotorSpeed(100, 100);
    delay(100);
    stopMotors();
    delay(50);
    
    readLineSensors();
    
    // Re-check after moving forward
    bool forwardLine = false;
    leftSide = false;
    rightSide = false;
    
    for (int i = 0; i < numSensors; i++) {
      int raw = sensorValues[i];
      int mn = sensorMin[i];
      int mx = sensorMax[i];
      if (mx <= mn) mx = mn + 1;
      int clipped = constrain(raw, mn, mx);
      int normalized = map(mx - clipped, 0, mx - mn, 0, 1000);
      
      if (normalized > 500) {
        if (i <= 1) leftSide = true;
        if (i >= 3 && i <= 4) forwardLine = true;
        if (i >= 6) rightSide = true;
      }
    }
    
    // Classify junction
    if (leftSide && rightSide && forwardLine) return CROSS_JUNCTION;
    if (leftSide && rightSide && !forwardLine) return T_JUNCTION;
    if (leftSide && !rightSide) return LEFT_ONLY;
    if (!leftSide && rightSide) return RIGHT_ONLY;
    if (!leftSide && !rightSide && !forwardLine) return DEAD_END;
  }
  
  return NO_JUNCTION;
}

// ===== JUNCTION HANDLING (LEFT-HAND RULE) =====
void handleJunction(JunctionType type) {
  Serial.print("\n[JUNCTION DETECTED] Type: ");
  
  switch(type) {
    case LEFT_ONLY:
      Serial.println("LEFT_ONLY");
      turnLeft90();
      mazePath += 'L';
      logMove('L');
      break;
      
    case RIGHT_ONLY:
      Serial.println("RIGHT_ONLY");
      turnRight90();
      mazePath += 'R';
      logMove('R');
      break;
      
    case T_JUNCTION:
      Serial.println("T_JUNCTION - Left-hand rule: GO LEFT");
      turnLeft90();
      mazePath += 'L';
      logMove('L');
      break;
      
    case CROSS_JUNCTION:
      Serial.println("CROSS_JUNCTION - Left-hand rule: GO LEFT");
      turnLeft90();
      mazePath += 'L';
      logMove('L');
      break;
      
    case DEAD_END:
      Serial.println("DEAD_END - Turning around");
      turnAround180();
      mazePath += 'B';
      logMove('B');
      break;
      
    case FINISH_MARKER:
      Serial.println("FINISH_MARKER - Maze Complete!");
      break;
      
    default:
      break;
  }
  
  Serial.print("Current path: ");
  Serial.println(mazePath);
  Serial.println();
}

// ===== TURN MANEUVERS =====
void turnLeft90() {
  Serial.println("Executing LEFT turn...");
  
  // Move forward slightly to position for turn
  setMotorSpeed(120, 120);
  delay(150);
  stopMotors();
  delay(100);
  
  // Turn left 90 degrees (adjust timing for your robot)
  setMotorSpeed(-140, 140);
  delay(420);  // Tune this value for exact 90 degrees
  stopMotors();
  delay(100);
  
  // Reset PID
  resetPID();
  
  Serial.println("LEFT turn complete");
}

void turnRight90() {
  Serial.println("Executing RIGHT turn...");
  
  setMotorSpeed(120, 120);
  delay(150);
  stopMotors();
  delay(100);
  
  setMotorSpeed(140, -140);
  delay(420);
  stopMotors();
  delay(100);
  
  resetPID();
  
  Serial.println("RIGHT turn complete");
}

void turnAround180() {
  Serial.println("Executing U-TURN...");
  
  stopMotors();
  delay(100);
  
  setMotorSpeed(140, -140);
  delay(840);  // ~2x the 90-degree turn time
  stopMotors();
  delay(100);
  
  resetPID();
  
  Serial.println("U-TURN complete");
}

void resetPID() {
  previousError = 0;
  I = 0;
  error = 0;
  pidValue = 0;
  prevMotorSpeedL = baseSpeed;
  prevMotorSpeedR = baseSpeed;
  lostLineCounter = 0;
  recoveryState = NORMAL;
}

// ===== PATH OPTIMIZATION =====
void optimizePath() {
  Serial.println("\n=== OPTIMIZING PATH ===");
  Serial.print("Raw path: ");
  Serial.println(mazePath);
  
  String optimized = mazePath;
  
  // Remove dead-end patterns (repeat until no more simplifications)
  bool changed = true;
  while (changed) {
    String before = optimized;
    
    optimized.replace("LBL", "S");
    optimized.replace("LBS", "R");
    optimized.replace("RBL", "B");
    optimized.replace("SBL", "R");
    optimized.replace("SBS", "B");
    optimized.replace("LBR", "B");
    optimized.replace("RBR", "S");
    optimized.replace("RBS", "L");
    
    changed = (optimized != before);
  }
  
  Serial.print("Optimized path: ");
  Serial.println(optimized);
  Serial.print("Saved ");
  Serial.print(mazePath.length() - optimized.length());
  Serial.println(" moves!");
  
  mazePath = optimized;
}

// ===== SD CARD LOGGING =====
void logMove(char move) {
  if (!sdInitialized) return;
  
  mazeFile = SD.open("maze.txt", FILE_WRITE);
  if (mazeFile) {
    mazeFile.print("Move: ");
    mazeFile.print(move);
    mazeFile.print(" | Time: ");
    mazeFile.print(millis());
    mazeFile.print("ms | Path: ");
    mazeFile.println(mazePath);
    mazeFile.close();
  }
}

void logFinalPath() {
  if (!sdInitialized) return;
  
  mazeFile = SD.open("maze.txt", FILE_WRITE);
  if (mazeFile) {
    mazeFile.println("\n=== MAZE COMPLETE ===");
    mazeFile.print("Raw Path: ");
    mazeFile.println(mazePath);
    mazeFile.print("Path Length: ");
    mazeFile.println(mazePath.length());
    mazeFile.print("Total Time: ");
    mazeFile.print(millis());
    mazeFile.println("ms");
    mazeFile.println("======================");
    mazeFile.close();
    Serial.println("Final path logged to SD card");
  }
}

// ===== MAZE COMPLETION =====
void finishMaze() {
  stopMotors();
  Serial.println("\n\n========== MAZE COMPLETE! ==========");
  Serial.print("Raw path: ");
  Serial.println(mazePath);
  Serial.print("Total moves: ");
  Serial.println(mazePath.length());
  
  optimizePath();
  logFinalPath();
  
  Serial.println("====================================\n");
  
  mazeCompleted = true;
  
  // Victory beep (optional - comment out if no buzzer)
  // tone(buzzerPin, 1000, 200);
  // delay(300);
  // tone(buzzerPin, 1200, 200);
}

// ===== UTILITY FUNCTIONS =====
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

void calibrateSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }
  
  Serial.println("\n=== SENSOR CALIBRATION ===");
  Serial.println("Step 1: Place on WHITE surface (3 sec)");
  delay(3000);
  
  for (int i = 0; i < 50; i++) {
    for (int j = 0; j < numSensors; j++) {
      int val = analogRead(irPins[j]);
      if (val > sensorMax[j]) sensorMax[j] = val;
    }
    delay(20);
  }
  
  Serial.println("Step 2: Place on BLACK line (3 sec)");
  delay(3000);
  
  for (int i = 0; i < 50; i++) {
    for (int j = 0; j < numSensors; j++) {
      int val = analogRead(irPins[j]);
      if (val < sensorMin[j]) sensorMin[j] = val;
    }
    delay(20);
  }
  
  Serial.println("\n=== CALIBRATION RESULTS ===");
  for (int i = 0; i < numSensors; i++) {
    Serial.print("S");
    Serial.print(i);
    Serial.print(": Black=");
    Serial.print(sensorMin[i]);
    Serial.print(" White=");
    Serial.print(sensorMax[i]);
    Serial.print(" Range=");
    Serial.println(sensorMax[i] - sensorMin[i]);
  }
  Serial.println("===========================\n");
}

void readLineSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorValues[i] = analogRead(irPins[i]);
  }
}

void calculateLinePositionCentroid() {
  long numerator = 0;
  long denominator = 0;
  int maxValue = 0;
  int maxIndex = -1;
  
  for (int i = 0; i < numSensors; i++) {
    int raw = sensorValues[i];
    int mn = sensorMin[i];
    int mx = sensorMax[i];
    
    if (mx <= mn) mx = mn + 1;
    
    int clipped = constrain(raw, mn, mx);
    int normalized = map(mx - clipped, 0, mx - mn, 0, 1000);
    
    if (normalized < noiseFloor) normalized = 0;
    
    if (normalized > maxValue) {
      maxValue = normalized;
      maxIndex = i;
    }
    
    numerator += (long)normalized * (i * 1000);
    denominator += normalized;
  }
  
  if (denominator == 0) {
    linePosition = 9999;
    linePositionScaled = (lastValidPosition >= 0) ? 15 : -15;
  } else {
    long rawPosition = numerator / denominator;
    linePosition = rawPosition - 3500;
    linePositionScaled = linePosition / 100;
    lastValidPosition = linePosition;
    
    if (maxIndex == 0 || maxIndex == 7) {
      if (denominator < 2000) {
        isSharpTurn = true;
      }
    }
  }
}

void setMotorSpeed(int leftSpeed, int rightSpeed) {
  if (abs(leftSpeed) < 5) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  } else if (leftSpeed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, constrain(leftSpeed, 0, 255));
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, constrain(abs(leftSpeed), 0, 255));
  }

  if (abs(rightSpeed) < 5) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  } else if (rightSpeed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, constrain(rightSpeed, 0, 255));
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, constrain(abs(rightSpeed), 0, 255));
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

void handleLineRecovery() {
  if (lostLineCounter < lostLineThreshold) {
    recoveryState = NORMAL;
    linePositionScaled = (lastValidPosition >= 0) ? 15 : -15;
    
  } else if (lostLineCounter < lostLineThreshold * 2) {
    if (recoveryState != MEMORY_SEARCH) {
      recoveryState = MEMORY_SEARCH;
      recoveryStartTime = millis();
    }
    linePositionScaled = (lastValidPosition >= 0) ? 25 : -25;
    
  } else if (lostLineCounter < lostLineThresholdCritical) {
    if (recoveryState != BACKUP_SWEEP) {
      recoveryState = BACKUP_SWEEP;
      recoveryStartTime = millis();
      Serial.println("[RECOVERY] Backup & Sweep");
      
      setMotorSpeed(-120, -120);
      delay(200);
      stopMotors();
      delay(100);
      
      setMotorSpeed(-100, 100);
      delay(250);
      
      readLineSensors();
      calculateLinePositionCentroid();
      if (linePosition != 9999) {
        Serial.println("[RECOVERY] Line found during left sweep!");
        lostLineCounter = 0;
        recoveryState = NORMAL;
        return;
      }
      
      setMotorSpeed(100, -100);
      delay(500);
      
      readLineSensors();
      calculateLinePositionCentroid();
      if (linePosition != 9999) {
        Serial.println("[RECOVERY] Line found during right sweep!");
        lostLineCounter = 0;
        recoveryState = NORMAL;
        return;
      }
      
      setMotorSpeed(-100, 100);
      delay(250);
      stopMotors();
    }
    
    linePositionScaled = (lastValidPosition >= 0) ? 20 : -20;
    
  } else {
    if (recoveryState != ROTATE_SEARCH) {
      recoveryState = ROTATE_SEARCH;
      recoveryStartTime = millis();
      Serial.println("[RECOVERY] Critical loss - rotating search");
    }
    
    int rotateDir = (lastValidPosition >= 0) ? 1 : -1;
    setMotorSpeed(80 * rotateDir, -80 * rotateDir);
    
    if (millis() % 50 == 0) {
      readLineSensors();
      calculateLinePositionCentroid();
      if (linePosition != 9999) {
        Serial.println("[RECOVERY] Line found during rotation!");
        lostLineCounter = 0;
        recoveryState = NORMAL;
        stopMotors();
        delay(100);
        setMotorSpeed(120, 120);
        delay(200);
        return;
      }
    }
    
    if (millis() - recoveryStartTime > 2000) {
      Serial.println("[RECOVERY] Reversing search direction");
      lastValidPosition = -lastValidPosition;
      recoveryStartTime = millis();
    }
  }
}