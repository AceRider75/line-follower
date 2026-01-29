// ===== LINE FOLLOWER WITH MAZE SOLVER - 6 DIGITAL IR SENSORS =====
// Right-hand rule maze solving with string-based path memory
// Inspired by Pranjal-R-Agrawal's Techfest Meshmerize 2021 design
// No SD card needed - path stored in String variable

// ===== DIGITAL IR SENSOR ARRAY (6 SENSORS) =====
const int irPins[] = {8, 9, 10, 11, 12, 13};  // Left to Right
const int numSensors = 6;
bool sensorValues[numSensors];  // Digital: true = WHITE, false = BLACK

// ===== MOTOR DRIVER PINS (L298N) =====
const int ENA = 2;
const int IN1 = 3;
const int IN2 = 4;
const int ENB = 5;
const int IN3 = 6;
const int IN4 = 7;

// ===== START BUTTON =====
const int startButton = A0;

// ===== PID CONSTANTS (TUNED FOR DIGITAL SENSORS) =====
float Kp = 25.0;   // Higher for digital sensors
float Ki = 0.05;
float Kd = 15.0;

// ===== PID VARIABLES =====
float error = 0;
float P = 0;
float I = 0;
float D = 0;
float previousError = 0;
float pidValue = 0;

// ===== LINE FOLLOWING VARIABLES =====
int linePosition = 0;        // -25 to +25 (weighted position)
int lastValidPosition = 0;
int setPoint = 0;

// ===== MOTOR CONTROL =====
int baseSpeed = 160;
int turnSpeed = 140;
int slowSpeed = 100;
int motorSpeedL = 0;
int motorSpeedR = 0;

// ===== MAZE SOLVING VARIABLES =====
String path = "";              // Stores the path: 'L', 'R', 'S', 'U', 'E'
bool endFound = false;
bool mazeMode = false;         // True during maze exploration

// Intersection detection flags
bool canGoLeft = false;
bool canGoRight = false;
bool canGoStraight = false;
bool isDeadEnd = false;
int intersectionCount = 0;

// ===== TIMING =====
unsigned long lastPIDUpdate = 0;
const unsigned long pidUpdateInterval = 10;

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
  
  Serial.println("===== LINE FOLLOWER WITH MAZE SOLVER =====");
  Serial.println("Hardware: 6 Digital IR Sensors");
  Serial.println("Starting maze exploration in 2 seconds...");
  delay(2000);
}

void loop() {
  // ===== PHASE 1: MAZE EXPLORATION (RIGHT-HAND RULE) =====
  Serial.println("\n[PHASE 1] Starting maze exploration...");
  mazeMode = true;
  endFound = false;
  path = "";
  
  while (!endFound) {
    lineFollow();
    
    // Only check intersection if we see outer sensors detecting something
    readSensors();
    if (!sensorValues[0] || !sensorValues[5] || 
        (sensorValues[0] && sensorValues[1] && sensorValues[2] && 
         sensorValues[3] && sensorValues[4] && sensorValues[5])) {
      // Potential intersection or dead end detected
      checkIntersection();
      
      if (endFound) {
        Serial.println("\n[PHASE 1] END REACHED!");
        Serial.print("Raw path: ");
        Serial.println(path);
        stopMotors();
        delay(500);
        break;
      }
      
      makeDecision();  // Right-hand rule
    }
  }

  // ===== PATH OPTIMIZATION =====
  Serial.println("\n[OPTIMIZING] Simplifying path...");
  optimizePath();
  Serial.print("Optimized path: ");
  Serial.println(path);
  
  int endPos = path.indexOf('E');
  Serial.print("Path length to end: ");
  Serial.println(endPos + 1);

  // ===== WAIT FOR SECOND RUN =====
  Serial.println("\n[READY] Place robot at start. Restarting in 5 seconds...");
  delay(5000);

  // ===== PHASE 2: OPTIMIZED RUN =====
  Serial.println("\n[PHASE 2] Starting optimized run...");
  mazeMode = false;
  
  for (int i = 0; i <= endPos; i++) {
    char move = path.charAt(i);
    
    Serial.print("[MOVE ");
    Serial.print(i);
    Serial.print("/");
    Serial.print(endPos);
    Serial.print("] ");
    Serial.println(move);
    
    // Follow line until next intersection
    intersectionCount = 0;
    while (intersectionCount < 2) {
      lineFollow();
      checkIntersection();
      if (intersectionCount == 1) {
        stopMotors();
        delay(50);
        moveForwardToCenter();
      }
    }
    
    // Execute the planned move
    switch (move) {
      case 'L':
        stopMotors();
        delay(50);
        turnLeft();
        break;
        
      case 'S':
        // Continue straight (no action needed)
        break;
        
      case 'R':
        stopMotors();
        delay(50);
        turnRight();
        break;
        
      case 'E':
        // Reached end
        moveForwardToCenter();
        stopMotors();
        Serial.println("\n[COMPLETE] Maze solved!");
        delay(5000);
        break;
    }
  }

  // Done - stop
  while (true) {
    stopMotors();
  }
}

// ===== LINE FOLLOWING WITH PID =====
void lineFollow() {
  if (millis() - lastPIDUpdate < pidUpdateInterval) return;
  lastPIDUpdate = millis();
  
  readSensors();
  calculatePosition();
  
  // PID calculation
  error = linePosition - setPoint;
  P = error;
  I += error;
  I = constrain(I, -100, 100);
  D = error - previousError;
  previousError = error;
  
  pidValue = (Kp * P) + (Ki * I) + (Kd * D);
  
  // Calculate motor speeds
  motorSpeedL = baseSpeed + pidValue;
  motorSpeedR = baseSpeed - pidValue;
  
  motorSpeedL = constrain(motorSpeedL, -255, 255);
  motorSpeedR = constrain(motorSpeedR, -255, 255);
  
  setMotorSpeed(motorSpeedL, motorSpeedR);
}

// ===== READ DIGITAL SENSORS =====
void readSensors() {
  for (int i = 0; i < numSensors; i++) {
    // true = WHITE (HIGH), false = BLACK (LOW)
    sensorValues[i] = digitalRead(irPins[i]);
  }
}

// ===== CALCULATE LINE POSITION (WEIGHTED) =====
void calculatePosition() {
  // Weights: -25, -15, -5, +5, +15, +25 (for 6 sensors)
  int weights[] = {-25, -15, -5, 5, 15, 25};
  
  long weightedSum = 0;
  int activeCount = 0;
  
  for (int i = 0; i < numSensors; i++) {
    if (!sensorValues[i]) {  // BLACK line
      weightedSum += weights[i];
      activeCount++;
    }
  }
  
  if (activeCount == 0) {
    // Lost line - use memory
    linePosition = (lastValidPosition > 0) ? 25 : -25;
  } else if (activeCount >= 5) {
    // All sensors on line (intersection or wide line)
    linePosition = 0;
    lastValidPosition = 0;
  } else {
    linePosition = weightedSum / activeCount;
    lastValidPosition = linePosition;
  }
}

// ===== CHECK FOR INTERSECTIONS =====
void checkIntersection() {
  readSensors();
  
  // Debug: Print sensor readings
  Serial.print("[SENSORS] ");
  for (int i = 0; i < numSensors; i++) {
    Serial.print(sensorValues[i] ? "W" : "B");
    if (i < numSensors - 1) Serial.print("|");
  }
  Serial.print(" ");
  
  canGoLeft = false;
  canGoRight = false;
  canGoStraight = false;
  isDeadEnd = false;
  
  // Check left (sensor 0)
  if (!sensorValues[0]) {
    canGoLeft = true;
    Serial.print("LEFT ");
  }
  
  // Check right (sensor 5)
  if (!sensorValues[5]) {
    canGoRight = true;
    Serial.print("RIGHT ");
  }
  
  // Check for dead end (all sensors white)
  int whiteCount = 0;
  for (int i = 0; i < numSensors; i++) {
    if (sensorValues[i]) whiteCount++;
  }
  
  Serial.print("| W:");
  Serial.print(whiteCount);
  
  if (whiteCount == numSensors) {
    isDeadEnd = true;
    Serial.print(" DEAD-END");
  }
  
  // Check for end (all sensors black - but ONLY if we've traveled some distance)
  int blackCount = 0;
  for (int i = 0; i < numSensors; i++) {
    if (!sensorValues[i]) blackCount++;
  }
  
  Serial.print(" B:");
  Serial.print(blackCount);
  
  // Check for end zone ONLY if this looks like an intersection (has L/R/S options)
  // This prevents detecting end at startup when robot is placed on wide line
  bool hasOptions = canGoLeft || canGoRight;
  
  if (blackCount == numSensors && mazeMode && hasOptions) {
    Serial.print(" [POSSIBLE-END-ZONE]");
    // End zone is all-black square AFTER detecting side options
    // Verify by moving forward slightly
    moveForwardToCenter();
    readSensors();
    
    blackCount = 0;
    for (int i = 0; i < numSensors; i++) {
      if (!sensorValues[i]) blackCount++;
    }
    
    Serial.print(" Verify-B:");
    Serial.print(blackCount);
    
    if (blackCount >= 5) {
      endFound = true;
      path += 'E';
      Serial.println(" => END CONFIRMED!");
      return;
    } else {
      Serial.print(" => False alarm");
    }
  }
  
  // If not at dead end, move forward to check straight path
  if (!isDeadEnd && blackCount < numSensors) {
    // Move forward past the intersection marking
    for (int i = 0; i < 50; i++) {
      setMotorSpeed(slowSpeed, slowSpeed);
      delay(10);
    }
    
    // Check if straight path exists
    readSensors();
    if (!sensorValues[2] || !sensorValues[3]) {
      canGoStraight = true;
      Serial.print("STRAIGHT ");
    }
  }
  
  // Count available paths
  int paths = 0;
  if (canGoLeft) paths++;
  if (canGoStraight) paths++;
  if (canGoRight) paths++;
  
  Serial.print("| Paths:");
  Serial.print(paths);
  
  if (mazeMode && paths > 0) {
    intersectionCount++;
    Serial.print(" IntCnt:");
    Serial.print(intersectionCount);
  }
  
  Serial.println();
}

// ===== MAKE DECISION (RIGHT-HAND RULE) =====
void makeDecision() {
  if (endFound) return;
  
  stopMotors();
  delay(75);
  
  Serial.print("[DECISION] Options: ");
  Serial.print("L=");
  Serial.print(canGoLeft);
  Serial.print(" S=");
  Serial.print(canGoStraight);
  Serial.print(" R=");
  Serial.print(canGoRight);
  Serial.print(" | ");
  
  // Right-hand rule priority: Right > Straight > Left > U-turn
  if (canGoRight) {
    if (intersectionCount > 1) path += 'R';
    Serial.print("Chose: RIGHT");
    Serial.print(" Path: ");
    Serial.println(path);
    turnRight();
    
  } else if (canGoStraight) {
    if (intersectionCount > 1) path += 'S';
    Serial.print("Chose: STRAIGHT");
    Serial.print(" Path: ");
    Serial.println(path);
    // Already centered from checkIntersection()
    
  } else if (canGoLeft) {
    if (intersectionCount > 1) path += 'L';
    Serial.print("Chose: LEFT");
    Serial.print(" Path: ");
    Serial.println(path);
    turnLeft();
    
  } else {
    // Dead end - U-turn
    path += 'U';
    Serial.print("Chose: U-TURN (dead end)");
    Serial.print(" Path: ");
    Serial.println(path);
    makeUTurn();
  }
  
  intersectionCount = 0;
}

// ===== PATH OPTIMIZATION =====
void optimizePath() {
  // Simplify path using string replacement (removes dead-end detours)
  for (int x = 0; x < 10; x++) {
    path.replace("RURUS", "U");   // Right-U-Right-U-Straight = U-turn
    path.replace("RUSUR", "U");   // Right-U-Straight-U-Right = U-turn
    path.replace("RUR", "S");     // Right-U-Right = Straight
    path.replace("SUR", "L");     // Straight-U-Right = Left
    path.replace("RUS", "L");     // Right-U-Straight = Left
    path.replace("RUL", "U");     // Right-U-Left = U-turn
    path.replace("LUR", "U");     // Left-U-Right = U-turn
  }
}

// ===== MOVEMENT FUNCTIONS =====

void turnLeft() {
  // Pivot left until middle sensor sees the line
  setMotorSpeed(-turnSpeed, turnSpeed);
  delay(100);  // Initial turn
  
  while (digitalRead(irPins[2])) {  // Wait for middle-left sensor
    setMotorSpeed(-turnSpeed, turnSpeed);
  }
  
  stopMotors();
  delay(50);
}

void turnRight() {
  // Pivot right until middle sensor sees the line
  setMotorSpeed(turnSpeed, -turnSpeed);
  delay(100);  // Initial turn
  
  while (digitalRead(irPins[3])) {  // Wait for middle-right sensor
    setMotorSpeed(turnSpeed, -turnSpeed);
  }
  
  stopMotors();
  delay(50);
}

void makeUTurn() {
  // Pivot left 180 degrees
  setMotorSpeed(-turnSpeed, turnSpeed);
  delay(250);  // Initial turn
  
  while (digitalRead(irPins[2])) {  // Continue until middle sensor finds line
    setMotorSpeed(-turnSpeed * 0.8, turnSpeed * 0.8);
  }
  
  stopMotors();
  delay(50);
}

void moveForwardToCenter() {
  // Move forward to position robot over intersection center
  for (int i = 0; i < 30; i++) {
    setMotorSpeed(slowSpeed, slowSpeed);
    delay(10);
  }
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