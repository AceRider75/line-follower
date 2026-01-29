// IR Sensor Array
const int irPins[] = {A0, A1, A2, A3, A4};
const int numSensors = 5;
int sensorValues[numSensors];

// Motor Driver Pins
const int ENA = 3;
const int IN1 = 7;
const int IN2 = 6;
const int ENB = 5;
const int IN3 = 4;
const int IN4 = 2;

// Ultrasonic Sensor Pins
const int trigPin = 8;
const int echoPin = 9;

// PID Constants (TUNED: Stronger Kp, milder Kd for quick settle)
float Kp = 4.0;    // Increased for better response
float Ki = 0.01;
float Kd = 10.0;   // Reduced to avoid big initial kick

// PID Variables
float error = 0;
float P = 0;
float I = 0;
float D = 0;
float previousError = 0;
float pidValue = 0;
float smoothedPID = 0;

// Line Following Variables
int linePosition = 0;
int setPoint = 0;
int lastValidPosition = 0;

// Motor Control
int baseSpeed = 160;  // Increased for less "slowness"
int minSpeed = 80;    // Higher to prevent stalls/stops
int maxSpeed = 255;
int motorSpeedL = 0;
int motorSpeedR = 0;

// Speed Smoothing
int prevMotorSpeedL = 0;
int prevMotorSpeedR = 0;
const float speedSmoothFactor = 0.4;  // Reduced for snappier turns

// Sharp Turn Detection
bool isSharpTurn = false;
int sharpTurnCounter = 0;
const int sharpTurnThreshold = 12;

// Lost Line Detection (TUNED: Stronger bias)
int lostLineCounter = 0;
const int lostLineThreshold = 40;
const int lostRecoveryBias = 15;  // Increased from 10 for better recovery

// Obstacle Detection
long duration;
int distance;
int obstacleThreshold = 15;
int obstacleCheckCounter = 0;
const int obstacleConfirmCount = 3;

// Sensor Calibration
int sensorMin[numSensors];
int sensorMax[numSensors];
int onLineThreshold = 600;  // FALLBACK: Hardcode if dynamic fails (adjust based on your cal)

// Dynamic Threshold Adjustment
int dynamicMin = 1023;
int dynamicMax = 0;
unsigned long lastThresholdUpdate = 0;
const unsigned long thresholdUpdateInterval = 100;

// Voltage Monitoring
unsigned long lastVccCheck = 0;
const unsigned long vccCheckInterval = 1000;

// Timing
unsigned long lastObstacleCheck = 0;
const unsigned long obstacleCheckInterval = 50;
unsigned long lastPIDUpdate = 0;
const unsigned long pidUpdateInterval = 5;

void setup() {
  Serial.begin(9600);

  for (int i = 0; i < numSensors; i++) {
    pinMode(irPins[i], INPUT);
  }

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  stopMotors();
  
  Serial.println("=== Line Follower Robot ===");
  calibrateSensors();  // ALWAYS RUN THIS FIRST - COMMENT AFTER ONE-TIME USE
  Serial.println("Starting in 2 seconds...");
  delay(2000);
  Serial.println("GO! Watch for BLK detections and motor diffs.");
}

void loop() {
  // Monitor Vcc
  if (millis() - lastVccCheck >= vccCheckInterval) {
    long vcc = readVcc();
    Serial.print("Vcc (mV): "); Serial.println(vcc);
    lastVccCheck = millis();
  }

  // Obstacle detection
  if (millis() - lastObstacleCheck >= obstacleCheckInterval) {
    distance = getObstacleDistance();
    lastObstacleCheck = millis();
    
    if (distance > 0 && distance < obstacleThreshold) {
      obstacleCheckCounter++;
      if (obstacleCheckCounter >= obstacleConfirmCount) {
        Serial.println("OBSTACLE!");
        avoidObstacle();
        obstacleCheckCounter = 0;
        prevMotorSpeedL = baseSpeed;
        prevMotorSpeedR = baseSpeed;
        smoothedPID = 0;
        lostLineCounter = 0;
        return;
      }
    } else {
      obstacleCheckCounter = 0;
    }
  }

  // PID update
  if (millis() - lastPIDUpdate >= pidUpdateInterval) {
    lastPIDUpdate = millis();
    
    readLineSensors();
    updateDynamicThreshold();
    calculateLinePosition();

    isSharpTurn = (abs(linePosition) > sharpTurnThreshold);
    if (isSharpTurn) sharpTurnCounter++; else sharpTurnCounter = max(0, sharpTurnCounter - 1);

    bool onLine = (abs(linePosition) < 25);
    if (!onLine) lostLineCounter++; else lostLineCounter = 0;

    error = linePosition - setPoint;
    P = error;
    
    if (isSharpTurn || lostLineCounter > lostLineThreshold) I *= 0.8;
    else I += error;
    I = constrain(I, -50, 50);
    
    D = error - previousError;
    previousError = error;

    // FIXED: Invert sign for correct steering (negative error -> positive pidValue for left turn)
    pidValue = -((Kp * P) + (Ki * I) + (Kd * D));
    
    smoothedPID = (speedSmoothFactor * smoothedPID) + ((1 - speedSmoothFactor) * pidValue);

    int adjustedBaseSpeed = baseSpeed;
    if (isSharpTurn && sharpTurnCounter > 2) adjustedBaseSpeed = baseSpeed * 0.7;
    else if (abs(error) < 3 && lostLineCounter == 0) {
      adjustedBaseSpeed = baseSpeed * 1.1;
      adjustedBaseSpeed = constrain(adjustedBaseSpeed, 0, 220);  // Slight max increase
    }
    if (lostLineCounter > lostLineThreshold) adjustedBaseSpeed = baseSpeed * 0.6;  // Slower search

    motorSpeedL = adjustedBaseSpeed - smoothedPID;
    motorSpeedR = adjustedBaseSpeed + smoothedPID;
    motorSpeedL = constrain(motorSpeedL, -220, 220);
    motorSpeedR = constrain(motorSpeedR, -220, 220);

    // Smoothing
    motorSpeedL = (speedSmoothFactor * prevMotorSpeedL) + ((1 - speedSmoothFactor) * motorSpeedL);
    motorSpeedR = (speedSmoothFactor * prevMotorSpeedR) + ((1 - speedSmoothFactor) * motorSpeedR);
    prevMotorSpeedL = motorSpeedL;
    prevMotorSpeedR = motorSpeedR;

    // FIXED: Min speed - only if truly non-zero, force direction (prevents jitter/stops)
    if (abs(motorSpeedL) > 0 && abs(motorSpeedL) < minSpeed) {
      motorSpeedL = (motorSpeedL > 0) ? minSpeed : -minSpeed;
    }
    if (abs(motorSpeedR) > 0 && abs(motorSpeedR) < minSpeed) {
      motorSpeedR = (motorSpeedR > 0) ? minSpeed : -minSpeed;
    }

    setMotorSpeed(motorSpeedL, motorSpeedR);

    printDebugInfo();
  }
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

void calibrateSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }
  
  Serial.println("=== CALIBRATION START ===");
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
  long totalThreshold = 0;
  for (int i = 0; i < numSensors; i++) {
    int mid = (sensorMin[i] + sensorMax[i]) / 2;
    totalThreshold += mid;
    Serial.print("S"); Serial.print(i);
    Serial.print(": Black="); Serial.print(sensorMin[i]);
    Serial.print(" White="); Serial.print(sensorMax[i]);
    Serial.print(" Threshold="); Serial.println(mid);
  }
  onLineThreshold = totalThreshold / numSensors;
  Serial.print("\n>> FINAL THRESHOLD: "); Serial.println(onLineThreshold);
  Serial.println("Readings BELOW threshold = BLACK | ABOVE = WHITE");
  Serial.println("===========================");
}

void readLineSensors() {
  for (int i = 0; i < numSensors; i++) {
    sensorValues[i] = analogRead(irPins[i]);
  }
}

void updateDynamicThreshold() {
  if (millis() - lastThresholdUpdate >= thresholdUpdateInterval) {
    lastThresholdUpdate = millis();
    
    int currentMin = 1023, currentMax = 0;
    for (int i = 0; i < numSensors; i++) {
      if (sensorValues[i] < currentMin) currentMin = sensorValues[i];
      if (sensorValues[i] > currentMax) currentMax = sensorValues[i];
    }
    
    dynamicMin = (dynamicMin * 0.9) + (currentMin * 0.1);
    dynamicMax = (dynamicMax * 0.9) + (currentMax * 0.1);
    
    if (dynamicMax - dynamicMin < 150) {  // TIGHTER: Need better contrast
      dynamicMax = min(1023, dynamicMax + 75);
      dynamicMin = max(0, dynamicMin - 75);
    }
    
    onLineThreshold = (dynamicMin + dynamicMax) / 2;
    onLineThreshold = constrain(onLineThreshold, 200, 800);
  }
}

void calculateLinePosition() {
  bool onLine[numSensors];
  long weightedSum = 0;
  int activeCount = 0;

  for (int i = 0; i < numSensors; i++) {
    if (sensorValues[i] < onLineThreshold) {  // LOW = BLACK
      onLine[i] = true;
      activeCount++;
    } else {
      onLine[i] = false;
    }
  }

  int weights[] = {-20, -10, 0, 10, 20};

  for (int i = 0; i < numSensors; i++) {
    if (onLine[i]) weightedSum += weights[i];
  }

  if (activeCount == 0) {
    linePosition = (lastValidPosition > 0) ? lostRecoveryBias : -lostRecoveryBias;
    if (lostLineCounter > lostLineThreshold * 3) {  // NEW: Stronger sweep if very lost
      linePosition = -linePosition;
      if (lostLineCounter > lostLineThreshold * 5) {  // Stop & search after 250ms lost
        stopMotors();
        delay(100);
      }
    }
  } else if (activeCount >= 4) {
    linePosition = 0;
    lastValidPosition = 0;
  } else {
    linePosition = weightedSum / activeCount;
    lastValidPosition = linePosition;
  }
}

long getObstacleDistance() {
  digitalWrite(trigPin, LOW); delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return 999;
  return duration * 0.0343 / 2;
}

void avoidObstacle() {
  Serial.println("AVOIDING OBSTACLE");
  stopMotors(); delay(300);
  setMotorSpeed(-100, -100); delay(400); stopMotors(); delay(200);  // Slightly faster backup
  setMotorSpeed(140, -140); delay(450); stopMotors(); delay(200);
  setMotorSpeed(140, 140); delay(600); stopMotors(); delay(200);
  setMotorSpeed(-140, 140); delay(450); stopMotors(); delay(200);
  setMotorSpeed(140, 140); delay(600); stopMotors(); delay(200);
  setMotorSpeed(-140, 140); delay(450); stopMotors(); delay(200);
  previousError = 0; I = 0; smoothedPID = 0; prevMotorSpeedL = baseSpeed; prevMotorSpeedR = baseSpeed;
  Serial.println("Resuming");
}

void setMotorSpeed(int leftSpeed, int rightSpeed) {
  if (abs(leftSpeed) < 5) {
    digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); analogWrite(ENA, 0);
  } else if (leftSpeed > 0) {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); analogWrite(ENA, constrain(leftSpeed, 0, 255));
  } else {
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); analogWrite(ENA, constrain(abs(leftSpeed), 0, 255));
  }

  if (abs(rightSpeed) < 5) {
    digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); analogWrite(ENB, 0);
  } else if (rightSpeed > 0) {
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); analogWrite(ENB, constrain(rightSpeed, 0, 255));
  } else {
    digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); analogWrite(ENB, constrain(abs(rightSpeed), 0, 255));
  }
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); analogWrite(ENA, 0);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); analogWrite(ENB, 0);
}

void printDebugInfo() {
  Serial.print("RAW:[");
  for (int i = 0; i < numSensors; i++) {
    Serial.print(sensorValues[i]);
    if (i < numSensors - 1) Serial.print(",");
  }
  Serial.print("] ");

  Serial.print("IR:[");
  for (int i = 0; i < numSensors; i++) {
    Serial.print(sensorValues[i] < onLineThreshold ? "BLK" : "WHT");
    if (i < numSensors - 1) Serial.print("|");
  }
  Serial.print("] Thr:");
  Serial.print(onLineThreshold);
  Serial.print(" [");
  Serial.print(dynamicMin); Serial.print("-"); Serial.print(dynamicMax);
  Serial.print("] ");

  Serial.print("Pos:"); Serial.print(linePosition);
  Serial.print(" Err:"); Serial.print(error, 1);
  Serial.print(" ");

  if (abs(error) < 3) Serial.print("ON-LINE");
  else if (error < 0) Serial.print("LINE-LEFT->STEER-LEFT");
  else Serial.print("LINE-RIGHT->STEER-RIGHT");

  if (lostLineCounter > lostLineThreshold) Serial.print(" [LOST]");
  if (isSharpTurn) Serial.print(" [SHARP]");

  Serial.print(" | Motors: L=");
  if (motorSpeedL > 5) { Serial.print("FWD("); Serial.print((int)motorSpeedL); Serial.print(")"); }
  else if (motorSpeedL < -5) { Serial.print("REV("); Serial.print((int)abs(motorSpeedL)); Serial.print(")"); }
  else Serial.print("STOP");

  Serial.print(" R=");
  if (motorSpeedR > 5) { Serial.print("FWD("); Serial.print((int)motorSpeedR); Serial.print(")"); }
  else if (motorSpeedR < -5) { Serial.print("REV("); Serial.print((int)abs(motorSpeedR)); Serial.print(")"); }
  else Serial.print("STOP");

  Serial.print(" => ");
  if (motorSpeedL > 5 && motorSpeedR > 5) {
    if (motorSpeedL > motorSpeedR + 20) Serial.print("ROTATING-RIGHT");
    else if (motorSpeedR > motorSpeedL + 20) Serial.print("ROTATING-LEFT");
    else Serial.print("MOVING-FORWARD");
  } else if (motorSpeedL < -5 && motorSpeedR < -5) Serial.print("MOVING-BACKWARD");
  else if (motorSpeedL > 5 && motorSpeedR < -5) Serial.print("SPIN-RIGHT");
  else if (motorSpeedL < -5 && motorSpeedR > 5) Serial.print("SPIN-LEFT");
  else Serial.print("STOPPED");

  Serial.println();
}