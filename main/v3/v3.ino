// ===== IMPROVED LINE FOLLOWER - CALIBRATED CENTROID METHOD =====
// Uses per-sensor calibration and weighted centroid for robust line tracking
// Based on Pololu QTRSensors library methodology

// IR Sensor Array (6 QTR Analog Sensors)
const int irPins[] = {A0, A1, A2, A3, A4, A5};
const int numSensors = 6;
int sensorValues[numSensors];

// Motor Driver Pins (L298N)
const int ENA = 2;
const int IN1 = 3;
const int IN2 = 4;
const int ENB = 5;
const int IN3 = 6;
const int IN4 = 7;

// PID Constants (tuned for centroid method)
float Kp = 3.5;     // Slightly reduced since centroid is smoother
float Ki = 0.01;
float Kd = 12.0;    // Increased for better derivative response

// PID Variables
float error = 0;
float P = 0;
float I = 0;
float D = 0;
float previousError = 0;
float pidValue = 0;

// Line Following Variables (centroid-based)
int linePosition = 0;         // Range: -2500 to +2500 in raw scale for 6 sensors
int linePositionScaled = 0;  // Range: -25 to +25 for PID
int lastValidPosition = 0;
int setPoint = 0;

// Motor Control
int baseSpeed = 160;
int minSpeed = 80;
int maxSpeed = 255;
int motorSpeedL = 0;
int motorSpeedR = 0;

// Speed Smoothing
int prevMotorSpeedL = 0;
int prevMotorSpeedR = 0;
const float speedSmoothFactor = 0.35;  // Slightly more responsive

// Sharp Turn Detection (improved with derivative)
bool isSharpTurn = false;
int sharpTurnCounter = 0;
const int positionThresholdSharp = 2000;  // In raw 0-5000 scale
const float derivativeThresholdSharp = 800.0;  // Rate of position change

// Lost Line Detection
int lostLineCounter = 0;
const int lostLineThreshold = 40;
const int lostLineThresholdCritical = 120;  // Escalate recovery after this

// Recovery state machine
enum RecoveryState {
  NORMAL,
  MEMORY_SEARCH,
  BACKUP_SWEEP,
  ROTATE_SEARCH
};
RecoveryState recoveryState = NORMAL;
unsigned long recoveryStartTime = 0;

// Sensor Calibration (per-sensor min/max)
int sensorMin[numSensors];
int sensorMax[numSensors];
const int noiseFloor = 30;  // Ignore values below this in normalized scale

// Voltage Monitoring
unsigned long lastVccCheck = 0;
const unsigned long vccCheckInterval = 1000;

// Timing
unsigned long lastPIDUpdate = 0;
const unsigned long pidUpdateInterval = 5;


// Blink LED utility function
void blinkLed(int times, int delayMs) {
  for (int i = 0; i < times; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(delayMs);
    digitalWrite(LED_BUILTIN, LOW);
    delay(delayMs);
  }
}

void setup() {
  Serial.begin(9600);
  
  pinMode(LED_BUILTIN, OUTPUT);  // Enable the built-in LED pin as output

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

  Serial.println("=== IMPROVED LINE FOLLOWER - CENTROID METHOD ===");
  calibrateSensors();
  Serial.println("\nStarting in 2 seconds...");
  delay(2000);
  Serial.println("GO!\n");
}

void loop() {
  // Monitor battery voltage
  if (millis() - lastVccCheck >= vccCheckInterval) {
    long vcc = readVcc();
    Serial.print("Vcc (mV): ");
    Serial.println(vcc);
    lastVccCheck = millis();
  }

  // PID control loop
  if (millis() - lastPIDUpdate >= pidUpdateInterval) {
    lastPIDUpdate = millis();
    
    readLineSensors();
    calculateLinePositionCentroid();

    // Detect sharp turns using position AND derivative
    float positionChange = abs(linePosition - lastValidPosition);
    isSharpTurn = (abs(linePosition) > positionThresholdSharp) || 
                  (positionChange > derivativeThresholdSharp);
    
    if (isSharpTurn) sharpTurnCounter++;
    else sharpTurnCounter = max(0, sharpTurnCounter - 1);

    // Track lost line status with recovery state machine
    if (linePosition == 9999) {  // Lost line indicator
      lostLineCounter++;
      handleLineRecovery();
    } else {
      lostLineCounter = 0;
      recoveryState = NORMAL;
    }

    // Calculate PID components
    error = linePositionScaled - setPoint;
    P = error;
    
    // Integral windup prevention
    if (isSharpTurn || lostLineCounter > lostLineThreshold) {
      I *= 0.8;
    } else {
      I += error;
    }
    I = constrain(I, -50, 50);
    
    D = error - previousError;
    previousError = error;

    // Calculate PID output (negative for correct steering direction)
    pidValue = -((Kp * P) + (Ki * I) + (Kd * D));

    // Adjust base speed based on conditions
    int adjustedBaseSpeed = baseSpeed;
    
    if (isSharpTurn && sharpTurnCounter > 2) {
      adjustedBaseSpeed = baseSpeed * 0.7;  // Slow down for sharp turns
    } 
    else if (abs(error) < 3 && lostLineCounter == 0) {
      adjustedBaseSpeed = baseSpeed * 1.1;  // Speed up on straight
      adjustedBaseSpeed = constrain(adjustedBaseSpeed, 0, 220);
    }
    
    if (lostLineCounter > lostLineThreshold) {
      adjustedBaseSpeed = baseSpeed * 0.6;  // Slow search when lost
    }

    // Calculate motor speeds
    motorSpeedL = adjustedBaseSpeed - pidValue;
    motorSpeedR = adjustedBaseSpeed + pidValue;
    motorSpeedL = constrain(motorSpeedL, -220, 220);
    motorSpeedR = constrain(motorSpeedR, -220, 220);

    // Apply speed smoothing
    motorSpeedL = (speedSmoothFactor * prevMotorSpeedL) + 
                  ((1 - speedSmoothFactor) * motorSpeedL);
    motorSpeedR = (speedSmoothFactor * prevMotorSpeedR) + 
                  ((1 - speedSmoothFactor) * motorSpeedR);
    prevMotorSpeedL = motorSpeedL;
    prevMotorSpeedR = motorSpeedR;

    // Enforce minimum speed threshold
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
  // Initialize min/max arrays
  for (int i = 0; i < numSensors; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }
  
  Serial.println("\n=== SENSOR CALIBRATION ===");
  Serial.println("Step 1: Place on WHITE surface (3 sec)");
  delay(3000);
  
  // Calibrate on white (high values)
  for (int i = 0; i < 50; i++) {
    for (int j = 0; j < numSensors; j++) {
      int val = analogRead(irPins[j]);
      if (val > sensorMax[j]) sensorMax[j] = val;
    }
    delay(20);
  }
  
  // Blink built-in LED 3 times after white calibration
  blinkLed(3, 200);
  
  Serial.println("Step 2: Place on BLACK line (3 sec)");
  delay(3000);
  
  // Calibrate on black (low values)
  for (int i = 0; i < 50; i++) {
    for (int j = 0; j < numSensors; j++) {
      int val = analogRead(irPins[j]);
      if (val < sensorMin[j]) sensorMin[j] = val;
    }
    delay(20);
  }
  
  // Blink built-in LED 3 times after black calibration
  blinkLed(3, 200);
  
  // Display calibration results
  Serial.println("\n=== CALIBRATION RESULTS ===");
  for (int i = 0; i < numSensors; i++) {
    Serial.print("Sensor ");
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
  // Implements weighted centroid algorithm similar to Pololu readLine()
  // Returns position in 0-5000 scale, centered to -2500 to +2500
  
  long numerator = 0;
  long denominator = 0;
  int maxValue = 0;
  int maxIndex = -1;
  
  for (int i = 0; i < numSensors; i++) {
    int raw = sensorValues[i];
    int mn = sensorMin[i];
    int mx = sensorMax[i];
    
    // Prevent division by zero
    if (mx <= mn) mx = mn + 1;
    
    // Clamp to calibrated range
    int clipped = constrain(raw, mn, mx);
    
    // Normalize to 0-1000 "blackness" (black = high, white = low)
    // Invert since lower raw value = blacker line
    int normalized = map(mx - clipped, 0, mx - mn, 0, 1000);
    
    // Apply noise floor
    if (normalized < noiseFloor) normalized = 0;
    
    // Track maximum for lost-line direction memory
    if (normalized > maxValue) {
      maxValue = normalized;
      maxIndex = i;
    }
    
    // Accumulate weighted position
    // Position scale: sensor 0 = 0, sensor 5 = 5000
    numerator += (long)normalized * (i * 1000);
    denominator += normalized;
  }
  
  // Calculate final position
  if (denominator == 0) {
    // Line completely lost - mark for recovery
    linePosition = 9999;  // Lost indicator
    linePositionScaled = (lastValidPosition >= 0) ? 15 : -15;
  } else {
    // Calculate centroid position (0 to 5000)
    long rawPosition = numerator / denominator;
    
    // Center to -2500 to +2500 range
    linePosition = rawPosition - 2500;
    
    // Scale to -25 to +25 for PID (divide by 100)
    linePositionScaled = linePosition / 100;
    
    // Update last valid position
    lastValidPosition = linePosition;
    
    // Optional: Mark sharp turn if extreme sensor dominates
    if (maxIndex == 0 || maxIndex == numSensors - 1) {
      if (denominator < 2000) {  // Only one side seeing line strongly
        isSharpTurn = true;
      }
    }
  }
}

void setMotorSpeed(int leftSpeed, int rightSpeed) {
  // Left Motor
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

  // Right Motor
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

void printDebugInfo() {
  // Print raw sensor values
  Serial.print("RAW:[");
  for (int i = 0; i < numSensors; i++) {
    Serial.print(sensorValues[i]);
    if (i < numSensors - 1) Serial.print(",");
  }
  Serial.print("] ");

  // Print normalized values (for debugging)
  Serial.print("NORM:[");
  for (int i = 0; i < numSensors; i++) {
    int raw = sensorValues[i];
    int mn = sensorMin[i];
    int mx = sensorMax[i];
    if (mx <= mn) mx = mn + 1;
    int clipped = constrain(raw, mn, mx);
    int normalized = map(mx - clipped, 0, mx - mn, 0, 1000);
    if (normalized < noiseFloor) normalized = 0;
    Serial.print(normalized);
    if (i < numSensors - 1) Serial.print(",");
  }
  Serial.print("] ");

  // Position information
  Serial.print("Pos:");
  if (linePosition == 9999) {
    Serial.print("LOST");
  } else {
    Serial.print(linePosition);
  }
  Serial.print("(");
  Serial.print(linePositionScaled);
  Serial.print(") ");
  
  Serial.print("Err:");
  Serial.print(error, 1);
  Serial.print(" ");

  // Line status
  if (linePosition == 9999) {
    Serial.print("LINE-LOST");
  } else if (abs(error) < 3) {
    Serial.print("ON-LINE");
  } else if (error < 0) {
    Serial.print("LINE-LEFT->STEER-LEFT");
  } else {
    Serial.print("LINE-RIGHT->STEER-RIGHT");
  }

  if (lostLineCounter > lostLineThreshold) Serial.print(" [LOST]");
  if (isSharpTurn) Serial.print(" [SHARP]");

  // Motor status
  Serial.print(" | Motors: L=");
  if (motorSpeedL > 5) {
    Serial.print("FWD(");
    Serial.print((int)motorSpeedL);
    Serial.print(")");
  } else if (motorSpeedL < -5) {
    Serial.print("REV(");
    Serial.print((int)abs(motorSpeedL));
    Serial.print(")");
  } else {
    Serial.print("STOP");
  }

  Serial.print(" R=");
  if (motorSpeedR > 5) {
    Serial.print("FWD(");
    Serial.print((int)motorSpeedR);
    Serial.print(")");
  } else if (motorSpeedR < -5) {
    Serial.print("REV(");
    Serial.print((int)abs(motorSpeedR));
    Serial.print(")");
  } else {
    Serial.print("STOP");
  }

  // Movement direction
  Serial.print(" => ");
  if (motorSpeedL > 5 && motorSpeedR > 5) {
    if (motorSpeedL > motorSpeedR + 20) {
      Serial.print("ROTATING-RIGHT");
    } else if (motorSpeedR > motorSpeedL + 20) {
      Serial.print("ROTATING-LEFT");
    } else {
      Serial.print("MOVING-FORWARD");
    }
  } else if (motorSpeedL < -5 && motorSpeedR < -5) {
    Serial.print("MOVING-BACKWARD");
  } else if (motorSpeedL > 5 && motorSpeedR < -5) {
    Serial.print("SPIN-RIGHT");
  } else if (motorSpeedL < -5 && motorSpeedR > 5) {
    Serial.print("SPIN-LEFT");
  } else {
    Serial.print("STOPPED");
  }

  Serial.println();
}

void handleLineRecovery() {
  // Forward-biased recovery logic to prevent backtracking
  
  if (lostLineCounter < lostLineThreshold) {
    // Stage 1: NORMAL - gentle memory-based steering
    recoveryState = NORMAL;
    linePositionScaled = (lastValidPosition >= 0) ? 15 : -15;
    
  } else if (lostLineCounter < lostLineThreshold * 2) {
    // Stage 2: MEMORY_SEARCH - stronger bias in last direction
    if (recoveryState != MEMORY_SEARCH) {
      recoveryState = MEMORY_SEARCH;
      recoveryStartTime = millis();
    }
    linePositionScaled = (lastValidPosition >= 0) ? 25 : -25;
    
  } else if (lostLineCounter < lostLineThresholdCritical) {
    // Stage 3: BACKUP_SWEEP - brief backup then forward sweep
    if (recoveryState != BACKUP_SWEEP) {
      recoveryState = BACKUP_SWEEP;
      recoveryStartTime = millis();
      Serial.println("[RECOVERY] Backup & Sweep");
      
      // Brief backup
      setMotorSpeed(-120, -120);
      delay(200);
      stopMotors();
      delay(100);
      
      // Sweep left (limited angle, ~30-40 degrees)
      setMotorSpeed(-100, 100);
      delay(250);
      
      // Check if line found
      readLineSensors();
      calculateLinePositionCentroid();
      if (linePosition != 9999) {
        Serial.println("[RECOVERY] Line found during left sweep!");
        lostLineCounter = 0;
        recoveryState = NORMAL;
        return;
      }
      
      // Sweep right (limited angle)
      setMotorSpeed(100, -100);
      delay(500);  // Return to center + sweep right
      
      readLineSensors();
      calculateLinePositionCentroid();
      if (linePosition != 9999) {
        Serial.println("[RECOVERY] Line found during right sweep!");
        lostLineCounter = 0;
        recoveryState = NORMAL;
        return;
      }
      
      // Return approximately to center
      setMotorSpeed(-100, 100);
      delay(250);
      stopMotors();
    }
    
    // Continue gentle forward movement during sweep phase
    linePositionScaled = (lastValidPosition >= 0) ? 20 : -20;
    
  } else {
    // Stage 4: ROTATE_SEARCH - slow rotation in place (last resort)
    if (recoveryState != ROTATE_SEARCH) {
      recoveryState = ROTATE_SEARCH;
      recoveryStartTime = millis();
      Serial.println("[RECOVERY] Critical loss - rotating search");
    }
    
    // Rotate slowly in last known direction
    int rotateDir = (lastValidPosition >= 0) ? 1 : -1;
    setMotorSpeed(80 * rotateDir, -80 * rotateDir);
    
    // Check frequently for line
    if (millis() % 50 == 0) {
      readLineSensors();
      calculateLinePositionCentroid();
      if (linePosition != 9999) {
        Serial.println("[RECOVERY] Line found during rotation!");
        lostLineCounter = 0;
        recoveryState = NORMAL;
        stopMotors();
        delay(100);
        // Move forward briefly to re-establish position
        setMotorSpeed(120, 120);
        delay(200);
        return;
      }
    }
    
    // After full rotation attempt, reverse direction
    if (millis() - recoveryStartTime > 2000) {
      Serial.println("[RECOVERY] Reversing search direction");
      lastValidPosition = -lastValidPosition;
      recoveryStartTime = millis();
    }
  }
}
