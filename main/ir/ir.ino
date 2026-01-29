// ===== IR SENSOR ARRAY TESTER - FASTER ADC (NO MOTORS) =====
// Tests 8 QTR Analog Sensors: Calibration + Continuous Reading + Centroid
// Fixed: Faster ADC prescaler for reduced sensor read delays

// IR Sensor Array (8 QTR Analog Sensors)
const int irPins[] = {A0, A1, A2, A3, A4, A5, A6, A7};
const int numSensors = 8;
int sensorValues[numSensors];

// Line Position Variables (centroid-based)
int linePosition = 0;        // Range: -3500 to +3500 in raw scale
int linePositionScaled = 0;  // Range: -35 to +35
int lastValidPosition = 0;

// Sensor Calibration (per-sensor min/max)
int sensorMin[numSensors];
int sensorMax[numSensors];
const int noiseFloor = 30;  // Ignore values below this in normalized scale

void setup() {
  Serial.begin(9600);

  // FAST ADC FIX: Set prescaler to 16 (~76kHz clock, ~13us per read)
  ADCSRA = (ADCSRA & 0xf8) | 0x04;  // 0x04 = prescaler 16

  // Configure sensor pins
  for (int i = 0; i < numSensors; i++) {
    pinMode(irPins[i], INPUT);
  }

  Serial.println("=== IR SENSOR ARRAY TESTER - FAST ADC ===");
  Serial.println("ADC now ~6x faster! Response should feel instant.");
  calibrateSensors();
  Serial.println("\n=== CONTINUOUS READING STARTED (100Hz) ===");
  Serial.println("Move sensors over white/black line to test.");
  Serial.println("Format: RAW[] NORM[] Pos(status) | Lost Counter: X\n");
}

void loop() {
  readLineSensors();
  calculateLinePositionCentroid();
  
  // Print debug info (simplified, no motors)
  printSensorDebug();
  
  delay(10);  // Fast sample rate: 100Hz for responsive testing
}

void calibrateSensors() {
  // Initialize min/max arrays
  for (int i = 0; i < numSensors; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }
  
  Serial.println("\n=== SENSOR CALIBRATION (FAST MODE) ===");
  Serial.println("Step 1: Place on WHITE surface (3 sec)");
  delay(3000);
  
  // Calibrate on white (high values) - faster now!
  for (int i = 0; i < 50; i++) {
    for (int j = 0; j < numSensors; j++) {
      int val = analogRead(irPins[j]);
      if (val > sensorMax[j]) sensorMax[j] = val;
    }
    delay(10);  // Shorter delay for quicker cal
  }
  
  Serial.println("Step 2: Place on BLACK line (3 sec)");
  delay(3000);
  
  // Calibrate on black (low values)
  for (int i = 0; i < 50; i++) {
    for (int j = 0; j < numSensors; j++) {
      int val = analogRead(irPins[j]);
      if (val < sensorMin[j]) sensorMin[j] = val;
    }
    delay(10);  // Shorter delay
  }
  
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
  // Implements weighted centroid algorithm
  // Returns position in 0-7000 scale, centered to -3500 to +3500
  
  long numerator = 0;
  long denominator = 0;
  
  // Calculate normalized "blackness" values and weighted sum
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
    
    // Accumulate weighted position
    // Position scale: sensor 0 = 0, sensor 7 = 7000
    numerator += (long)normalized * (i * 1000);
    denominator += normalized;
  }
  
  // Calculate final position
  static int testLostCounter = 0;  // Persistent across loops for demo
  if (denominator == 0) {
    // Line completely lost
    linePosition = 9999;  // Lost indicator
    linePositionScaled = (lastValidPosition >= 0) ? 35 : -35;
    testLostCounter++;
  } else {
    // Calculate centroid position (0 to 7000)
    long rawPosition = numerator / denominator;
    
    // Center to -3500 to +3500 range
    linePosition = rawPosition - 3500;
    
    // Scale to -35 to +35 for PID (divide by 100)
    linePositionScaled = linePosition / 100;
    
    // Update last valid position
    lastValidPosition = linePosition;
    testLostCounter = 0;
  }
}

void printSensorDebug() {
  static int testLostCounter = 0;  // Would be tracked in full code
  
  // Print raw sensor values
  Serial.print("RAW:[");
  for (int i = 0; i < numSensors; i++) {
    Serial.print(sensorValues[i]);
    if (i < numSensors - 1) Serial.print(",");
  }
  Serial.print("] ");

  // Print normalized values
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
    Serial.print("(");
    Serial.print(linePositionScaled);
    Serial.print(")");
  }
  
  // Line status
  if (linePosition == 9999) {
    Serial.print(" (LINE-LOST)");
  } else if (abs(linePositionScaled) < 3) {
    Serial.print(" (ON-LINE)");
  } else if (linePositionScaled < 0) {
    Serial.print(" (LINE-LEFT)");
  } else {
    Serial.print(" (LINE-RIGHT)");
  }

  Serial.print(" | Lost Counter: ");
  Serial.println(testLostCounter);
}