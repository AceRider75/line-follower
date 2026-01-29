#include <Arduino.h>
#include <EEPROM.h>
#include <AFMotor.h> 
#include <NewPing.h> 

// Pins
const uint8_t irPins[] = {A0, A1, A2, A3, A4, A5};
const uint8_t NUM_SENSORS = sizeof(irPins) / sizeof(irPins[0]);
const int8_t LED_ENABLE_PIN = -1;
const bool WHITE_LINE = false;
// const uint8_t ENA = 9;  // PWM
// const uint8_t IN1 = 3;
// const uint8_t IN2 = 4;
// const uint8_t ENB = 5;  // PWM
// const uint8_t IN3 = 6;
// const uint8_t IN4 = 7;
// const uint8_t BLINK_PIN = 13;
AF_DCMotor motorL(2); // Left motor on M1
AF_DCMotor motorR(3); // Right motor on M2
// TUNED PARAMETERS FOR BETTER TURNING
float Kp = 8.0f, Ki = 0.005f, Kd = 15.0f;  // Much more aggressive Kp, lower Ki
int baseSpeed = 100, minSpeed = 0, maxSpeed = 255;  // Slower base, allow 0 speed for sharp turns
const unsigned long pidUpdateInterval = 5;
const unsigned long vccCheckInterval = 1000;
const unsigned long debugInterval = 100;  // Print every 100ms
const bool LOG_RAWS_EVERY_100_LOOPS = false;  // Disable for cleaner logs
const float directionThreshold = 5.0f;

const int positionThresholdSharp = 1200;  // Detect sharp turns earlier
const float derivativeThresholdSharp = 500.0f;
const int lostLineThreshold = 40;

const uint16_t EEPROM_MAGIC = 0x51A1;
const int EEPROM_ADDR = 0;
const int ADC_MAX = 1023;

// Globals
uint16_t sensorMinOn[NUM_SENSORS], sensorMaxOn[NUM_SENSORS];
uint16_t sensorMinOff[NUM_SENSORS], sensorMaxOff[NUM_SENSORS];
uint16_t rawOn[NUM_SENSORS], rawOff[NUM_SENSORS];
int normVal[NUM_SENSORS];

float error=0, P=0, I=0, D=0, previousError=0, pidValue=0;
int linePosition=0, linePositionScaled=0, lastValidPosition=0, setPoint=0;
bool isSharpTurn=false; int sharpTurnCounter=0; int lostLineCounter=0;
int motorSpeedL=0, motorSpeedR=0, prevMotorSpeedL=0, prevMotorSpeedR=0;
const float speedSmoothFactor=0.25f;  // Less smoothing for faster response

unsigned long lastVccCheck=0, lastPIDUpdate=0, lastDebugPrint=0;
int loopCounter = 0;

struct CalBlock {
  uint16_t minOn[NUM_SENSORS], maxOn[NUM_SENSORS];
  uint16_t minOff[NUM_SENSORS], maxOff[NUM_SENSORS];
  uint16_t magic;
};

bool loadCalibrationEEPROM() {
  CalBlock blk;
  EEPROM.get(EEPROM_ADDR, blk);
  if (blk.magic != EEPROM_MAGIC) return false;
  for (uint8_t i=0; i<NUM_SENSORS; i++){
    sensorMinOn[i]=blk.minOn[i];
    sensorMaxOn[i]=blk.maxOn[i];
    sensorMinOff[i]=blk.minOff[i];
    sensorMaxOff[i]=blk.maxOff[i];
  }
  return true;
}

void saveCalibrationEEPROM() {
  CalBlock blk;
  for (uint8_t i=0; i<NUM_SENSORS; i++){
    blk.minOn[i]=sensorMinOn[i];
    blk.maxOn[i]=sensorMaxOn[i];
    blk.minOff[i]=sensorMinOff[i];
    blk.maxOff[i]=sensorMaxOff[i];
  }
  blk.magic=EEPROM_MAGIC;
  EEPROM.put(EEPROM_ADDR, blk);
}

long readVcc() {
#if defined(ADMUX)
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  uint8_t low = ADCL, high = ADCH;
  long result = (high<<8) | low;
  return 1125300L / result;
#else
  return 0;
#endif
}

void stopMotors(){
  // digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH); analogWrite(ENA, 0);
  // digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH); analogWrite(ENB, 0);
  // motorL.setSpeed(0); // setSpeed(0) is equivalent to run(RELEASE)
  // motorR.setSpeed(0);
  motorL.run(RELEASE); 
  motorR.run(RELEASE);
}

// void setMotorRaw(int leftSpeed, int rightSpeed){
//   // Left motor (positive = forward) - BACK TO ORIGINAL
//   if (abs(leftSpeed)<5){ 
//     digitalWrite(IN1,HIGH); 
//     digitalWrite(IN2,HIGH); 
//     analogWrite(ENA,0); 
//   }
//   else if (leftSpeed>0){ 
//     digitalWrite(IN1,HIGH); 
//     digitalWrite(IN2,LOW); 
//     analogWrite(ENA, constrain(leftSpeed,0,255)); 
//   }
//   else { 
//     digitalWrite(IN1,LOW); 
//     digitalWrite(IN2,HIGH); 
//     analogWrite(ENA, constrain(-leftSpeed,0,255)); 
//   }
  
//   // Right motor (positive = forward) - DIRECTION REVERSED
//   if (abs(rightSpeed)<5){ 
//     digitalWrite(IN3,HIGH); 
//     digitalWrite(IN4,HIGH); 
//     analogWrite(ENB,0); 
//   }
//   else if (rightSpeed>0){ 
//     digitalWrite(IN3,HIGH);
//     digitalWrite(IN4,LOW);
//     analogWrite(ENB, constrain(rightSpeed,0,255)); 
//   }
//   else { 
//     digitalWrite(IN3,LOW);
//     digitalWrite(IN4,HIGH);
//     analogWrite(ENB, constrain(-rightSpeed,0,255)); 
//   }
// }

void setMotorRaw(int leftSpeed, int rightSpeed){
  // Left motor
  int absLeftSpeed = abs(leftSpeed);
  motorL.setSpeed(constrain(absLeftSpeed, 0, 255)); 
  
  if (absLeftSpeed < 5) { // Stop/Coast if speed is near zero
    motorL.run(RELEASE); 
  } else if (leftSpeed > 0){ 
    motorL.run(FORWARD); 
  } else { // leftSpeed < 0
    motorL.run(BACKWARD); 
  }
  
  // Right motor
  int absRightSpeed = abs(rightSpeed);
  motorR.setSpeed(constrain(absRightSpeed, 0, 255));
  
  if (absRightSpeed < 5) {
    motorR.run(RELEASE); 
  } else if (rightSpeed > 0){ 
    // REVERSED: If positive speed is desired for FORWARD motion, but
    // the motor is turning BACKWARD due to physical wiring, swap the command.
    motorR.run(BACKWARD); // <<<-- CHANGED
  } else { // rightSpeed < 0
    motorR.run(FORWARD);  // <<<-- CHANGED
}
void blink(int times, int durationMs = 200) {
  for (int i = 0; i < times; i++) {
    digitalWrite(BLINK_PIN, HIGH);
    delay(durationMs);
    digitalWrite(BLINK_PIN, LOW);
    delay(durationMs);
  }
}
}
void readSensorsOn(uint16_t* out){
  if (LED_ENABLE_PIN >= 0) digitalWrite(LED_ENABLE_PIN, HIGH);
  delayMicroseconds(200);
  for (uint8_t i=0; i<NUM_SENSORS; i++) out[i]=analogRead(irPins[i]);
}

void readSensorsOff(uint16_t* out){
  if (LED_ENABLE_PIN >= 0) digitalWrite(LED_ENABLE_PIN, LOW);
  delayMicroseconds(200);
  for (uint8_t i=0; i<NUM_SENSORS; i++) out[i]=analogRead(irPins[i]);
}

void computeNormalized(){
  if (LED_ENABLE_PIN >= 0){
    for (uint8_t i=0; i<NUM_SENSORS; i++){
      int corrected = (int)rawOn[i] + ADC_MAX - (int)rawOff[i];
      if (corrected<0) corrected=0; if (corrected>ADC_MAX) corrected=ADC_MAX;
      int mn = sensorMinOn[i]; int mx = sensorMaxOn[i]; if (mx<=mn) mx = mn+1;
      int clipped = constrain(corrected, mn, mx);
      int val = map(mx - clipped, 0, mx - mn, 0, 1000);
      normVal[i] = WHITE_LINE ? (1000 - val) : val;
    }
  } else {
    for (uint8_t i=0; i<NUM_SENSORS; i++){
      int raw = rawOn[i];
      int mn = sensorMinOn[i]; int mx = sensorMaxOn[i]; if (mx<=mn) mx = mn+1;
      int clipped = constrain(raw, mn, mx);
      int val = map(mx - clipped, 0, mx - mn, 0, 1000);
      normVal[i] = WHITE_LINE ? (1000 - val) : val;
    }
  }
}

int computePosition0to5000(bool& lost){
  long numerator=0; long denominator=0;
  for (uint8_t i=0; i<NUM_SENSORS; i++){
    int v = normVal[i];
    numerator += (long)v * (i*1000L);
    denominator += v;
  }
  if (denominator==0){ lost=true; return (lastValidPosition >= 0)? 5000 : 0; }
  lost=false; long pos = numerator / denominator; return (int)pos;
}

void initCalibrationArrays(){
  for (uint8_t i=0; i<NUM_SENSORS; i++){
    sensorMinOn[i]=ADC_MAX; sensorMaxOn[i]=0;
    sensorMinOff[i]=ADC_MAX; sensorMaxOff[i]=0;
  }
}

void updateCalibrationSamples(){
  readSensorsOn(rawOn);
  for (uint8_t i=0; i<NUM_SENSORS; i++){
    if (rawOn[i]<sensorMinOn[i]) sensorMinOn[i]=rawOn[i];
    if (rawOn[i]>sensorMaxOn[i]) sensorMaxOn[i]=rawOn[i];
  }
  if (LED_ENABLE_PIN >= 0){
    readSensorsOff(rawOff);
    for (uint8_t i=0; i<NUM_SENSORS; i++){
      if (rawOff[i]<sensorMinOff[i]) sensorMinOff[i]=rawOff[i];
      if (rawOff[i]>sensorMaxOff[i]) sensorMaxOff[i]=rawOff[i];
    }
  }
}

void printCalibrationDetails() {
  Serial.println(F("\n=== CALIBRATION DETAILS ==="));
  Serial.println(F("Sensor | MinOn | MaxOn"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(F("S")); Serial.print(i); Serial.print(F(" | "));
    Serial.print(sensorMinOn[i]); Serial.print(F(" | "));
    Serial.println(sensorMaxOn[i]);
  }
  Serial.println(F("===========================\n"));
}

void doManualCalibration(){
  Serial.println(F("Manual Calibration: Place on white background for 3 seconds."));
  unsigned long t0 = millis();
  while (millis() - t0 < 3000) {
    updateCalibrationSamples();
    delay(50);
  }
  Serial.println(F("White calibration complete. Blinking..."));
  blink(5, 100);
  Serial.println(F("Now place on black line for 3 seconds."));
  t0 = millis();
  while (millis() - t0 < 3000) {
    updateCalibrationSamples();
    delay(50);
  }
  Serial.println(F("Black calibration complete. Waiting 2 seconds..."));
  delay(2000);
  stopMotors();
  printCalibrationDetails();
}

void printDebug(uint16_t pos0to5000, long sumNorm, int adjustedBaseSpeed) {
  String direction = "STRAIGHT";
  if (pidValue > directionThreshold) direction = "RIGHT >>";
  else if (pidValue < -directionThreshold) direction = "<< LEFT";
  
  Serial.println(F("\n--- LINE FOLLOWER ---"));
  Serial.print(F("Pos:")); Serial.print(pos0to5000); 
  Serial.print(F(" Err:")); Serial.print(linePositionScaled);
  Serial.print(F(" Dir:")); Serial.println(direction);
  Serial.print(F("PID: P=")); Serial.print(P,1); 
  Serial.print(F(" I=")); Serial.print(I,1); 
  Serial.print(F(" D=")); Serial.print(D,1);
  Serial.print(F(" Total=")); Serial.println(pidValue,1);
  Serial.print(F("Motors: L=")); Serial.print(motorSpeedL); 
  Serial.print(F(" R=")); Serial.println(motorSpeedR);
  Serial.print(F("Speed:")); Serial.print(adjustedBaseSpeed);
  if (isSharpTurn) Serial.print(F(" [SHARP TURN]"));
  if (lostLineCounter > lostLineThreshold) Serial.print(F(" [LOST!]"));
  Serial.println();
  Serial.print(F("Sensors:["));
  for (uint8_t i=0; i<NUM_SENSORS; i++){ 
    Serial.print(normVal[i]); 
    if (i<NUM_SENSORS-1) Serial.print(F(","));
  }
  Serial.println(F("]"));
  Serial.println(F("--------------------"));
}

void testForwardRun() {
  Serial.println(F("Testing forward motion for 2 seconds..."));
  unsigned long t0 = millis();
  while (millis() - t0 < 2000) {
    setMotorRaw(baseSpeed, baseSpeed);
    delay(50);
  }
  stopMotors();
  Serial.println(F("Forward test complete."));
}

// void setup(){
//   Serial.begin(115200);
//   pinMode(ENA,OUTPUT); pinMode(ENB,OUTPUT);
//   pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT); pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
//   pinMode(BLINK_PIN, OUTPUT);
//   stopMotors();
//   if (LED_ENABLE_PIN >= 0) { pinMode(LED_ENABLE_PIN, OUTPUT); digitalWrite(LED_ENABLE_PIN, HIGH); }
  
//   Serial.println(F("\n*** AGGRESSIVE LINE FOLLOWER ***"));
//   Serial.println(F("Config: Slower base speed, higher Kp for sharp turns"));
  
//   initCalibrationArrays();
//   doManualCalibration();
//   saveCalibrationEEPROM();
//   Serial.println(F("Calibration saved."));
//   testForwardRun();
//   delay(300);
//   Serial.println(F("GO! Starting line following..."));
// }
void setup(){
  Serial.begin(115200);
  
  // Remove these direct pin setup lines
  /*
  pinMode(ENA,OUTPUT); pinMode(ENB,OUTPUT);
  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT); pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  */
  
  pinMode(BLINK_PIN, OUTPUT);
  stopMotors();
  if (LED_ENABLE_PIN >= 0) { pinMode(LED_ENABLE_PIN, OUTPUT); digitalWrite(LED_ENABLE_PIN, HIGH); }
  
  Serial.println(F("\n*** AGGRESSIVE LINE FOLLOWER (AFMotor) ***"));
  Serial.println(F("Config: Slower base speed, higher Kp for sharp turns"));
  
  initCalibrationArrays();
  doManualCalibration();
  saveCalibrationEEPROM();
  Serial.println(F("Calibration saved."));
  testForwardRun();
  delay(300);
  Serial.println(F("GO! Starting line following..."));
}
void loop(){
  if (millis()-lastVccCheck >= vccCheckInterval){
    Serial.print(F("[VCC] ")); Serial.print(readVcc()); Serial.println(F(" mV"));
    lastVccCheck = millis();
  }
  
  if (millis()-lastPIDUpdate >= pidUpdateInterval){
    lastPIDUpdate = millis();
    loopCounter++;
    
    readSensorsOn(rawOn);
    if (LED_ENABLE_PIN >= 0) readSensorsOff(rawOff);
    computeNormalized();
    
    bool lost=false;
    uint16_t pos = computePosition0to5000(lost);
    linePosition = (int)pos - 2500;
    linePositionScaled = linePosition / 100;
    
    float positionChange = abs((float)(linePosition - lastValidPosition));
    isSharpTurn = (abs(linePosition)>positionThresholdSharp) || (positionChange>derivativeThresholdSharp);
    sharpTurnCounter = isSharpTurn ? (sharpTurnCounter+1) : max(0, sharpTurnCounter-1);
    
    long sumNorm=0; 
    for (uint8_t i=0; i<NUM_SENSORS; i++) sumNorm += normVal[i];
    bool lostNow = lost || (sumNorm < 1200);
    if (lostNow) lostLineCounter++; else lostLineCounter=0;
    
    error = linePositionScaled - setPoint;
    P = error;
    
    bool decayI = (isSharpTurn || lostLineCounter>lostLineThreshold);
    if (decayI) { I *= 0.5f; } 
    else { I += error; }
    I = constrain(I, -100, 100);
    
    D = error - previousError;
    previousError = error;
    
    pidValue = (Kp*P) + (Ki*I) + (Kd*D);
    
    // Adaptive speed based on error
    int adjustedBaseSpeed = baseSpeed;
    if (isSharpTurn && sharpTurnCounter>2) {
      adjustedBaseSpeed = (int)(baseSpeed * 0.5f);  // Slow down MORE on sharp turns
    }
    else if (abs(error)<3 && lostLineCounter==0) {
      adjustedBaseSpeed = constrain((int)(baseSpeed*1.3f), 0, 150);  // Speed up on straight
    }
    
    if (lostLineCounter>lostLineThreshold) {
      adjustedBaseSpeed = (int)(baseSpeed * 0.4f);  // Very slow when lost
    }
    
    // Calculate motor speeds with aggressive PID
    int left = adjustedBaseSpeed - (int)pidValue;
    int right= adjustedBaseSpeed + (int)pidValue;
    
    // Allow wider range including reverse for sharp turns
    left  = constrain(left, -150, 200);
    right = constrain(right, -150, 200);
    
    // Smooth transition
    motorSpeedL = (int)(speedSmoothFactor*prevMotorSpeedL + ((1-speedSmoothFactor)*left));
    motorSpeedR = (int)(speedSmoothFactor*prevMotorSpeedR + ((1-speedSmoothFactor)*right));
    prevMotorSpeedL = motorSpeedL; 
    prevMotorSpeedR = motorSpeedR;
    
    // No minimum speed enforcement - allow 0 or even reverse
    setMotorRaw(motorSpeedL, motorSpeedR);
    
    if (!lostNow) lastValidPosition = linePosition;
    
    if (millis() - lastDebugPrint >= debugInterval) {
      printDebug(pos, sumNorm, adjustedBaseSpeed);
      lastDebugPrint = millis();
    }
  }
}