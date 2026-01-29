const int analogPin = A0;
const float Vref = 5.0; // Nano's default

void setup() {
  Serial.begin(9600);
}

void loop() {
  int value = analogRead(analogPin); // 0..1023
  float volts = (value * Vref) / 1023.0; // Scale to voltage
  Serial.print("Measured Voltage: ");
  Serial.println(volts, 3); // 3 decimal places
  delay(500);
}
