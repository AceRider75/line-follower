const int ENA = 9;
const int IN1 = 3;
const int IN2 = 4;
const int ENB = 5;
const int IN3 = 6;
const int IN4 = 7;

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // // Set both motors forward (modify HIGH/LOW for reverse as needed)
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

   // Set both motors to max speed
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
}

void loop() {
  // Motors run at max speed in setup, no code needed here
}
