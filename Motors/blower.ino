// Blower suction level test (Table 5-9) - Arduino Uno
// Open the Serial Monitor at 115200 baud, line ending "Newline" (or "No line ending" also works).
//   1 = low   2 = medium   3 = high   0 = off
// Each run stops by itself after RUN_MS. Read the current on your supply/meter (or do the
// pickup test) while it runs, and write the result next to the duty it printed.

// >>> Set these three to match how YOUR blower is wired <<<
const int BLOWER_EN  = 11;   // PWM pin to the L298N enable pin for the blower (must be a ~ pin)
const int BLOWER_IN1 = 13;   // direction pins on that L298N. Use -1 if the blower is not on
const int BLOWER_IN2 = A0;   // an L298N channel (e.g. a MOSFET) and has no direction pins.

// Duty levels in percent - change to match what your final code uses
const int DUTY_LOW = 40, DUTY_MED = 70, DUTY_HIGH = 100;
const unsigned long RUN_MS = 10000UL;

unsigned long runStart = 0;
bool running = false;

void blowerOff() {
  analogWrite(BLOWER_EN, 0);
  if (BLOWER_IN1 >= 0) digitalWrite(BLOWER_IN1, LOW);
  if (BLOWER_IN2 >= 0) digitalWrite(BLOWER_IN2, LOW);
  running = false;
}

void blowerOn(int dutyPercent, const char *name) {
  int pwm = map(dutyPercent, 0, 100, 0, 255);
  if (BLOWER_IN1 >= 0) digitalWrite(BLOWER_IN1, HIGH);
  if (BLOWER_IN2 >= 0) digitalWrite(BLOWER_IN2, LOW);
  analogWrite(BLOWER_EN, pwm);
  runStart = millis();
  running = true;
  Serial.print(name);
  Serial.print(": duty ");
  Serial.print(dutyPercent);
  Serial.print("% (PWM ");
  Serial.print(pwm);
  Serial.print("/255) running for ");
  Serial.print(RUN_MS / 1000);
  Serial.println(" s - read your meter now");
}

void setup() {
  Serial.begin(115200);
  pinMode(BLOWER_EN, OUTPUT);
  if (BLOWER_IN1 >= 0) pinMode(BLOWER_IN1, OUTPUT);
  if (BLOWER_IN2 >= 0) pinMode(BLOWER_IN2, OUTPUT);
  blowerOff();
  Serial.println("Blower test: 1=low 2=medium 3=high 0=off");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if      (c == '1') blowerOn(DUTY_LOW,  "LOW");
    else if (c == '2') blowerOn(DUTY_MED,  "MEDIUM");
    else if (c == '3') blowerOn(DUTY_HIGH, "HIGH");
    else if (c == '0') { blowerOff(); Serial.println("OFF"); }
  }
  if (running && millis() - runStart >= RUN_MS) {
    blowerOff();
    Serial.println("Done - OFF. Write down your reading.");
  }
}