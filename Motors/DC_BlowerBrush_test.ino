// Blower + brush bench test (Arduino Uno), controlled from the Serial Monitor.
// Serial Monitor: 115200 baud, line ending "Newline".
//
//   S,<0-100>   blower speed in percent            e.g.  S,30
//   H,<-100..100> brush speed, negative = reverse  e.g.  H,40   H,-40
//   GO          blower 30 % + brush 40 % together (preset, edit below)
//   X           stop both
// START ORDER (the blower only starts if the PWM is already running when its power comes on):
//   1. Blower power switch OFF.   2. Send  GO  (or S,30).   3. Switch the blower power ON.
//
// Everything switches off by itself after FAILSAFE_MS without a command.
// For the bench use 60000 (60 s); put 3000 back if the Pi will be sending commands every second.

const int  BLOWER_PIN = 11;
const int  BLOWER_MAX = 90;           // percent cap: full power is too strong
const bool FAST_PWM   = true;         // pin 11 at ~31 kHz (Timer2). Pin 5 (brush) is not affected.
const int  KICK_PCT   = 80;           // short push so the blower starts from standstill
const int  KICK_MS    = 500;

const int BRUSH_EN  = 5;
const int BRUSH_IN1 = 4;
const int BRUSH_IN2 = 7;
const int BRUSH_MAX = 100;

const int GO_BLOWER = 30;             // preset for GO
const int GO_BRUSH  = 40;

const unsigned long FAILSAFE_MS = 60000;

unsigned long lastCmdMs = 0;
int blower = 0;                       // percent
int brush  = 0;                       // percent, negative = reverse

void setBlower(int d) {
  d = constrain(d, 0, BLOWER_MAX);
  if (blower == 0 && d > 0 && d < KICK_PCT) {          // from standstill: kick, then drop to the wanted level
    analogWrite(BLOWER_PIN, map(KICK_PCT, 0, 100, 0, 255));
    delay(KICK_MS);
  }
  analogWrite(BLOWER_PIN, map(d, 0, 100, 0, 255));
  blower = d;
}

void setBrush(int v) {
  v = constrain(v, -BRUSH_MAX, BRUSH_MAX);
  digitalWrite(BRUSH_IN1, v > 0 ? HIGH : LOW);
  digitalWrite(BRUSH_IN2, v < 0 ? HIGH : LOW);
  analogWrite(BRUSH_EN, map(abs(v), 0, 100, 0, 255));
  brush = v;
}

void report() {
  Serial.print("Blower ");
  Serial.print(blower);
  Serial.print(" %  |  Brush ");
  Serial.print(brush);
  Serial.println(" %");
}

void stopAll() {
  setBlower(0);
  setBrush(0);
}

void setup() {
  Serial.begin(115200);
  pinMode(BLOWER_PIN, OUTPUT);
  pinMode(BRUSH_EN, OUTPUT);
  pinMode(BRUSH_IN1, OUTPUT);
  pinMode(BRUSH_IN2, OUTPUT);
  stopAll();
  if (FAST_PWM) TCCR2B = (TCCR2B & 0xF8) | 0x01;       // Timer2 (pins 11 and 3) to ~31 kHz
  Serial.println("Ready: S,<0-100> blower | H,<-100..100> brush | GO | X");
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    line.toUpperCase();
    if (line.startsWith("S,")) {
      setBlower(line.substring(2).toInt());
      lastCmdMs = millis();
      report();
    } else if (line.startsWith("H,")) {
      setBrush(line.substring(2).toInt());
      lastCmdMs = millis();
      report();
    } else if (line == "GO") {
      setBlower(GO_BLOWER);
      setBrush(GO_BRUSH);
      lastCmdMs = millis();
      report();
    } else if (line == "X") {
      stopAll();
      report();
    }
  }
  if ((blower || brush) && millis() - lastCmdMs > FAILSAFE_MS) {   // nothing received: everything off
    stopAll();
    Serial.println("Failsafe: no command, everything off");
  }
}