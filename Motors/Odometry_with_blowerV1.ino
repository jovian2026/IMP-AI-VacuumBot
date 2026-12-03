// Odometry stream + exact moves
// Pi -> Uno:  M,l,r  drive with PWM    F,ticks,pwm  exact straight move
//             T,ticks,pwm  exact turn (positive = left)
//             B  brake    R  zero the counts
//             S,percent  blower suction 0-90 (resend about once a second; off after 3 s of silence)
// Uno -> Pi:  E,millis,left,right (20 per second)   D = move done   X = move timed out
//Latest code + blower on D11

// Motor pins
const int ENA = 5, IN1 = 4, IN2 = 7;     // left motor
const int ENB = 6, IN3 = 8, IN4 = 12;    // right motor
// Blower (Nidec 20N704R310 on-board driver): PWM wire on D11
const int  BLOWER_PIN = 11;
const int  BLOWER_MAX = 90;                    // safety cap in percent: full power is too strong
const bool FAST_PWM   = true;                  // D11 at ~31 kHz (Timer2). Motor PWM on D5/D6 is another timer, not affected
const int  KICK_PCT   = 80;                    // short push so the blower starts from standstill
const unsigned long KICK_MS = 500;
unsigned long lastSuctionMs = 0, kickUntil = 0;
int blowerPct = 0;

// Encoder pins
const int L_A = 2, L_B = 9;   // wires green, yellow
const int R_A = 3, R_B = 10;  // wires yellow, greenR

const int L_ENC_DIR = 1, R_ENC_DIR = 1;
const bool L_MOTOR_INV = false, R_MOTOR_INV = false;

volatile long leftTicks = 0, rightTicks = 0;
unsigned long lastCmd = 0, lastSend = 0, moveStart = 0;
bool moving = false;
byte mode = 0;                       // 0 idle, 1 straight, 2 turn
long startL = 0, startR = 0, goalTicks = 0;
char buf[32];
byte n = 0;

void leftISR()  { leftTicks  += (digitalRead(L_B) == HIGH ? 1 : -1) * L_ENC_DIR; }
void rightISR() { rightTicks += (digitalRead(R_B) == HIGH ? 1 : -1) * R_ENC_DIR; }

void setMotor(int inA, int inB, int en, int spd, bool inv) {
  if (inv) spd = -spd;
  if (spd > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW);  analogWrite(en, spd); }
  else if (spd < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); analogWrite(en, -spd); }
  else              { digitalWrite(inA, LOW);  digitalWrite(inB, LOW);  analogWrite(en, 0); }
}

void drive(int l, int r) {
  setMotor(IN1, IN2, ENA, l, L_MOTOR_INV);
  setMotor(IN3, IN4, ENB, r, R_MOTOR_INV);
}

void brake() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH); analogWrite(ENA, 255);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH); analogWrite(ENB, 255);
  delay(150);
  drive(0, 0);
}

void setBlower(int d) {
  d = constrain(d, 0, BLOWER_MAX);
  if (blowerPct == 0 && d > 0 && d < KICK_PCT) kickUntil = millis() + KICK_MS;   // from standstill: kick first
  blowerPct = d;
  lastSuctionMs = millis();
}

void updateBlower() {                          // called every loop(); never blocks
  unsigned long now = millis();
  if (blowerPct > 0 && now - lastSuctionMs > 3000) blowerPct = 0;               // no S, from the Pi: off
  int out = blowerPct;
  if (blowerPct > 0 && (long)(kickUntil - now) > 0) out = KICK_PCT;             // still kicking
  analogWrite(BLOWER_PIN, map(out, 0, 100, 0, 255));
}

void startMove(byte m, long ticks, int pwm) {
  noInterrupts(); startL = leftTicks; startR = rightTicks; interrupts();
  mode = m; goalTicks = ticks; moveStart = millis(); moving = false;
  int s = (ticks >= 0) ? pwm : -pwm;
  if (m == 1) drive(s, s);
  else        drive(-s, s);          // positive ticks = turn left
}

void updateMove() {
  if (mode == 0) return;
  if (millis() - moveStart > 10000UL) { mode = 0; brake(); Serial.println("X"); return; }
  noInterrupts(); long l = leftTicks - startL, r = rightTicks - startR; interrupts();
  long done = (mode == 1) ? (l + r) / 2 : (r - l) / 2;
  if (abs(done) >= abs(goalTicks)) { mode = 0; brake(); Serial.println("D"); }
}

void handleLine(char *s) {
  if (s[0] == 'M') {
    int l = 0, r = 0;
    if (sscanf(s, "M,%d,%d", &l, &r) == 2) {
      l = constrain(l, -255, 255);
      r = constrain(r, -255, 255);
      mode = 0;
      drive(l, r);
      moving = (l != 0 || r != 0);
      lastCmd = millis();
    }
  } else if (s[0] == 'F' || s[0] == 'T') {
    long t = 0; int p = 0;
    if (sscanf(s + 2, "%ld,%d", &t, &p) == 2)
      startMove(s[0] == 'F' ? 1 : 2, t, constrain(p, 60, 255));
  } else if (s[0] == 'B') {
    mode = 0; brake(); moving = false;
  } else if (s[0] == 'R') {
    noInterrupts(); leftTicks = 0; rightTicks = 0; interrupts();
  } else if (s[0] == 'S' && s[1] == ',') {      // blower only: B (brake) never touches it
    setBlower(atoi(s + 2));
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { buf[n] = 0; handleLine(buf); n = 0; }
    else if (c != '\r' && n < sizeof(buf) - 1) buf[n++] = c;
  }
}

void setup() {
  Serial.begin(115200);
  int outs[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : outs) pinMode(p, OUTPUT);
  pinMode(BLOWER_PIN, OUTPUT); analogWrite(BLOWER_PIN, 0);
  if (FAST_PWM) TCCR2B = (TCCR2B & 0xF8) | 0x01;   // Timer2 (pins 11 and 3) to ~31 kHz
  pinMode(L_A, INPUT_PULLUP); pinMode(L_B, INPUT_PULLUP);
  pinMode(R_A, INPUT_PULLUP); pinMode(R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_A), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(R_A), rightISR, RISING);
  drive(0, 0);
}

void loop() {
  readSerial();
  updateMove();
  updateBlower();

  // Watchdog for M commands: stop if the Pi goes quiet
  if (moving && millis() - lastCmd > 500) { brake(); moving = false; }

  if (millis() - lastSend >= 50) {
    lastSend = millis();
    noInterrupts(); long l = leftTicks, r = rightTicks; interrupts();
    Serial.print("E,"); Serial.print(millis()); Serial.print(',');
    Serial.print(l);   Serial.print(',');       Serial.println(r);
  }
}