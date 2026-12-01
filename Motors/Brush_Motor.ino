// Brush motor bench test: JGA25-370 gear motor through an L298N, controlled from the Serial Monitor.
// Serial Monitor: 115200 baud, line ending "No line ending" or "Newline" (both work).
//
//   0-9 : speed (0 = stop, 9 = 100 %)         f : brush direction A      r : brush direction B
//   s   : stop                                 + / - : speed up / down by 10 %
//
// Bench test using the LEFT motor channel of the L298N (the same pins the left wheel uses):
//   L298N ENA -> Uno pin 5 (PWM)
//   L298N IN1 -> Uno pin 4
//   L298N IN2 -> Uno pin 7
//   L298N OUT1/OUT2 -> brush motor (unplug the left wheel motor from these terminals for the test)
//   L298N +12V -> battery/supply +, L298N GND -> supply GND AND Uno GND (common ground!)
// Upload this sketch INSTEAD of the drive sketch (both use the same pins), and put the drive sketch back afterwards.

const int BRUSH_EN  = 5;
const int BRUSH_IN1 = 4;
const int BRUSH_IN2 = 7;

int  speedPct = 0;          // 0-100
bool dirA = true;

void apply() {
  digitalWrite(BRUSH_IN1, dirA ? HIGH : LOW);
  digitalWrite(BRUSH_IN2, dirA ? LOW : HIGH);
  analogWrite(BRUSH_EN, map(speedPct, 0, 100, 0, 255));
  Serial.print("Brush ");
  Serial.print(dirA ? "A " : "B ");
  Serial.print(speedPct);
  Serial.println(" %");
}

void setup() {
  Serial.begin(115200);
  pinMode(BRUSH_EN, OUTPUT);
  pinMode(BRUSH_IN1, OUTPUT);
  pinMode(BRUSH_IN2, OUTPUT);
  analogWrite(BRUSH_EN, 0);
  Serial.println("Brush test ready: 0-9 speed, f / r direction, +/- step, s stop");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= '0' && c <= '9') { speedPct = (c - '0') * 100 / 9; apply(); }
    else if (c == 'f') { dirA = true;  apply(); }
    else if (c == 'r') { dirA = false; apply(); }
    else if (c == 's') { speedPct = 0; apply(); }
    else if (c == '+') { speedPct = min(100, speedPct + 10); apply(); }
    else if (c == '-') { speedPct = max(0, speedPct - 10); apply(); }
  }
}