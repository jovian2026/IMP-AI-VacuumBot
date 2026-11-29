// Blower test sketch (Arduino Uno): the Pi sends  S,<percent>  and this sets the blower PWM.
// Serial Monitor: 115200 baud, line ending "Newline". Try  S,30  then  S,0.
// If the Pi stops sending (crash, cable out) the blower switches off by itself after 3 s.

const int BLOWER_PIN = 11;      // the blower's PWM wire (white); must be a ~ pin
const int BLOWER_MAX = 90;      // safety cap in percent: full power is too strong
unsigned long lastSuctionMs = 0;

void setup() {
  Serial.begin(115200);
  pinMode(BLOWER_PIN, OUTPUT);
  analogWrite(BLOWER_PIN, 0);
  // Optional, only if the blower hums loudly: move pins 11 and 3 to about 31 kHz
  // TCCR2B = (TCCR2B & 0xF8) | 0x01;
  Serial.println("Suction ready: S,<0-100>");
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.startsWith("S,")) {
      int d = constrain(line.substring(2).toInt(), 0, BLOWER_MAX);
      analogWrite(BLOWER_PIN, map(d, 0, 100, 0, 255));
      lastSuctionMs = millis();
      Serial.print("Blower ");
      Serial.print(d);
      Serial.println(" %");
    }
  }
  if (millis() - lastSuctionMs > 3000) analogWrite(BLOWER_PIN, 0);   // nothing from the Pi: off
}