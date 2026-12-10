// Tes PWM motor: roda diangkat dari tanah! Ramp maju -> mundur.
const int ENA = 5, IN1 = 6, IN2 = 7;
const int ENB = 10, IN3 = 8, IN4 = 9;

void setMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  bool fwd = pwm >= 0;
  digitalWrite(IN1, fwd); digitalWrite(IN2, !fwd);
  digitalWrite(IN3, fwd); digitalWrite(IN4, !fwd);
  analogWrite(ENA, abs(pwm));
  analogWrite(ENB, abs(pwm));
}

void setup() {
  Serial.begin(115200);
  int pins[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : pins) pinMode(p, OUTPUT);
}

void loop() {
  for (int p = -255; p <= 255; p += 15) {
    setMotor(p);
    Serial.print("PWM: "); Serial.println(p);
    delay(300);
  }
  setMotor(0);
  delay(1000);
}
