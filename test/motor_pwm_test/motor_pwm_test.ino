// Tes PWM motor ESP32: roda diangkat dari tanah! Ramp mundur (-255) -> maju (+255).
#include <Arduino.h>

// Pin L298N pada ESP32
const int ENA = 32, IN1 = 33, IN2 = 25;   // Motor Kiri
const int ENB = 14, IN3 = 26, IN4 = 27;   // Motor Kanan

const int PWM_FREQ = 500;
const int PWM_RES  = 8;
const int CH_L = 0, CH_R = 1;

// Sesuaikan arah jika kabel salah satu motor terbalik (0 = normal, 1 = balik)
const int INV_L = 0;
const int INV_R = 1;

void pwmOut(int pin, int ch, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

void driveOne(int inA, int inB, int enPin, int ch, int pwm, int inv) {
  if (inv) pwm = -pwm;
  if (pwm == 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    pwmOut(enPin, ch, 0);
  } else {
    bool fwd = pwm > 0;
    digitalWrite(inA, fwd ? HIGH : LOW);
    digitalWrite(inB, fwd ? LOW  : HIGH);
    pwmOut(enPin, ch, abs(pwm));
  }
}

void setMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  driveOne(IN1, IN2, ENA, CH_L, pwm, INV_L);
  driveOne(IN3, IN4, ENB, CH_R, pwm, INV_R);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  int pins[] = {IN1, IN2, IN3, IN4};
  for (int p : pins) pinMode(p, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(CH_L, PWM_FREQ, PWM_RES); ledcAttachPin(ENA, CH_L);
  ledcSetup(CH_R, PWM_FREQ, PWM_RES); ledcAttachPin(ENB, CH_R);
#endif

  setMotor(0);
  Serial.println("Tes PWM motor dimulai (angkat roda dari tanah)...");
}

void loop() {
  for (int p = -255; p <= 255; p += 15) {
    setMotor(p);
    Serial.print("PWM: ");
    Serial.println(p);
    delay(300);
  }
  setMotor(0);
  Serial.println("PWM: 0 (Berhenti 1 detik)");
  delay(1000);
}
