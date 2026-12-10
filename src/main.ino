// Self-Balancing Robot - ESP32/Arduino + MPU6050 + L298N
// Complementary filter + PID. Adjust pins and gains for your hardware.
#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

// --- Pin motor driver (L298N) ---
const int ENA = 5, IN1 = 6, IN2 = 7;
const int ENB = 10, IN3 = 8, IN4 = 9;

// --- PID ---
float Kp = 20.0, Ki = 0.5, Kd = 0.8;
float setpoint = 0.0;       // sudut seimbang (derajat)
float gyroOffsetY = 0.0;    // hasil kalibrasi (lihat test/imu_offset_check)
float angle = 0.0, integral = 0.0, lastError = 0.0;
unsigned long lastTime;

const float ALPHA = 0.98;   // koefisien complementary filter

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
  Wire.begin();
  mpu.initialize();
  int pins[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : pins) pinMode(p, OUTPUT);
  lastTime = micros();
}

void loop() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  unsigned long now = micros();
  float dt = (now - lastTime) / 1e6;
  lastTime = now;

  float accAngle = atan2((float)ay, (float)az) * 180.0 / PI;
  float gyroRate = (gx / 131.0) - gyroOffsetY;
  angle = ALPHA * (angle + gyroRate * dt) + (1.0 - ALPHA) * accAngle;

  float error = setpoint - angle;
  integral = constrain(integral + error * dt, -50, 50);
  float derivative = (error - lastError) / dt;
  lastError = error;

  float output = Kp * error + Ki * integral + Kd * derivative;

  if (abs(angle) > 45) { setMotor(0); integral = 0; }  // safety cut-off
  else setMotor((int)output);

  Serial.print(angle); Serial.print(','); Serial.println(output); // Serial Plotter
}
