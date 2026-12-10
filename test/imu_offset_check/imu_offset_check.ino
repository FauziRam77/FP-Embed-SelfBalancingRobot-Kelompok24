// Kalibrasi offset IMU: letakkan robot diam & datar, buka Serial Monitor (115200)
#include <Wire.h>
#include <MPU6050.h>
MPU6050 mpu;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.initialize();
  Serial.println(mpu.testConnection() ? "MPU6050 OK" : "MPU6050 GAGAL");
  const int N = 1000;
  long sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  for (int i = 0; i < N; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sax += ax; say += ay; saz += az; sgx += gx; sgy += gy; sgz += gz;
    delay(3);
  }
  Serial.print("Offset accel X/Y/Z: "); Serial.print(sax / N); Serial.print(' ');
  Serial.print(say / N); Serial.print(' '); Serial.println(saz / N);
  Serial.print("Offset gyro  X/Y/Z: "); Serial.print(sgx / N / 131.0); Serial.print(' ');
  Serial.print(sgy / N / 131.0); Serial.print(' '); Serial.println(sgz / N / 131.0);
}
void loop() {}
