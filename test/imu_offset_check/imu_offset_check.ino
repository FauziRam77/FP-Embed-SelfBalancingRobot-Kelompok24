// Cek Offset IMU & Sudut Diam: letakkan robot diam & tegak/datar, buka Serial Monitor (115200)
#include <Arduino.h>
#include <Wire.h>

const int PIN_SDA = 21;
const int PIN_SCL = 22;
const uint8_t MPU_ADDR = 0x68;
const float RAD2DEG = 57.2957795f;

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t rd16() {
  uint8_t h = Wire.read();
  uint8_t l = Wire.read();
  return (int16_t)((h << 8) | l);
}

bool readAll6(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // Mulai dari ACCEL_XOUT_H (14 byte: accel + temp + gyro)
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14, (int)true) != 14) return false;

  ax = rd16(); ay = rd16(); az = rd16();
  rd16(); // Lewati suhu
  gx = rd16(); gy = rd16(); gz = rd16();
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 GAGAL (cek kabel SDA 21 / SCL 22)");
    while (true) delay(100);
  }

  // Konfigurasi identik dengan program robot keseimbangan
  mpuWrite(0x6B, 0x01); // Clock PLL X gyro
  delay(50);
  mpuWrite(0x1A, 0x03); // DLPF 44 Hz
  mpuWrite(0x1B, 0x00); // Gyro +/- 250 deg/s (131 LSB/deg/s)
  mpuWrite(0x1C, 0x00); // Accel +/- 2g (16384 LSB/g)

  Serial.println("MPU6050 OK");
  Serial.println("Tahan robot diam 3 detik...");
  delay(2000);

  const int N = 1000;
  int valid = 0;
  int64_t sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  double sumAngle = 0.0;

  for (int i = 0; i < N; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readAll6(ax, ay, az, gx, gy, gz)) {
      sax += ax; say += ay; saz += az;
      sgx += gx; sgy += gy; sgz += gz;
      sumAngle += atan2f((float)ay, (float)az) * RAD2DEG;
      valid++;
    }
    delay(3);
  }

  if (valid == 0) {
    Serial.println("Gagal membaca data sensor!");
    return;
  }

  float offAx = (float)sax / valid;
  float offAy = (float)say / valid;
  float offAz = (float)saz / valid;
  float offGx = ((float)sgx / valid) / 131.0f;
  float offGy = ((float)sgy / valid) / 131.0f;
  float offGz = ((float)sgz / valid) / 131.0f;
  float angleDeg = (float)(sumAngle / valid);

  Serial.println("----------------------------------------");
  Serial.print("Sampel valid       : "); Serial.println(valid);
  Serial.print("Offset accel X/Y/Z : ");
  Serial.print(offAx, 0); Serial.print("  ");
  Serial.print(offAy, 0); Serial.print("  ");
  Serial.println(offAz, 0);

  Serial.print("Offset gyro  X/Y/Z : ");
  Serial.print(offGx, 3); Serial.print("  ");
  Serial.print(offGy, 3); Serial.print("  ");
  Serial.print(offGz, 3); Serial.println(" deg/s");

  Serial.print("Sudut terbaca (bal): ");
  Serial.print(angleDeg, 2); Serial.println(" deg");
  Serial.println("----------------------------------------");
}

void loop() {}
