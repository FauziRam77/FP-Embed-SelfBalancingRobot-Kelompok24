# FP-Embed-SelfBalancingRobot-Kelompok24

Final Project Embedded System – Self-Balancing Robot.

## Anggota Kelompok
| Nama | NRP | Peran |
|------|-----|-------|
| Fauzian Ramadhan | 5024241080 | ... |
| Arini Yanua Sari | 5024241015 | ... |
| Azfarafi Gustiar Jati| 5024241037| ... |

## 1. Pendahuluan
Latar belakang, tujuan, dan ruang lingkup proyek.

## 2. Komponen & Alat
- Mikrokontroler, IMU MPU6050, driver motor L298N, motor DC + roda, baterai.

## 3. Desain Sistem
### Blok Diagram
![Blok Diagram](assets/blok_diagram.png)
### Skematik Rangkaian
![Skematik](assets/skematik.png)

## 4. Metodologi
Complementary filter (α = 0.98) untuk estimasi sudut, kontrol PID untuk keseimbangan.

## 5. Implementasi
Kode utama: [`src/main.ino`](src/main.ino)

## 6. Kalibrasi & Pengujian
- [`test/imu_offset_check`](test/imu_offset_check/imu_offset_check.ino): cek offset IMU
- [`test/motor_pwm_test`](test/motor_pwm_test/motor_pwm_test.ino): tes PWM motor

## 7. Hasil
![Serial Plotter](assets/serial_plotter.png)
![Foto Robot](assets/foto_robot.jpg)

## 8. Kesimpulan

## 9. Referensi
