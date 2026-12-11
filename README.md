# FP-Embed-SelfBalancingRobot-Kelompok24

Final Project Embedded System – Self-Balancing Robot.

## Anggota Kelompok
| Nama | NRP | Peran |
|------|-----|-------|
| Fauzian Ramadhan | 5024241080 | ... |
| Arini Yanua Sari | 5024241015 | ... |
| Azfarafi Gustiar Jati| 5024241037| ... |

## 1. Pendahuluan
### Latar Belakang
Robot penyeimbang beroda dua (*two-wheeled self-balancing robot*) merupakan implementasi fisik dari sistem klasik *inverted pendulum* (pendulum terbalik). Berbeda dengan robot beroda tiga atau empat yang memiliki stabilitas statis, robot dua roda bersifat tidak stabil secara alami dan akan langsung jatuh ke depan atau ke belakang apabila tidak diberi gaya koreksi secara terus-menerus.

Untuk menjaga bodi tetap tegak, sistem tertanam (*embedded system*) harus mampu membaca perubahan sudut kemiringan secara *real-time* menggunakan sensor *Inertial Measurement Unit* (IMU), meminimalkan *noise* getaran mekanik, serta menghitung sinyal kendali kecepatan dan arah motor secara cepat melalui kendali umpan balik (*closed-loop control*) seperti PID (*Proportional-Integral-Derivative*). Proyek ini mengintegrasikan pembacaan sensor MPU6050 pada mikrokontroler ESP32 dengan aktuator motor DC melalui driver L298N, dilengkapi fitur *tuning* parameter nirkabel via Bluetooth agar proses pencarian keseimbangan dapat dilakukan secara iteratif.

### Tujuan
1. Merancang dan merakit prototipe robot penyeimbang beroda dua menggunakan mikrokontroler ESP32, sensor MPU6050, dan driver motor L298N.
2. Mengimplementasikan estimasi sudut kemiringan berbasis data akselerometer dan giroskop untuk meredam getaran serta *drift* sensor.
3. Menerapkan algoritma kendali PID berbasis PWM untuk merespons kemiringan bodi secara otomatis dan proporsional.
4. Melakukan kalibrasi sensor, pengujian aktuator, serta *tuning* parameter kontrol secara langsung (*real-time*) melalui komunikasi Bluetooth.

## 2. Komponen & Alat

### Komponen Perangkat Keras (Hardware)

| No | Komponen | Spesifikasi / Model | Jumlah | Fungsi |
| :-: | :--- | :--- | :-: | :--- |
| 1 | Mikrokontroler | ESP32 DevKit (USB Type-C) | 1 | Pengolah utama pembacaan IMU, algoritma filter & PID, pembangkit PWM, serta komunikasi BLE/Serial |
| 2 | Sensor IMU | GY-521 (MPU6050 6-Axis) | 1 | Membaca percepatan sudut (akselerometer) dan kecepatan sudut (giroskop) melalui jalur I2C |
| 3 | Driver Motor | L298N Dual H-Bridge | 1 | Mengatur arah putaran dan kecepatan (PWM) kedua motor DC |
| 4 | Aktuator & Roda | Motor DC Gearbox Kuning (TT) + Ban Karet | 2 | Penggerak roda kiri dan kanan untuk menjaga keseimbangan bodi |
| 5 | Regulator Tegangan | DC-DC Step-Down LM2596 | 1 | Menurunkan tegangan baterai ke 5V stabil untuk menyuplai ESP32 |
| 6 | Catu Daya | Baterai Li-Ion 18650 (2S) + Holder | 2 | Sumber daya utama sistem penggerak motor dan elektronika |
| 7 | Kapasitor Peredam | Kapasitor Elektrolit (*Decoupling*) | 2 | Meredam lonjakan arus (*voltage drop*) dan *noise* listrik motor pada jalur daya LM2596 & L298N |
| 8 | Sakelar Daya | Rocker Switch ON/OFF | 1 | Pemutus dan penyambung daya utama dari baterai |
| 9 | Konektor Distribusi | Quick Terminal Block (*Lever-Nut*) | 2 | Penghubung dan pembagi jalur daya serta kabel motor agar rapi dan mudah dilepas-pasang |
| 10 | Papan & Rangka | PCB Lubang (*Perfboard*), Pelat Sasis, & *Standoff* Kuningan | 1 set | Dudukan komponen elektronik (dek atas) dan mekanik/driver (dek bawah) |
| 11 | Pengkabelan | Kabel Jumper/Serabut & Isolasi Listrik | Secukupnya | Penghubung sinyal GPIO, I2C, PWM, dan jalur daya antarmodul |

### Alat Bantu & Perangkat Lunak (Tools & Software)
* **Alat Perakitan:** Solder, timah solder, *flux*, penyedot timah, obeng, tang potong, dan multimeter.
* **Perangkat Lunak:** Arduino IDE / PlatformIO (pengembangan dan *upload firmware* ESP32), Serial Monitor & Serial Plotter (monitoring data sudut dan PWM), serta aplikasi **Bluefruit Connect** (pengaturan parameter PID dan *setpoint* secara nirkabel via BLE UART).

---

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
