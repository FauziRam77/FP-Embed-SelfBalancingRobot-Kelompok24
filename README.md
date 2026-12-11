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
![Blok Diagram](assets/diagram%20block%20.png)
### Skematik Rangkaian  
![Skematik Rangkaian](assets/skematik%20robot.jpeg)

## 4. Metodologi
Pengembangan sistem kendali keseimbangan pada *two-wheeled self-balancing robot* ini dibagi menjadi tiga tahapan utama: estimasi sudut kemiringan, perhitungan kendali PID, serta proses *tuning* parameter secara nirkabel dengan metode *trial and error*.

### 4.1. Estimasi Sudut Kemiringan (*Sensor Fusion*)
Sensor IMU MPU6050 membaca data percepatan linear dari akselerometer dan kecepatan sudut dari giroskop melalui komunikasi I2C. Masing-masing sensor memiliki keterbatasan: akselerometer sensitif terhadap getaran mekanik motor, sedangkan giroskop rentan mengalami pergeseran nilai (*drift*) seiring waktu. 

Untuk memperoleh pembacaan sudut yang stabil dan responsif, kedua data digabungkan menggunakan **Complementary Filter** ($\alpha = 0,98$):

$$\theta_t = \alpha \cdot (\theta_{t-1} + \omega_t \cdot \Delta t) + (1 - \alpha) \cdot \theta_{\text{accel}}$$

* $\theta_t$: estimasi sudut kemiringan saat ini (derajat)
* $\omega_t$: kecepatan sudut dari giroskop (derajat/detik)
* $\theta_{\text{accel}}$: sudut kemiringan absolut dari akselerometer (derajat)
* $\Delta t$: selang waktu pembacaan antar-iterasi (*loop time*)

### 4.2. Algoritma Kendali Keseimbangan (PID)
Sudut hasil estimasi ($\theta_t$) dibandingkan dengan sudut tegak acuan (*setpoint* / titik seimbang) untuk menghasilkan nilai galat (*error*):

$$e(t) = \theta_t - \theta_{\text{setpoint}}$$

Nilai *error* tersebut diproses oleh kendali **PID (*Proportional-Integral-Derivative*)** untuk menentukan besar sinyal kendali $u(t)$:

$$u(t) = K_p \cdot e(t) + K_i \int e(t)\,dt + K_d \frac{de(t)}{dt}$$

* **Proportional ($K_p$):** Memberikan gaya dorong motor secara proporsional terhadap besar kemiringan robot agar segera kembali ke posisi tegak.
* **Integral ($K_i$):** Mengoreksi penyimpangan sudut kecil yang menetap (*steady-state error*) akibat distribusi beban sasis yang tidak sepenuhnya simetris.
* **Derivative ($K_d$):** Meredam laju perubahan sudut agar robot tidak kebablasan (*overshoot*) maupun berosilasi maju-mundur secara berlebihan saat melewati titik tegak.

Hasil keluaran $u(t)$ kemudian dipetakan ke sinyal **PWM** dan arah putaran (`IN1`–`IN4`) pada driver motor L298N, dilengkapi batasan *deadzone* serta ambang kecepatan minimum dan maksimum agar respons motor DC gearbox tetap terkendali.

### 4.3. Metode *Tuning* PID (*Trial and Error* via Bluetooth)
Proses pencarian parameter keseimbangan dilakukan secara langsung (*real-time*) menggunakan metode ***trial and error*** melalui aplikasi **Bluefruit Connect (BLE UART)** di *smartphone*. Pendekatan nirkabel ini dipilih agar nilai parameter dapat diubah seketika saat robot diuji di lantai tanpa perlu berulang kali menyambungkan kabel USB dan melakukan *upload* ulang program ke ESP32.

Tahapan *trial and error* yang diterapkan meliputi:
1. **Kalibrasi Titik Nol (*Setpoint*):** Menentukan sudut tegak alami robot dan menyimpannya sebagai acuan awal keseimbangan, disertai verifikasi arah putaran roda agar selalu mendorong mengikuti arah jatuh.
2. **Penentuan Batas Respons Motor:** Mengatur *deadzone* serta batas kecepatan minimum dan maksimum PWM agar motor mampu merespons kemiringan kecil tanpa menyentak kasar atau melempar bodi ke sisi berlawanan.
3. **Penyetelan $K_p$ (*Proportional*):** Dengan nilai $K_i = 0$ dan $K_d = 0$, nilai $K_p$ dinaikkan secara bertahap lewat perintah Bluetooth hingga robot mampu merespons kemiringan dan mulai berayun di sekitar titik tegak.
4. **Penambahan Peredam $K_d$ (*Derivative*):** Nilai $K_d$ dinaikkan sedikit demi sedikit untuk mengerem ayunan berlebih hingga gerakan lebih tenang, dan diturunkan kembali apabila muncul getaran frekuensi tinggi pada motor gearbox.
5. **Penyesuaian $K_i$ (*Integral*) & *Fine-Tuning* Titik Seimbang:** Nilai $K_i$ (serta peredam kecepatan/koreksi tipis *setpoint*) disesuaikan untuk mengurangi kecenderungan robot meluncur ke satu arah.
6. **Penyimpanan Parameter:** Setiap kombinasi parameter yang menghasilkan respons keseimbangan terbaik disimpan ke memori internal ESP32 (`Preferences`) melalui perintah `save` agar tetap tersimpan saat daya dimatikan.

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
