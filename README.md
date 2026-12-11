# Self-Balancing Robot — Kelompok 24

Final Project Mata Kuliah Embedded System: Perancangan dan Implementasi **Two-Wheeled Self-Balancing Robot** berbasis ESP32, sensor IMU MPU6050, driver motor L298N, dan sistem kendali PID dengan *real-time wireless tuning* via Bluetooth (BLE).

---

## 1. Judul & Identitas Kelompok

* **Judul Proyek:** Two-Wheeled Self-Balancing Robot
* **Kelompok:** 24

| No | Nama Lengkap | NRP |
| :-: | :--- | :--- |
| 1 | Fauzian Ramadhan | 5024241080 |
| 2 | Arini Yanua Sari | 5024241015 |
| 3 | Azfarafi Gustiar Jati | 5024241037 |

---

## 2. Latar Belakang & Tujuan

### Latar Belakang
Robot penyeimbang beroda dua (*two-wheeled self-balancing robot*) merupakan perwujudan nyata dari permasalahan klasik kendali **pendulum terbalik (*inverted pendulum*)**. Berbeda dengan kendaraan beroda tiga atau empat yang stabil secara statis, sistem dua roda bersifat tidak stabil secara alami dan akan langsung terjatuh ke depan atau ke belakang akibat gaya gravitasi apabila tidak ada gaya koreksi aktif yang diberikan secara terus-menerus.

Untuk mengatasi ketidakseimbangan tersebut, dibutuhkan sistem tertanam (*embedded system*) yang mampu membaca perubahan sudut serta kecepatan sudut kemiringan secara *real-time* menggunakan sensor IMU (giroskop dan akselerometer), menyaring *noise* dan *drift*, lalu menggerakkan roda secara proporsional mengikuti arah jatuh melalui algoritma kendali umpan balik (*closed-loop control*) PID.

### Tujuan & Target Performa
1. Merancang, merakit, dan memprogram prototipe *self-balancing robot* beroda dua menggunakan ESP32, MPU6050, dan driver motor L298N.
2. Menerapkan algoritma *sensor fusion* (penyaringan data IMU) dan kendali PID dengan fitur *tuning* nirkabel melalui aplikasi smartphone (Bluefruit Connect BLE) untuk mendapatkan respons keseimbangan yang adaptif.
3. **Target Performa:**
   * Robot mampu mempertahankan posisi berdiri tegak (*self-balancing*) di permukaan datar.
   * **Target Jarak Tempuh:** *(isi sesuai target/ketentuan kelas, misal: mampu melaju maju hingga 1–2 meter tanpa jatuh).*
   * **Target Kecepatan:** *(isi sesuai target, misal: stabil melaju pelan pada kisaran 0,1–0,3 m/s).*

---

## 3. Spesifikasi Hardware & Bill of Materials (BOM)

| No | Kategori | Komponen Aktual | Spesifikasi | Jumlah | Harga Satuan (Rp) | Subtotal (Rp) |
| :-: | :--- | :--- | :--- | :-: | --: | --: |
| 1 | Mikrokontroler | ESP32 DevKit V1 | Dual-Core, Wi-Fi/BLE, USB Type-C | 1 | 85.000 | 85.000 |
| 2 | Sensor IMU | Modul GY-521 (MPU6050) | 6-Axis (3-Axis Accel + 3-Axis Gyro), I2C | 1 | 25.500 | 25.500 |
| 3 | Motor Driver | Modul L298N | Dual H-Bridge, PWM Speed & Direction Control | 1 | 26.000 | 26.000 |
| 4 | Motor DC & Roda | Motor DC Gearbox Kuning (TT) + Ban Karet | 3V–6V DC Geared Motor (set motor + roda) | 2 | 15.500 | 31.000 |
| 5 | Regulator Daya | DC-DC Step-Down LM2596 | Buck Converter (Output disetel ke 5V) | 1 | 13.000 | 13.000 |
| 6 | Baterai | Baterai Li-Ion 18650 + Holder 2S | 2x Baterai 18650 + 1x Holder 2S (~7,4V – 8,4V) | 1 set | 37.500 | 37.500 |
| 7 | Peredam Noise | Kapasitor Elektrolit | 100 µF / 16V (LM2596) & 470 µF / 25V (L298N) | 2 | 1.000 | 2.000 |
| 8 | Sakelar & Konektor | Rocker Switch ON/OFF & Terminal Block (*Lever-Nut*) | SPST Switch (1), Quick Terminal Block (2) | 1 set | 6.000 | 6.000 |
| 9 | Material Sasis | PCB Lubang (*Perfboard*), Pelat Sasis, & *Standoff* Kuningan | Rangka dua tingkat (PCB FR4 7×9 cm, pelat, 4× *standoff*) | 1 set | 43.500 | 43.500 |
| 10 | Pendukung | Kabel Jumper/Serabut, Timah Solder, Isolasi | Wiring & perakitan | 1 paket | 31.000 | 31.000 |
| | | | **TOTAL BIAYA RIIL** | | | **Rp300.500** |


---

## 4. Arsitektur Sistem & Wiring Diagram

### a. Blok Diagram Sistem
![Blok Diagram Sistem](assets/diagram%20block%20.png)

### b. Skematik Rangkaian, Power Management & Tabel Pinout
![Skematik Rangkaian](assets/skematik%20robot.jpeg)

### c. Gambar Robot 
![Gambar Robot](assets/gambar%20robot.jpeg)


#### Skema Power Management (Pemisahan Daya Logika dan Daya Motor)
Untuk mencegah *reset* (*brownout*) pada ESP32 akibat lonjakan arus sesaat ketika kedua motor DC berubah arah dengan cepat, jalur daya dipisahkan setelah sakelar utama (`SW1`):
* **Jalur Daya Motor (Arus Tinggi):** Baterai Li-Ion 18650 2S (`7,4V – 8,4V`) melewati sakelar langsung menuju terminal `12V` dan `GND` pada driver motor **L298N**, dilengkapi kapasitor elektrolit paralel (`C2`) untuk meredam *ripple* dan *voltage drop*.
* **Jalur Daya Logika (Stabil 5V & 3,3V):** Tegangan baterai diturunkan melalui *buck converter* **LM2596** menjadi `5V` stabil (dilengkapi kapasitor filter `C1` antara `OUT+` dan `OUT-`) menuju pin `VIN` ESP32. Sensor **MPU6050** memperoleh suplai bersih `3,3V` langsung dari regulator internal ESP32. Seluruh modul dihubungkan pada satu referensi tanah bersama (*common ground*).

#### Tabel Pinout Lengkap

| Modul / Sumber | Pin Asal | Tujuan Modul | Pin Tujuan | Keterangan |
| :--- | :--- | :--- | :--- | :--- |
| **Baterai 2S** | `+` (via Sakelar `SW1`) | L298N & LM2596 | `12V` & `IN+` | Catu daya utama sistem |
| **Baterai 2S** | `-` (`GND`) | L298N, LM2596, ESP32 | `GND` / `IN-` | *Common Ground* seluruh sistem |
| **LM2596** | `OUT+` (5V) | ESP32 | `VIN` | Daya logika 5V (+ Kapasitor `C1` paralel ke `OUT-`) |
| **LM2596** | `OUT-` (`GND`) | ESP32 | `GND` | Referensi *ground* logika |
| **ESP32** | `3V3` | MPU6050 | `VCC` | Catu daya sensor IMU 3,3V |
| **ESP32** | `GND` | MPU6050 | `GND` | *Ground* sensor IMU |
| **ESP32** | `GPIO 21 (D21)` | MPU6050 | `SDA` | Jalur data I2C |
| **ESP32** | `GPIO 22 (D22)` | MPU6050 | `SCL` | Jalur *clock* I2C |
| **ESP32** | `GPIO 32 (D32)` | L298N | `ENA` | Sinyal PWM kecepatan Motor Kiri |
| **ESP32** | `GPIO 33 (D33)` | L298N | `IN1` | Arah putaran Motor Kiri (A) |
| **ESP32** | `GPIO 25 (D25)` | L298N | `IN2` | Arah putaran Motor Kiri (B) |
| **ESP32** | `GPIO 26 (D26)` | L298N | `IN3` | Arah putaran Motor Kanan (A) |
| **ESP32** | `GPIO 27 (D27)` | L298N | `IN4` | Arah putaran Motor Kanan (B) |
| **ESP32** | `GPIO 14 (D14)` | L298N | `ENB` | Sinyal PWM kecepatan Motor Kanan |
| **L298N** | `OUT1`, `OUT2` | Motor DC Kiri | Terminal Motor | Penggerak roda kiri |
| **L298N** | `OUT3`, `OUT4` | Motor DC Kanan | Terminal Motor | Penggerak roda kanan |

---

## 5. Implementasi Metode (Inti Teknis)

Kode sumber utama tersedia pada [`src/main.ino`](src/main.ino), didukung kode pengujian unit pada [`test/imu_offset_check.ino`](test/imu_offset_check.ino) dan [`test/motor_pwm_test.ino`](test/motor_pwm_test.ino).

### a. Data Akuisisi & Filtering
Data kemiringan robot diakuisisi dari sensor IMU **MPU6050** melalui protokol komunikasi I2C (`0x68`). Akselerometer menghasilkan sudut kemiringan absolut namun rentan terhadap *noise* getaran motor, sedangkan giroskop merespons cepat perubahan sudut namun mengalami pergeseran akumulatif (*drift*) seiring waktu.

Untuk memperoleh estimasi sudut yang stabil dan rendah *noise*, kedua pembacaan digabungkan menggunakan **Complementary Filter** ($\alpha = 0,98$):

$$\theta_t = \alpha \cdot (\theta_{t-1} + \omega_t \cdot \Delta t) + (1 - \alpha) \cdot \theta_{\text{accel}}$$

* $\theta_t$ : estimasi sudut kemiringan terfilter (derajat)
* $\omega_t$ : kecepatan sudut dari giroskop setelah dikurangi *offset* kalibrasi (derajat/detik)
* $\theta_{\text{accel}}$ : sudut kemiringan dari akselerometer (derajat)
* $\Delta t$ : interval waktu antar-iterasi (*loop period*)

### b. Sistem Kontrol & Proses Tuning
Sistem kendali keseimbangan menggunakan algoritma **PID (*Proportional-Integral-Derivative*)** yang menghitung sinyal koreksi $u(t)$ berdasarkan selisih antara sudut terfilter dengan sudut acuan (*setpoint*):

$$e(t) = \theta_t - \theta_{\text{setpoint}}$$

$$u(t) = K_p \cdot e(t) + K_i \int e(t)\,dt + K_d \frac{de(t)}{dt}$$

#### Proses Tuning (*Trial and Error* via Bluetooth)
Penyetelan parameter dilakukan secara langsung (*real-time*) melalui aplikasi **Bluefruit Connect (BLE UART)** di smartphone tanpa perlu mengunggah ulang program ke ESP32 setiap kali mengubah angka:
1. **Kalibrasi *Offset* & *Setpoint*:** Mengukur *bias* giroskop saat diam dan menentukan sudut tegak alami robot sebagai *setpoint*.
2. **Penyetelan Batas Gerak Motor:** Menentukan *deadzone* (`dead`), kecepatan minimum (`vmin`), kecepatan maksimum (`vmax`), dan akselerasi (`acc`) agar motor DC TT merespons halus tanpa menyentak.
3. **Iterasi PID (*Trial and Error*):** Mengawali dengan $K_i = 0$, menaikkan $K_p$ hingga robot sigap mengejar arah jatuh, menambahkan $K_d$ untuk meredam ayunan (*overshoot*), serta menyesuaikan peredam kecepatan (`kv`) dan menyimpan kombinasi terbaik ke memori internal ESP32 (`save`).

#### Nilai Parameter Akhir & Setpoint
| Parameter | Nilai Akhir | Keterangan |
| :--- | :---: | :--- |
| **`kp`** | `0.34` | Penguatan proporsional terhadap error sudut |
| **`ki`** | `0` | Penguatan integral |
| **`kd`** | `0.048` | Penguatan derivatif (peredam osilasi) |
| **`kv`** | `2.8` | Redaman kecepatan untuk stabilisasi gerak |
| **`vmin` / `vmax`** | `0.08` / `0.46` | Batas bawah dan atas kecepatan motor |
| **`acc`** | `8.0` | Pembatas akselerasi (*slew rate*) |
| **`dead`** | `0.5°` | Zona mati (*deadzone*) di sekitar titik tegak |
| **Setpoint Sudut (`balAngle`)** | `...°` *(isi angka akhir hasil kalibrasi)* | Sudut keseimbangan mekanik robot |

---

## 6. Hasil Pengujian & Data Eksperimen

### a. Grafik Serial Plotter (Raw vs Filtered & Respon Osilasi)
*(Unggah tangkapan layar Serial Plotter ke folder `assets/` lalu sesuaikan nama filenya di bawah ini)*

![Grafik Serial Plotter](assets/serial%20plotter.jpeg)


> **Analisis Singkat Grafik:** Sinyal *raw* akselerometer memperlihatkan fluktuasi tajam akibat getaran motor DC, sedangkan keluaran *filtered* menghasilkan kurva sudut yang jauh lebih mulus tanpa *lag* berlebih sehingga dapat diolah oleh kontroler PID untuk menjaga keseimbangan.

### b. Tabel Pengujian Performa di Lintasan

| Percobaan ke- | Jarak Tempuh (m) | Waktu Tempuh / Bertahan (detik) | Status (Berhasil / Jatuh) | Catatan |
| --- | --- | --- | --- | --- |
| 1 | 0.15 | 1.2 | Jatuh | Parameter awal (kp=40, ki=300, kd=5.00, bal=-9.68); titik nol belum pas dan daya rem kurang kuat sehingga langsung jatuh ke depan. |
| 2 | 0.25 | 2.1 | Jatuh | Penyesuaian bal=-2.85 dan frekuensi PWM 500 Hz menambah torsi awal, namun robot masih berosilasi maju-mundur dan jatuh. |
| 3 | 0.30 | 3.4 | Jatuh | Penerapan Kalman Filter dan tuning awal (kp=36, ki=120, kd=1.15, vmin=0.18); osilasi mengecil tetapi masih jatuh perlahan karena kdrift=0. |
| 4 | 0.40 | 5.8 | Jatuh | Penguatan rem sudut dan roda (kd=1.45, kv=0.18, dead=0.08); respons kemiringan tipis lebih rapat, namun masih mengalami drift perlahan. |
| 5 | 0.45 | 8.5 | Jatuh | Tuning terbaik (bal=-2.86, kp=36, ki=120, kd=1.45, kv=0.18, kdrift=0.045, vmin=0.18, vmax=1.00, ilim=90, boost=0.60, dead=0.08, pwmfreq=500); bertahan jauh lebih lama dan lebih baik dari sebelumnya, namun masih jatuh setelah beberapa detik akibat akumulasi laju roda tanpa encoder.

 |


---

## 7. Analisis Kendala & Evaluasi

### Masalah Teknis Selama Pembuatan & Solusi yang Diterapkan

| No | Kendala Teknis | Penyebab | Solusi yang Diterapkan |
| :-: | :--- | :--- | :--- |
| 1 | **Kecepatan motor tidak berubah saat parameter diturunkan** | Sinyal PWM pada jalur `ENA`/`ENB` driver motor L298N bermasalah sehingga motor terus mendapat tegangan penuh. | Memperbaiki koneksi pin `ENA`/`ENB` pada driver motor L298N dan memverifikasi kecepatan bertahap menggunakan `test/motor_pwm_test.ino`. |
| 2 | **Koneksi daya tidak stabil & risiko korsleting / *brownout*** | Sambungan solder (*cold solder joint*) pada jalur `OUT+` LM2596 ke `VIN` ESP32 kurang melekat serta kaki kapasitor terbuka dekat jalur daya. | Memperbaiki jalur `LM2596`–`VIN`, mengisolasi kaki komponen, memisahkan jalur daya logika (`LM2596`) dan motor (`L298N`), serta memasang kapasitor *decoupling* (`C1` & `C2`). |
| 3 | ***Deadzone* & *Backlash* Motor Gearbox Kuning (TT)** | Celah gigi plastik (*backlash*) dan hambatan awal motor TT menimbulkan jeda respons saat berpindah arah dan getaran kasar di titik tegak. | Mengatur parameter `dead`, `vmin`, `vmax`, dan `acc` secara iteratif melalui BLE agar transisi gerak lebih halus. |
| 4 | **Titik Berat (*Center of Gravity*) Rendah & Bobot Tidak Simetris** | Rangka sasis relatif pendek dengan baterai berada di bagian bawah dan modul L298N agak ke tepi, sehingga laju jatuh robot lebih cepat dan titik nol bergeser dari `0°`. | Melakukan kalibrasi sudut *setpoint* (`balAngle`) menyesuaikan pusat massa aktual serta melakukan *fine-tuning* `kp`, `kd`, dan `kv`. |


---

## 8. Kesimpulan & Video Demonstrasi

### Kesimpulan
* Pada *final project* ini, sistem robot beroda dua secara alami belum mampu berdiri seimbang dengan sendirinya karena sifat ketidakstabilan *inverted pendulum*, sehingga keberadaan sensor IMU (giroskop dan akselerometer MPU6050) sangat diperlukan untuk membaca sudut kemiringan secara *real-time*.
* Pemisahan jalur daya logika (LM2596 + kapasitor) dan daya motor (L298N + kapasitor), perbaikan kendali PWM, serta penerapan *Complementary Filter* berhasil membuat pembacaan sudut stabil dan respons kecepatan motor dapat diatur secara proporsional.
* Melalui proses *tuning* parameter PID secara mandiri (*trial and error* via Bluetooth Bluefruit Connect), robot sudah menunjukkan respons koreksi keseimbangan yang baik pada kemiringan kecil, meskipun keseimbangan penuh (*fully self-balancing*) secara konstan masih dipengaruhi oleh keterbatasan fisik sasis pendek, pusat massa yang rendah, serta celah gigi (*backlash*) pada motor gearbox TT.

### Video Demonstrasi
* **Tautan Video Uji Coba Robot:** [Tonton Video Demo di Sini](https://link-video-demo-kamu.com) *(ganti dengan link Google Drive / YouTube video demo kelompokmu)*
