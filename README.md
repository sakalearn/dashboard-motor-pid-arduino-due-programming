# PID Studio · Arduino Due Closed-Loop DC Motor Control

Sistem kendali kecepatan motor DC (*closed-loop* PID) berbasis **Arduino Due** yang dilengkapi dengan antarmuka desktop **Python (Tkinter + Matplotlib)** untuk pemantauan telemetri *real-time*, *tuning* parameter PID secara langsung, serta analisa masalah/diagnostik otomatis.

---

## 📑 Daftar Isi
1. [Gambaran Umum & File Proyek](#1-gambaran-umum--file-proyek)
2. [Fitur Utama](#2-fitur-utama)
3. [Skema Perangkat Keras & Pinout (Arduino Due)](#3-skema-perangkat-keras--pinout-arduino-due)
4. [Protokol Komunikasi Serial](#4-protokol-komunikasi-serial)
5. [Persyaratan & Instalasi](#5-persyaratan--instalasi)
6. [Cara Penggunaan](#6-cara-penggunaan)
7. [Panduan Fitur Diagnostik & Analisa Masalah](#7-panduan-fitur-diagnostik--analisa-masalah)
8. [Troubleshooting (Pemecahan Masalah)](#8-troubleshooting-pemecahan-masalah)

---

## 1. Gambaran Umum & File Proyek

Proyek ini terdiri dari 1 *firmware* mikrokontroler dan 3 varian aplikasi desktop Python:

| Nama File | Platform / Peran | Deskripsi |
| :--- | :--- | :--- |
| `arduino_due_pid.ino` *(kode Arduino)* | **Firmware (Arduino Due)** | Menjalankan loop kontrol PID 20 Hz, pembacaan encoder D Flip-Flop, kendali driver motor RPWM/LPWM, antarmuka LCD 16x2 + tombol + rotary encoder, dan telemetri CSV 115200 bps. |
| `pid_dashboard.py` | **Dashboard Python (Dasar)** | Versi awal lintas platform dengan antarmuka *scrollable*, 1 grafik multi-channel, *smooth slider* real-time, dan kontrol dasar. |
| `pid_dashboard_linux.py` | **Dashboard Python (Linux)** | Versi lanjutan khusus Linux. Mendukung deteksi port `/dev/ttyACM*` & `/dev/ttyUSB*`, pengecekan izin grup `dialout`, *Simulink Light Scope* (2 subplot P1/P2), proteksi *overload queue*, verifikasi TX/ACK, dan *Problem Analyzer*. |
| `pid_dashboard_windows.py` | **Dashboard Python (Windows)** | Versi lanjutan khusus Windows 10/11. Dilengkapi *DPI Awareness* agar UI tajam, prioritas deteksi VID/PID Arduino Due (`2341:003D` / `2341:003E`), *Simulink Light Scope*, proteksi *overload queue*, verifikasi TX/ACK, dan *Problem Analyzer*. |

---

## 2. Fitur Utama

### A. Firmware Arduino Due
- **Kontrol PID 20 Hz (`PID_INTERVAL_MS = 50`):** Dilengkapi *low-pass filter* pembacaan RPM dan *anti-windup* pada komponen Integral (I).
- **Pembacaan Encoder Motor (D Flip-Flop):** Menggunakan *hardware interrupt* pada pin `50` (CLK) dan `52` (D) untuk mendeteksi kecepatan dan arah putaran.
- **Kontrol Mandiri via Hardware:**
  - **LCD Keypad Shield (16x2):** Menampilkan Setpoint (`S`), Actual RPM (`A`), mode *tuning* aktif (`SP`, `*P`, `*I`, `*D`, `ALL`), serta nilai `Kp`, `Ki`, `Kd`.
  - **Tombol `SELECT`:** Mengganti mode *tuning* secara berurutan: `SP -> P -> I -> D -> PID`.
  - **Tombol `UP` / `DOWN` & Rotary Encoder (`PB. Enc`):** Menaikkan/menurunkan nilai sesuai mode aktif (dilengkapi *double-sample debounce*).
  - **Push Button Rotary Encoder:** Berfungsi sebagai *Emergency Stop* (`ENC_BTN_STOP`).

### B. Dashboard Python (Varian Linux & Windows)
- **Simulink Light Scope:**
  - Mode **2 Subplots (P1 & P2)** atau **1 Plot gabungan**.
  - Klik badge **P1/P2** pada panel kiri untuk memindahkan sinyal antar grafik secara instan.
  - Mendukung 10 kanal sinyal: `Setpoint`, `RPM`, `PWM`, `PWM Kotak` (gelombang *duty cycle* visual), `P`, `I`, `D`, `PID`, `Voltage`, dan `Error`.
  - Fitur **Auto-Scroll**, **Auto Stop** di akhir *time window*, **Pause/Resume Grafik**, pengaturan rentang **Y1/Y2 Manual/Auto**, serta tombol **Zoom + / Zoom - / Reset**.
- **Tuning PID Real-Time & Presisi:**
  - *Smooth Slider* dengan pengiriman *real-time* (`Auto-send while sliding`) + *trailing update* agar nilai akhir selalu terkirim akurat.
  - Kotak input angka langsung & tombol `-` / `+` pada setiap parameter.
  - Preset cepat Setpoint (`-1000`, `-500`, `500`, `750`, `1000 RPM`), **Mode Halus** (`Kp=0.35, Ki=0.40, Kd=0.000`), dan tombol **Stop Motor (SP = 0)**.
- **Stabilitas Komunikasi & Diagnostik:**
  - *Bounded Queue* (`250` slot) dengan strategi *drop-oldest* agar GUI tidak *freeze* saat data serial padat.
  - Pemantauan status **TX/ACK** untuk memastikan perintah `SP`, `PID`, atau `STOP` diterima oleh *firmware*.
  - **Live Diagnostic Banner & Laporan Analisa Masalah Lengkap** untuk mendeteksi *stall*, polaritas terbalik, osilasi, *overshoot*, saturasi PWM, hingga paket serial korup.

---

## 3. Skema Perangkat Keras & Pinout (Arduino Due)

Pastikan pengkabelan sesuai dengan definisi pin di dalam kode Arduino:

| Komponen | Pin Arduino Due | Keterangan |
| :--- | :--- | :--- |
| **Driver Motor RPWM** | `2` | Sinyal PWM putar kanan (+) |
| **Driver Motor LPWM** | `3` | Sinyal PWM putar kiri (-) |
| **LCD 16x2 (RS, E, D4, D5, D6, D7)** | `8, 9, 4, 5, 6, 7` | Menggunakan `LiquidCrystal.h` |
| **LCD Backlight** | `10` | Kecerahan PWM (default `80`) |
| **Tombol LCD Shield** | `A0` | Pembacaan ADC 10-bit (`RIGHT, UP, DOWN, LEFT, SELECT`) |
| **Sensor Tegangan (`PIN_VOLT`)** | `A1` | Referensi 3.3V Arduino Due dengan rasio pembagi tegangan `x5.0` |
| **Rotary Encoder Modul (`PB. Enc`)** | `24, 25` | Menggunakan library `Encoder.h` |
| **Push Button Rotary Encoder** | `26` | `INPUT_PULLUP` (aktif LOW untuk *Emergency Stop*) |
| **Encoder Motor Channel A (CLK)** | `50` | Interrupt `RISING` (D Flip-Flop) |
| **Encoder Motor Channel B (D)** | `52` | Deteksi arah putaran (`HIGH` = maju, `LOW` = mundur) |

> **Catatan Kalibrasi Encoder:** Nilai default `PPR` (Pulses Per Revolution) di dalam kode adalah `600.0`. Ubah konstanta `const float PPR = 600.0;` jika encoder motor Anda memiliki spesifikasi berbeda.

---

## 4. Protokol Komunikasi Serial

- **Baudrate:** `115200` bps
- **Format Line Ending:** `\n` (*Newline*)

### A. Perintah dari PC (Dashboard) ke Arduino Due
| Perintah | Contoh | Fungsi |
| :--- | :--- | :--- |
| `SP:<nilai>` | `SP:750.0` | Mengatur *Setpoint* kecepatan motor (rentang `-1000.0` hingga `1000.0` RPM). |
| `PID:<Kp>,<Ki>,<Kd>` | `PID:0.35,0.40,0.000` | Mengubah parameter `Kp`, `Ki`, dan `Kd` secara *real-time* (mereset integral). |
| `STOP` | `STOP` | *Emergency Stop*: mengatur Setpoint ke `0`, mereset PID, dan mematikan PWM. |

### B. Paket Telemetri dari Arduino Due ke PC (CSV 13 Kolom)
Dikirim setiap **50 ms (20 Hz)** dengan urutan:
```text
TIME_MS,SP,RPM,ERR,PWM,P,I,D,KP,KI,KD,VOLT,EVENT
```
1. `TIME_MS` : Waktu berjalan mikrokontroler (`millis()`)
2. `SP` : *Setpoint* target (RPM)
3. `RPM` : Kecepatan aktual hasil *low-pass filter* (RPM)
4. `ERR` : Selisih `SP - RPM`
5. `PWM` : Sinyal kendali 8-bit (`-255` s/d `255`)
6. `P` : Nilai *Proportional term*
7. `I` : Nilai *Integral term*
8. `D` : Nilai *Derivative term*
9. `KP` : Nilai `Kp` aktif di firmware
10. `KI` : Nilai `Ki` aktif di firmware
11. `KD` : Nilai `Kd` aktif di firmware
12. `VOLT` : Tegangan terbaca (Volt)
13. `EVENT` : Status aksi terakhir (contoh: `READY`, `PC_SET_SP`, `PC_TUNE_PID`, `PC_STOP`, `ENC_SP`, `MODE_P`, `ENC_BTN_STOP`)

---

## 5. Persyaratan & Instalasi

### A. Upload Firmware ke Arduino Due
1. Buka **Arduino IDE**.
2. Pastikan *board package* **Arduino SAM Boards (32-bits ARM Cortex-M3)** untuk **Arduino Due** sudah terinstal.
3. Instal library yang diperlukan melalui Library Manager:
   - `LiquidCrystal` (biasanya sudah bawaan)
   - `Encoder` (oleh Paul Stoffregen)
4. Pilih board **Arduino Due (Programming Port)** atau **Native USB Port**, lalu klik **Upload**.

### B. Instalasi Dependensi Python (PC)
Pastikan **Python 3.8+** sudah terinstal. Instal library `pyserial` dan `matplotlib` melalui terminal/CMD:

```bash
pip install pyserial matplotlib
```

*Khusus pengguna **Linux** (Ubuntu/Debian), pastikan `tkinter` juga terinstal dan tambahkan user Anda ke grup `dialout` agar memiliki izin akses ke port USB serial:*

```bash
sudo apt-get install python3-tk
sudo usermod -aG dialout $USER
```
*(Setelah menjalankan `usermod`, silakan **logout lalu login kembali** atau reboot komputer agar perubahan izin aktif.)*

---

## 6. Cara Penggunaan

### Menjalankan Dashboard
Pilih file yang sesuai dengan sistem operasi Anda:

* **Windows:**
  ```cmd
  python pid_dashboard_windows.py
  ```
* **Linux:**
  ```bash
  python3 pid_dashboard_linux.py
  ```
* **Versi Dasar (Universal):**
  ```bash
  python pid_dashboard.py
  ```

### Langkah Operasional
1. **Hubungkan Arduino Due:** Colokkan kabel USB ke PC. Dashboard versi Linux dan Windows akan memindai dan mencoba **Auto-Connect** saat dibuka. Jika belum terhubung, klik tombol **`↻`** (Refresh) untuk memuat ulang daftar port, pilih port yang sesuai, lalu klik **`⚡ Connect`**.
2. **Atur Parameter & Setpoint:**
   - Geser *slider* atau ketik angka pada kotak **Setpoint RPM**, **Kp**, **Ki**, dan **Kd**.
   - Jika opsi **Auto-send while sliding** dicentang, perubahan akan langsung dikirim ke Arduino Due saat slider digeser.
   - Anda juga bisa menekan tombol preset (`-1000` s/d `1000 RPM`) atau **`≋ Mode Halus`** untuk parameter awal yang stabil.
   - Klik **`⊗ Stop Motor (SP = 0)`** kapan saja untuk menghentikan motor.
3. **Eksplorasi Grafik Scope:**
   - Klik nama sinyal di panel kiri (*Signals*) untuk mengaktifkan/menyembunyikan garis.
   - Klik badge **`P1` / `P2`** di sebelah nama sinyal untuk memindahkan sinyal ke subplot atas (`P1`) atau bawah (`P2`).
   - Atur rentang waktu melalui *dropdown* **Window (s)** atau gunakan **Zoom + / Zoom - / ⛶ Reset**.
   - Gunakan tombol **`⏹ Auto Stop: ON`** jika ingin grafik berhenti otomatis di akhir satu jendela waktu untuk memudahkan analisis bentuk gelombang.

---

## 7. Panduan Fitur Diagnostik & Analisa Masalah

Pada versi **Linux** dan **Windows**, terdapat *Diagnostic Bar* di bawah panel *tuning* yang mengevaluasi kondisi sistem secara otomatis dan mengurutkannya berdasarkan tingkat keparahan (`KRITIS` > `PERHATIAN` > `INFO` > `NORMAL`).

Klik tombol **`🔍 Analisa Masalah Lengkap`** untuk melihat metrik detail (**RMS Error**, **Steady-State Error**, **Overshoot %**, **Osilasi**, **Saturasi PWM**, **Paket Korup/Drop**, dan **TX Error**) beserta rekomendasi perbaikan untuk kondisi berikut:
- **Motor Stall / Sensor Encoder Tidak Terbaca:** PWM tinggi tetapi pembacaan RPM tetap mendekati `0`.
- **Polaritas / Arah Encoder Terbalik:** Setpoint positif namun RPM terbaca negatif (atau sebaliknya).
- **Osilasi / *Hunting*:** Nilai error melewati angka `0` berulang kali (disarankan menurunkan `Kp` atau menaikkan `Kd`).
- **Overshoot Tinggi (> 20%):** Lonjakan kecepatan melewati target (disarankan mengurangi `Ki` dan menambah `Kd`).
- **Saturasi PWM:** Output mentok di `±255` namun error masih besar.
- **Kegagalan TX / No ACK / Antrean Overload:** Mendeteksi kendala komunikasi serial atau *baudrate* yang terlalu padat.

---

## 8. Troubleshooting (Pemecahan Masalah)

| Masalah | Kemungkinan Penyebab | Solusi |
| :--- | :--- | :--- |
| **Port serial tidak muncul** | Kabel USB hanya kabel *charging* atau driver belum terinstal. | Gunakan kabel USB data. Di Windows, cek *Device Manager (Ports COM & LPT)*. Di Linux, cek dengan `ls /dev/ttyACM* /dev/ttyUSB*`. |
| **Izin ditolak (*Permission Denied*) di Linux** | User belum masuk grup `dialout`. | Jalankan `sudo usermod -aG dialout $USER`, lalu logout dan login ulang. |
| **Status `Disconnected` / `Gagal Koneksi`** | Port sedang digunakan aplikasi lain. | Tutup *Serial Monitor* Arduino IDE atau terminal serial lain sebelum menekan **Connect**. |
| **Status `No ACK` setelah mengirim perintah** | *Firmware* tidak membalas / versi *firmware* tidak sinkron. | Pastikan *firmware* memproses perintah `SP:`, `PID:`, dan `STOP` serta memantulkan nilainya di kolom telemetri CSV 13-kolom. *(Catatan: Dashboard memverifikasi ACK melalui kecocokan nilai pada baris telemetri CSV.)* |
| **Grafik tidak bergerak / `Data Serial Macet`** | Baudrate salah atau MCU hang. | Pastikan `Serial.begin(115200)` pada Arduino Due dan periksa kestabilan catu daya motor agar tidak memicu *reset* pada Arduino. |
| **Motor berputar liar ke arah sebaliknya** | Polaritas motor atau kabel encoder A/B terbalik. | Tukar kabel motor (`+` / `-`) atau tukar posisi pin `50` (`CLK`) dan `52` (`D`) pada Arduino Due. |