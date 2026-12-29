# Sistem Pengisi Air Otomatis untuk Hewan Berbasis PID

Final project Sistem Kendali dan Mekanika, Kelompok 1

Alat ini menjaga tinggi air di wadah minum hewan secara otomatis. Sensor ultrasonik mengukur jarak ke permukaan air, lalu pengendali PID mengatur sudut servo yang memutar keran dispenser.

**Video demonstrasi:** [Google Drive](https://drive.google.com/file/d/1t_3D5meDVVET4aKWQN-UN3aI0TnOuMiy/view?usp=drive_link)

## Anggota kelompok

- Putri Fatimah Azzahra
- Priyagung Wicaksono
- Radiah
- Deco Zahraan Saputra
- Salwa Lintang Ayu

## Cara kerja

1. HC-SR04 mengukur jarak ke permukaan air setiap 100 ms, lalu diambil nilai tengah dari 5 pembacaan terakhir.
2. Error dihitung dari jarak terbaca dikurangi setpoint 340 mm.
3. PID mengubah error menjadi sudut servo: `sudut = 60° + (Kp × error + Ki × akumulasi error + Kd × perubahan error)`, paling besar 180°.
4. Keran menutup saat error ≤ 2 mm dan membuka lagi saat error ≥ 10 mm.

## Alat dan komponen

| No | Komponen | Fungsi |
|---|---|---|
| 1 | STM32F411 Black Pill | Pengendali utama |
| 2 | ST-Link | Mengunggah program ke Black Pill |
| 3 | Breadboard | Tempat merangkai komponen |
| 4 | Servo MG995 | Memutar keran (aktuator) |
| 5 | Sensor ultrasonik HC-SR04 | Mengukur jarak ke permukaan air |
| 6 | Keran dispenser | Membuka dan menutup aliran air |
| 7 | Kabel jumper | Menghubungkan komponen |
| 8 | Modul UART (USB to TTL CP2102) | Mengirim log ke serial monitor |
| 9 | Adaptor 5 V 2 A | Daya servo |
| 10 | Wadah air hewan (diameter 16 cm, tinggi 6 cm) | Tempat minum hewan |
| 11 | Galon mini isi ulang | Penampung air |

Perangkat lunak: VS Code dengan PlatformIO (framework CMSIS)

## Sambungan pin

| Komponen | Pin komponen | Sambungan |
|---|---|---|
| HC-SR04 | VCC | 5V Black Pill |
| HC-SR04 | GND | GND |
| HC-SR04 | Trig | PB0 |
| HC-SR04 | Echo | PA1 (TIM2_CH2, input capture) |
| Servo MG995 | Sinyal (oranye) | PA6 (TIM3_CH1, PWM 50 Hz) |
| Servo MG995 | VCC (merah) | + adaptor 5 V |
| Servo MG995 | GND (coklat) | GND |
| Adaptor 5 V 2 A | - (negatif) | GND, disatukan dengan GND Black Pill |
| CP2102 | RXD | PA9 (USART1_TX) |
| CP2102 | GND | GND |
| ST-Link | SWDIO | PA13 (DIO) |
| ST-Link | SWCLK | PA14 (CLK) |
| ST-Link | GND | GND |

Black Pill mendapat daya dari USB-C. LED on-board PC13 menyala saat keran terbuka dan berkedip cepat saat ada gangguan.

## Parameter

| Parameter | Nilai |
|---|---|
| Kp / Ki / Kd | 2 / 0,05 / 0 |
| Setpoint | 340 mm (jarak terbaca sensor) |
| Jarak terbaca saat wadah kosong | 370 mm |
| Sudut servo | 0° tutup, 60-180° buka |
| Periode kendali | 100 ms |
| Batas waktu pengisian | 90 detik |

## Hasil pengujian

| Pengujian | Kondisi galon | Waktu pengisian dari kosong |
|---|---|---|
| 1 | Tidak dicatat | 76 detik |
| 2 | Penuh | 75 detik |
| 3 | Mulai berkurang | 79 detik |

Pembacaan sensor naik-turun sekitar 1 cm, sehingga tinggi air akhir belum dapat ditentukan lebih teliti dari itu.

## Pengaman

- Keran menutup jika sensor gagal membaca 5 kali berturut-turut.
- Keran menutup jika pengisian lebih dari 90 detik. Tekan tombol KEY (PA0) untuk melanjutkan.
- Keran menutup jika ada benda dekat di bawah sensor.

## Cara menjalankan

1. Buka project di VS Code dengan PlatformIO.
2. Sambungkan ST-Link, lalu klik **Upload**.
3. Sesuaikan `monitor_port` di `platformio.ini` dengan port CP2102.
4. Buka **Serial Monitor** pada 115200 baud.

Contoh log: `jarak=371mm galat=31 sudut=126 keran=BUKA`

Nilai `MODE` di `src/main.c`:

| MODE | Fungsi |
|---|---|
| 0 | Sistem penuh dengan PID |
| 1 | Uji servo |
| 2 | Uji sensor |
