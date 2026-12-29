# Sistem Pengisi Air Otomatis untuk Hewan Berbasis PID

Final project Sistem Kendali dan Mekanika, Kelompok 1

Board: STM32F411 Black Pill (CMSIS, register langsung, PlatformIO)

| Komponen | Pin |
|---|---|
| HC-SR04 Trig / Echo | PB0 / PA1 (TIM2) |
| Servo MG995 | PA6 (TIM3, PWM 50 Hz) |
| UART log (CP2102) | PA9, 115200 baud |

Parameter: Kp = 2, Ki = 0,05, Kd = 0, setpoint 340 mm.

MODE 0 = sistem penuh, MODE 1 = uji servo, MODE 2 = uji sensor.
