/*
 * SISTEM PENGISI AIR OTOMATIS BERBASIS PID - STM32F411 (Black Pill), CMSIS register, tanpa HAL
 *
 * Sensor  : HC-SR04  Trig = PB0 (GPIO), Echo = PA1 (TIM2_CH2 input capture)
 * Aktuator: Servo MG995 di keran dispenser, sinyal PA6 = TIM3_CH1 (PWM 50 Hz)
 * Log     : USART1 TX = PA9, 115200 8N1 (opsional, lewat CP2102)
 * Indikator: LED on-board PC13 (aktif low) menyala saat keran terbuka
 * Clock   : HSI 16 MHz (default setelah reset)
 *
 * Cara kerja: sensor di atas wadah mengukur JARAK ke permukaan air.
 *   galat (mm) = jarak terukur - SETPOINT_MM   (positif = air belum penuh)
 *   PID mengubah galat menjadi sudut servo (bukaan keran).
 *   Galat <= CLOSE_BAND_MM  -> keran menutup;  galat >= OPEN_BAND_MM -> keran membuka lagi.
 *
 * MODE 0 = sistem penuh (PID)   MODE 1 = uji servo saja   MODE 2 = uji sensor saja (cetak jarak)
 */
#include "stm32f4xx.h"
#include <stdint.h>

#pragma GCC diagnostic ignored "-Wunused-function"   /* MODE 1/2 tidak memakai semua fungsi */

#define MODE            0       /* mulai dari 2 (kalibrasi sensor), lalu 1, terakhir 0 */

#define F_CPU_HZ        16000000UL
#define BIT(n)          (1UL << (n))

/* ===================== PARAMETER (WAJIB DIKALIBRASI) ===================== */
/* Wadah: diameter 160 mm, tinggi 60 mm -> 1 mm air = +-20 mL
 * Jarak sensor: dasar wadah kosong 400 mm, air penuh 370 mm (kedalaman 20-30 mm) */
#define SETPOINT_MM      340      /* jarak sensor ke air saat wadah PENUH */
#define CLOSE_BAND_MM      2      /* galat <= ini : keran menutup */
#define OPEN_BAND_MM      10      /* galat >= ini : keran membuka lagi (histeresis) */
#define SENSOR_MIN_MM     20      /* HC-SR04 tidak akurat di bawah ~2 cm */
#define SENSOR_MAX_MM    400      /* harus di atas jarak wadah kosong (400 mm) */
#define SOUND_M_S        348UL    /* cepat rambat bunyi pada +-28 C (343 = 20 C) */
#define SAMPLE_MS        100      /* periode ukur + kendali */

#define KP               2.00f    /* derajat per mm */
#define KI               0.05f    /* derajat per (mm x detik) */
#define KD               0.00f    /* derajat per (mm / detik) */

#define SERVO_CLOSE_DEG    0      /* sudut keran tertutup */
#define VALVE_START_DEG    60      /* sudut saat air MULAI mengalir (ukur sendiri) */
#define VALVE_MAX_DEG     180      /* sudut bukaan maksimum */
#define SLEW_DEG_STEP      60      /* batas kenaikan sudut per siklus (membuka perlahan) */
#define SERVO_US_0DEG   1000      /* lebar pulsa pada 0 derajat */
#define SERVO_US_180DEG 2000      /* lebar pulsa pada 180 derajat */

#define FILL_TIMEOUT_S    90      /* keran terbuka lebih lama dari ini = anggap gangguan */
#define SENSOR_FAIL_MAX    5      /* gagal baca beruntun -> keran ditutup (fail-safe) */

/* ===================== VARIABEL GLOBAL ===================== */
static volatile uint32_t ms_ticks = 0;

typedef enum { E_IDLE, E_WAIT_RISE, E_WAIT_FALL, E_DONE } echo_t;
static volatile echo_t   echo_state = E_IDLE;
static volatile uint32_t t_rise = 0, echo_us = 0;

/* ===================== UTILITAS ===================== */
void SysTick_Handler(void) { ms_ticks++; }
static void delay_ms(uint32_t ms) { uint32_t t = ms_ticks; while ((uint32_t)(ms_ticks - t) < ms) { } }

typedef struct { char *b; uint8_t n, max; } sb_t;
static sb_t sb_new(char *b, uint8_t max) { sb_t s = { b, 0, max }; return s; }
static void sb_s(sb_t *s, const char *t) { while (*t && s->n < s->max) s->b[s->n++] = *t++; }
static void sb_u(sb_t *s, uint32_t v) {
    char t[10]; uint8_t n = 0;
    do { t[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n && s->n < s->max) s->b[s->n++] = t[--n];
}
static void sb_i(sb_t *s, int32_t v) { if (v < 0) { sb_s(s, "-"); v = -v; } sb_u(s, (uint32_t)v); }

static void uart_putc(char c) { while (!(USART1->SR & USART_SR_TXE)) { } USART1->DR = (uint8_t)c; }
static void uart_line(sb_t *s) {
    s->b[s->n] = 0;
    for (const char *p = s->b; *p; p++) uart_putc(*p);
    uart_putc('\r'); uart_putc('\n');
}

static void gpio_mode(GPIO_TypeDef *g, uint8_t pin, uint32_t mode) {
    g->MODER = (g->MODER & ~(3UL << (pin * 2))) | (mode << (pin * 2));
}
static void gpio_pull(GPIO_TypeDef *g, uint8_t pin, uint32_t pull) {
    g->PUPDR = (g->PUPDR & ~(3UL << (pin * 2))) | (pull << (pin * 2));
}
static void gpio_af(GPIO_TypeDef *g, uint8_t pin, uint32_t af) {
    uint8_t i = pin >> 3, sh = (uint8_t)((pin & 7) * 4);
    g->AFR[i] = (g->AFR[i] & ~(0xFUL << sh)) | (af << sh);
}

/* ===================== SERVO (TIM3_CH1, 50 Hz) ===================== */
static void servo_set_deg(uint8_t deg) {
    if (deg > 180) deg = 180;
    TIM3->CCR1 = SERVO_US_0DEG + (uint32_t)deg * (SERVO_US_180DEG - SERVO_US_0DEG) / 180;  /* 1 tik = 1 us */
}

/* ===================== HC-SR04 (TIM2_CH2 input capture) ===================== */
void TIM2_IRQHandler(void) {
    if (TIM2->SR & TIM_SR_CC2IF) {
        uint32_t v = TIM2->CCR2;                       /* membaca CCR2 menghapus flag */
        if (echo_state == E_WAIT_RISE) {               /* tepi naik: catat waktu, lalu tunggu tepi turun */
            t_rise = v;
            echo_state = E_WAIT_FALL;
            TIM2->CCER &= ~TIM_CCER_CC2E;
            TIM2->CCER |= TIM_CCER_CC2P;               /* polaritas = tepi turun */
            TIM2->CCER |= TIM_CCER_CC2E;
        } else if (echo_state == E_WAIT_FALL) {        /* tepi turun: lebar pulsa = selisih waktu */
            echo_us = v - t_rise;
            echo_state = E_DONE;
            TIM2->DIER &= ~TIM_DIER_CC2IE;
            TIM2->CCER &= ~(TIM_CCER_CC2E | TIM_CCER_CC2P);
        }
    }
}

static void sonar_trigger(void) {
    TIM2->CCER &= ~(TIM_CCER_CC2E | TIM_CCER_CC2P);    /* tepi naik */
    TIM2->CCER |= TIM_CCER_CC2E;
    TIM2->SR = ~TIM_SR_CC2IF;
    echo_state = E_WAIT_RISE;
    TIM2->DIER |= TIM_DIER_CC2IE;
    GPIOB->BSRR = BIT(0);                              /* Trig tinggi 10 us */
    uint32_t t = TIM2->CNT;
    while ((uint32_t)(TIM2->CNT - t) < 12) { }
    GPIOB->BSRR = BIT(0 + 16);
}

static void sonar_abort(void) {
    TIM2->DIER &= ~TIM_DIER_CC2IE;
    TIM2->CCER &= ~(TIM_CCER_CC2E | TIM_CCER_CC2P);
    echo_state = E_IDLE;
}

/* ===================== KENDALI (PID + logika keran) ===================== */
/* BEGIN CONTROL */
static float   integ = 0.0f, prev_err = 0.0f;
static uint8_t valve_open = 0;
static uint8_t fault = 0;                              /* 0 normal, 1 sensor gagal, 2 isi terlalu lama */
static uint8_t fail_count = 0;
static uint32_t open_start_ms = 0;
static uint8_t cur_deg = SERVO_CLOSE_DEG;

static uint16_t hist[5];
static uint8_t  hist_n = 0, hist_ready = 0;

static uint16_t median5(uint16_t v) {                  /* penapis median 5 sampel */
    uint16_t a[5];
    if (!hist_ready) { for (uint8_t i = 0; i < 5; i++) hist[i] = v; hist_ready = 1; }
    hist[hist_n] = v; hist_n = (uint8_t)((hist_n + 1) % 5);
    for (uint8_t i = 0; i < 5; i++) a[i] = hist[i];
    for (uint8_t i = 1; i < 5; i++) {
        uint16_t k = a[i]; int8_t j = (int8_t)(i - 1);
        while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
        a[j + 1] = k;
    }
    return a[2];
}

/* satu siklus kendali; dist_mm hanya berarti jika valid != 0; mengembalikan sudut servo */
static uint8_t control_step(uint16_t dist_mm, uint8_t valid, uint32_t now_ms, int32_t *err_out) {
    const float dt = SAMPLE_MS / 1000.0f;
    const float umax = (float)(VALVE_MAX_DEG - VALVE_START_DEG);
    int32_t err = 0;

    if (!valid) {
        if (++fail_count >= SENSOR_FAIL_MAX) { valve_open = 0; fault = 1; }
    } else {
        fail_count = 0;
        if (fault == 1) fault = 0;                     /* sensor pulih */
        err = (int32_t)median5(dist_mm) - SETPOINT_MM;

        if (valve_open) {
            if (err <= CLOSE_BAND_MM) { valve_open = 0; integ = 0.0f; }
        } else if (!fault && err >= OPEN_BAND_MM) {
            valve_open = 1; integ = 0.0f; prev_err = (float)err; open_start_ms = now_ms;
        }
    }
    *err_out = err;

    if (valve_open && (now_ms - open_start_ms) > (uint32_t)FILL_TIMEOUT_S * 1000UL) {
        valve_open = 0; fault = 2;                     /* terkunci sampai KEY ditekan */
    }

    uint8_t target = SERVO_CLOSE_DEG;
    if (valve_open && valid) {
        float e = (float)err;
        integ += e * dt;
        if (KI > 0.0f) {                               /* anti-windup */
            float imax = umax / KI;
            if (integ > imax) integ = imax;
            if (integ < 0.0f) integ = 0.0f;
        }
        float u = KP * e + KI * integ + KD * (e - prev_err) / dt;
        prev_err = e;
        if (u < 0.0f) u = 0.0f;
        if (u > umax) u = umax;
        target = (uint8_t)(VALVE_START_DEG + u + 0.5f);
    } else if (valve_open) {
        target = cur_deg;                              /* sensor gagal sesaat: tahan posisi */
    }

    if (target > cur_deg) {                            /* membuka perlahan, menutup seketika */
        uint8_t room = (uint8_t)(target - cur_deg);
        cur_deg = (uint8_t)(cur_deg + (room > SLEW_DEG_STEP ? SLEW_DEG_STEP : room));
    } else {
        cur_deg = target;
    }
    return cur_deg;
}
/* END CONTROL */

/* ===================== INISIALISASI ===================== */
static void init_all(void) {
    SysTick->LOAD = F_CPU_HZ / 1000 - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    gpio_mode(GPIOC, 13, 1); GPIOC->BSRR = BIT(13);    /* LED on-board mati */
    gpio_mode(GPIOB, 0, 1);  GPIOB->BSRR = BIT(16);    /* Trig output, awal rendah */
    gpio_mode(GPIOA, 0, 0);  gpio_pull(GPIOA, 0, 1);   /* KEY: input pull-up */
    gpio_mode(GPIOA, 1, 2);  gpio_af(GPIOA, 1, 1);  gpio_pull(GPIOA, 1, 2);   /* Echo: TIM2_CH2 (AF1) */
    gpio_mode(GPIOA, 6, 2);  gpio_af(GPIOA, 6, 2);     /* Servo: TIM3_CH1 (AF2) */
    gpio_mode(GPIOA, 9, 2);  gpio_af(GPIOA, 9, 7);     /* UART TX (AF7) */

    /* TIM2: 32-bit, tik 1 us; kanal 2 = input capture (tanpa prescaler, filter ringan) */
    TIM2->PSC = 15; TIM2->ARR = 0xFFFFFFFFUL;
    TIM2->CCMR1 = (1UL << 8) | (3UL << 12);            /* CC2S = 01 (TI2), IC2F = 3 */
    TIM2->EGR = TIM_EGR_UG; TIM2->SR = 0; TIM2->CR1 = TIM_CR1_CEN;
    NVIC_SetPriority(TIM2_IRQn, 2);
    NVIC_EnableIRQ(TIM2_IRQn);

    /* TIM3: PWM servo 50 Hz, tik 1 us */
    TIM3->PSC = 15; TIM3->ARR = 19999;
    TIM3->CCMR1 = (6UL << 4) | TIM_CCMR1_OC1PE;
    TIM3->CCER  = TIM_CCER_CC1E;
    servo_set_deg(SERVO_CLOSE_DEG);
    TIM3->EGR = TIM_EGR_UG; TIM3->CR1 = TIM_CR1_CEN;

    /* USART1 115200 8N1 (hanya kirim) */
    USART1->BRR = (F_CPU_HZ + 115200UL / 2) / 115200UL;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;

    NVIC_SetPriority(SysTick_IRQn, 5);
}

/* ===================== PROGRAM UTAMA ===================== */
int main(void) {
    init_all();
    delay_ms(500);                                     /* beri waktu sensor dan daya stabil */

#if MODE == 1
    while (1) {                                        /* uji servo: 0 -> 45 -> 90 derajat */
        servo_set_deg(0);  delay_ms(2000);
        servo_set_deg(45); delay_ms(2000);
        servo_set_deg(VALVE_MAX_DEG); delay_ms(2000);
    }
#else
    uint32_t t_sample = ms_ticks, t_trig = 0, t_led = 0;
    uint8_t measuring = 0;

    while (1) {
        if (!measuring && (uint32_t)(ms_ticks - t_sample) >= SAMPLE_MS) {
            t_sample = ms_ticks; t_trig = ms_ticks;
            sonar_trigger(); measuring = 1;
        }

        if (measuring && (echo_state == E_DONE || (uint32_t)(ms_ticks - t_trig) >= 40)) {
            uint8_t valid = 0;
            uint16_t d = 0;
            if (echo_state == E_DONE) {
                uint32_t mm = echo_us * SOUND_M_S / 2000UL;   /* bolak-balik, jadi dibagi 2 */
                if (mm >= SENSOR_MIN_MM && mm <= SENSOR_MAX_MM) { d = (uint16_t)mm; valid = 1; }
            }
            sonar_abort();
            measuring = 0;

            int32_t err = 0;
#if MODE == 2
            if (valid) err = (int32_t)d - SETPOINT_MM;
            uint8_t ang = SERVO_CLOSE_DEG;
#else
            uint8_t ang = control_step(d, valid, ms_ticks, &err);
            servo_set_deg(ang);
#endif
            char b[72]; sb_t s = sb_new(b, 70);
            sb_s(&s, "jarak="); if (valid) sb_u(&s, d); else sb_s(&s, "-");
            sb_s(&s, "mm galat="); sb_i(&s, err);
            sb_s(&s, " sudut="); sb_u(&s, ang);
            sb_s(&s, " keran="); sb_s(&s, valve_open ? "BUKA" : "TUTUP");
            if (fault) { sb_s(&s, " GANGGUAN="); sb_u(&s, fault); }
            uart_line(&s);
        }

        /* LED: menyala = keran terbuka; berkedip cepat = gangguan (KEY menghapus) */
        if (fault) {
            if ((uint32_t)(ms_ticks - t_led) >= 100) { t_led = ms_ticks; GPIOC->ODR ^= BIT(13); }
            if (fault == 2 && !(GPIOA->IDR & BIT(0))) fault = 0;
        } else {
            if (valve_open) GPIOC->BSRR = BIT(13 + 16); else GPIOC->BSRR = BIT(13);
        }
    }
#endif
}
