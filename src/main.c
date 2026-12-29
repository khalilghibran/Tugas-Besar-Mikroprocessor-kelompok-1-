/*
 * SIMULATOR PANAHAN DENGAN PENGARUH ANGIN - Kelompok 1
 * Telkom University | Mikroprosesor & Antarmuka
 * Papan target WeAct Black Pill STM32F411CEU6
 *
 * Hanya menggunakan berkas header perangkat CMSIS, tanpa HAL, LL, Arduino,
 * atau pustaka OLED eksternal. Gunakan lingkungan genericSTM32F411CE di PlatformIO.
 *
 * Pemetaan pin sesuai skema rangkaian
 *   PA0   GPIO       KEY bawaan (aktif LOW) memulai atau menghentikan uji buzzer berulang
 *   PA1   ADC1_IN1   RV1 mengatur sudut bidik (10..60 derajat)
 *   PA2   ADC1_IN2   RV2 mengatur kekuatan tarikan busur (0..100 persen)
 *   PA6   GPIO/AF2   Penggerak buzzer dengan PN2222A dan resistor 1 kΩ
 *   PA9   USART1_TX  AF7, ke RX FTDI (logika 3.3 V)
 *   PA10  USART1_RX  AF7, ke TX FTDI (logika 3.3 V)
 *   PB6   I2C1_SCL   AF4, open-drain, pull-up eksternal ke 3.3 V
 *   PB7   I2C1_SDA   AF4, open-drain, pull-up eksternal ke 3.3 V
 *   PB12  EXTI12     Aktif LOW dengan pull-up. Saat tombol dilepas, lakukan debounce
 *                    sebelum meluncurkan anak panah.
 *
 * Simulasi mengasumsikan OLED SSD1306 128x64 (alamat 7 bit 0x3C), buzzer aktif,
 * dan PA6 tidak digunakan bersama cip flash SPI. Tekan dan tahan SW1, lalu
 * lepaskan untuk memanah. Ronde berikutnya dimulai otomatis setelah hasil tampil.
 * Frekuensi clock HSI = SYSCLK = HCLK = PCLK1 = PCLK2 = 16 MHz.
 *
 * Simulasi menggunakan model numerik 2D sederhana dengan satuan SI virtual.
 *   ax = k*(wind - vx), ay = -g - k*vy
 *   k = 0.20/s (hambatan linear), g = 9.81 m/s^2.
 *   Sasaran berada di x = 12 m dengan pusat pada y = 2.5 m.
 * Model fisika permainan ini tidak dikalibrasi untuk panahan nyata.
 * Lihat RM0383 / DS10314 untuk pewaktuan dan susunan bit register periferal STM32F411.
 */

#include "stm32f411xe.h"
#include <stdint.h>
#include <stdbool.h>

/* ---------------- 1. Konfigurasi dan status program ---------------- */

#define BIT(n)              (1UL << (n))
#define CPU_HZ              16000000UL
#define TICK_HZ             100UL
#define DT                  0.01f
#define OLED_ADDR           0x3CU    /* Beberapa modul SSD1306 menggunakan 0x3D. */
#define OLED_WIDTH          128
#define OLED_HEIGHT         64
#define OLED_BYTES          1024U
#define BUTTON_MASK         BIT(12)
#define BUZZER_KEY_MASK     BIT(0)
#define DEBOUNCE_TICKS      3U       /* 30 ms */
#define ADC_PERIOD          2U       /* 20 ms saat membidik */
#define FRAME_PERIOD        4U       /* Laju nominal 25 bingkai per detik */
#define RESULT_TICKS        200U     /* 2 detik */
#define MAX_FLIGHT_TICKS    600U     /* Batas pengaman 6 detik */
#define UART_BAUD           115200UL
#define GRAVITY             9.81f
#define DRAG                0.20f
#define LAUNCH_HEIGHT       1.40f
#define TARGET_X            12.0f
#define TARGET_Y            2.50f
#define TARGET_RADIUS       1.60f
#define MIN_SPEED           10.0f
#define MAX_SPEED           18.0f
#define PI                  3.14159265358979323846f
#define SCENE_TOP           17
#define GROUND_PX           61
#define LAUNCH_PX           8
#define TARGET_PX           116

typedef enum { AIM, FLIGHT, RESULT } GameState;
typedef enum { OUT_HIT, OUT_TARGET_MISS, OUT_GROUND, OUT_TIMEOUT } Outcome;
typedef struct { float x, y, vx, vy; } Projectile;

static volatile uint32_t ticks;
static volatile uint32_t button_edge_tick;
static volatile uint32_t button_edge_seq;

static GameState state = AIM;
static Projectile arrow;
static uint32_t sim_tick, flight_ticks, result_tick;
static uint32_t round_no, total_score;
static uint8_t last_score;
static uint8_t aim_angle = 35U, aim_power = 50U;
static uint8_t shot_angle, shot_power;
static int8_t wind_tenths;          /* Angin dalam satuan 0.1 m/s, positif ke kanan. */
static float shot_speed, shot_wind;
static float impact_x, impact_y, impact_error;
static bool reached_target;
static Outcome outcome;

static uint32_t rng_state = 0xA341316CUL;
static uint8_t frame[OLED_BYTES];
static uint8_t trail[OLED_BYTES];
static uint16_t pot1_filtered, pot2_filtered;
static bool adc_valid;
static bool oled_online;
static bool button_armed;

/* ---------------- 2. Clock dan GPIO (pengaturan register langsung) ---------------- */

static void clock_init(void)
{
    /* Aktifkan HSI dan pilih sebagai sumber clock sebelum mengubah prescaler bus. */
    RCC->CR |= BIT(0);
    while ((RCC->CR & BIT(1)) == 0U) {}
    RCC->CFGR &= ~3UL;                     /* SW = HSI */
    while ((RCC->CFGR & (3UL << 2)) != 0U) {}
    RCC->CFGR &= ~((15UL << 4) | (7UL << 10) | (7UL << 13));
    /* AHB=/1, APB1=/1, APB2=/1. Timer menerima PCLK1=16 MHz. */
    SystemCoreClock = CPU_HZ;

    RCC->AHB1ENR |= BIT(0) | BIT(1);       /* GPIOA, GPIOB */
    RCC->APB1ENR |= BIT(0) | BIT(1) | BIT(21); /* TIM2, TIM3, I2C1 */
    RCC->APB2ENR |= BIT(4) | BIT(8) | BIT(14); /* USART1, ADC1, SYSCFG */
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;
    (void)RCC->APB2ENR;
}

static void gpio_init(void)
{
    /* PA0 sebagai masukan tombol KEY bawaan, aktif LOW dengan pull-up. */
    GPIOA->MODER &= ~3UL;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~3UL) | 1UL;

    /* PA1 dan PA2 dalam mode analog (MODER=11), tanpa resistor pull-up atau pull-down. */
    GPIOA->MODER = (GPIOA->MODER & ~((3UL << 2) | (3UL << 4)))
                 | (3UL << 2) | (3UL << 4);
    GPIOA->PUPDR &= ~((3UL << 2) | (3UL << 4));

    /* PA6 sebagai GPIO push-pull dengan TIM3_CH1 pada AF2 untuk uji PWM.
       Tulis LOW ke latch keluaran SEBELUM mengaktifkan mode keluaran. */
    GPIOA->BSRR = BIT(22);         /* Buzzer mati saat PA6 LOW. */
    GPIOA->OTYPER &= ~BIT(6);
    GPIOA->PUPDR &= ~(3UL << 12);
    GPIOA->OSPEEDR &= ~(3UL << 12); /* Kecepatan keluaran rendah */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(15UL << 24)) | (2UL << 24);
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << 12)) | (1UL << 12);

    /* PA9 dan PA10 memakai AF7 USART1, push-pull.
       Pull-up menjaga RX tetap HIGH saat FTDI tidak terhubung. */
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((15UL << 4) | (15UL << 8)))
                  | (7UL << 4) | (7UL << 8);
    GPIOA->MODER = (GPIOA->MODER & ~((3UL << 18) | (3UL << 20)))
                 | (2UL << 18) | (2UL << 20);
    GPIOA->OTYPER &= ~(BIT(9) | BIT(10));
    GPIOA->PUPDR = (GPIOA->PUPDR & ~((3UL << 18) | (3UL << 20)))
                 | (1UL << 20);
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~((3UL << 18) | (3UL << 20)))
                   | (2UL << 18) | (2UL << 20);

    /* PB6 dan PB7 memakai AF4 I2C1, open-drain. Disarankan memakai pull-up eksternal. */
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~((15UL << 24) | (15UL << 28)))
                  | (4UL << 24) | (4UL << 28);
    GPIOB->OTYPER |= BIT(6) | BIT(7);
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~((3UL << 12) | (3UL << 14)))
                   | (3UL << 12) | (3UL << 14);
    GPIOB->PUPDR &= ~((3UL << 12) | (3UL << 14));
    GPIOB->MODER = (GPIOB->MODER & ~((3UL << 12) | (3UL << 14)))
                 | (2UL << 12) | (2UL << 14);

    /* PB12 sebagai masukan (MODER=00) untuk tombol aktif LOW dengan pull-up internal. */
    GPIOB->MODER &= ~(3UL << 24);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3UL << 24)) | (1UL << 24);
}   

/* ---------------- 3. TIM2 dan EXTI12 ---------------- */

static void tim2_init(void)
{
    TIM2->CR1 = 0U;
    TIM2->DIER = 0U;
    TIM2->PSC = 1599U;             /* 16 MHz / 1600 = 10 kHz */
    TIM2->ARR = 99U;               /* 10 kHz / 100 = 100 Hz */
    TIM2->CNT = 0U;
    TIM2->EGR = BIT(0);            /* UG menerapkan nilai prescaler. */
    TIM2->SR = 0U;                 /* Hapus flag UIF yang dipicu oleh UG. */
    TIM2->DIER = BIT(0);           /* UIE */
    NVIC_SetPriority(TIM2_IRQn, 1U);
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 = BIT(0);            /* CEN */
}

void TIM2_IRQHandler(void)
{
    if ((TIM2->SR & BIT(0)) != 0U) {
        TIM2->SR = 0U;             /* Hanya interupsi pembaruan yang aktif. */
        ++ticks;
    }
}

static void exti12_init(void)
{
    EXTI->IMR &= ~BUTTON_MASK;
    /* EXTICR4[3:0]=0001 memilih GPIOB untuk EXTI12. */
    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~15UL) | 1UL;
    EXTI->FTSR |= BUTTON_MASK;     /* Tombol ditekan */
    EXTI->RTSR |= BUTTON_MASK;     /* Tombol dilepas */
    EXTI->PR = BUTTON_MASK;        /* Hapus flag tertunda (W1C) sebelum mengaktifkan IRQ. */
    button_edge_tick = ticks;
    NVIC_SetPriority(EXTI15_10_IRQn, 2U);
    NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
    EXTI->IMR |= BUTTON_MASK;
}

void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & BUTTON_MASK) != 0U) {
        EXTI->PR = BUTTON_MASK;
        button_edge_tick = ticks;
        ++button_edge_seq;        /* Tanpa jeda, ADC, I2C, atau simulasi fisika di ISR. */
    }
}

static void wait_ticks(uint32_t duration)
{
    uint32_t start = ticks;
    while ((uint32_t)(ticks - start) < duration) { __WFI(); }
}

/* ---------------- 4. Pemindaian dua kanal ADC1 ---------------- */

static void adc_init(void)
{
    /* Reset ADC beserta prescaler bersama. Pembagi bawaan /2 menghasilkan clock ADC 8 MHz. */
    RCC->APB2RSTR |= BIT(8);
    RCC->APB2RSTR &= ~BIT(8);

    ADC1->CR1 = BIT(8);            /* SCAN=1, RES=00 (12 bit) */
    ADC1->CR2 = BIT(10);           /* EOCS=1 mengatur EOC setiap kali konversi selesai. */
    ADC1->SMPR2 = (7UL << 3) | (7UL << 6); /* 480 siklus untuk kanal 1 dan 2 */
    ADC1->SQR1 = BIT(20);          /* L=1 untuk dua konversi reguler */
    ADC1->SQR2 = 0U;
    ADC1->SQR3 = 1UL | (2UL << 5); /* Urutan pertama PA1, kedua PA2 */
    ADC1->SR = 0U;
    ADC1->CR2 |= BIT(0);           /* ADON */
}

static bool adc_read_pair(uint16_t *a, uint16_t *b)
{
    uint16_t value[2];
    uint32_t start = ticks;

    ADC1->SR = 0U;
    ADC1->CR2 |= BIT(30);          /* SWSTART untuk grup reguler */
    for (uint32_t rank = 0; rank < 2U; ++rank) {
        while ((ADC1->SR & BIT(1)) == 0U) { /* EOC */
            if ((ADC1->SR & BIT(5)) != 0U ||
                (uint32_t)(ticks - start) >= 3U) {
                adc_init();       /* Pulihkan ADC jika waktu habis atau terjadi overrun. */
                return false;
            }
        }
        if ((ADC1->SR & BIT(5)) != 0U) {
            adc_init();
            return false;
        }
        value[rank] = (uint16_t)(ADC1->DR & 0xFFFUL); /* Pembacaan ini menghapus EOC. */
    }
    *a = value[0];
    *b = value[1];
    return true;
}

static void update_controls(void)
{
    uint16_t a, b;
    if (!adc_read_pair(&a, &b)) {
        adc_valid = false;
        return;
    }
    if (!adc_valid) {
        pot1_filtered = a;
        pot2_filtered = b;
    } else {
        /* Filter IIR menghaluskan data. Hasil = 3/4 nilai sebelumnya + 1/4 sampel baru. */
        pot1_filtered = (uint16_t)((3UL * pot1_filtered + a + 2U) / 4U);
        pot2_filtered = (uint16_t)((3UL * pot2_filtered + b + 2U) / 4U);
    }
    adc_valid = true;
    aim_angle = (uint8_t)(10U + (50UL * pot1_filtered + 2047U) / 4095U);
    aim_power = (uint8_t)((100UL * pot2_filtered + 2047U) / 4095U);

    /* Campurkan variasi pembacaan ADC ke nilai internal pembangkit bilangan acak semu.
       RNG ini tidak cocok untuk keperluan keamanan. */
    rng_state ^= (uint32_t)a | ((uint32_t)b << 12);
    if (rng_state == 0U) { rng_state = 0xA341316CUL; }
}

/* ---------------- 5. USART1: 115200, 8N1 ---------------- */

static void uart_init(void)
{
    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    /* OVER8=0. BRR=round(16 MHz / 115200)=139 (0x008B). */
    USART1->BRR = (CPU_HZ + UART_BAUD / 2U) / UART_BAUD;
    USART1->CR1 = BIT(13) | BIT(3) | BIT(2); /* UE, TE, RE */
}

static void uart_char(char c)
{
    uint32_t start = ticks;
    while ((USART1->SR & BIT(7)) == 0U) { /* TXE */
        if ((uint32_t)(ticks - start) >= 3U) { return; }
    }
    USART1->DR = (uint32_t)(uint8_t)c;
}

static void uart_str(const char *s)
{
    while (*s != '\0') { uart_char(*s++); }
}

static void uart_u32(uint32_t n)
{
    char tmp[10];
    uint32_t len = 0U;
    do {
        tmp[len++] = (char)('0' + n % 10U);
        n /= 10U;
    } while (n != 0U);
    while (len > 0U) { uart_char(tmp[--len]); }
}

static void uart_float2(float v)
{
    if (v < 0.0f) { uart_char('-'); v = -v; }
    uint32_t scaled = (uint32_t)(v * 100.0f + 0.5f);
    uart_u32(scaled / 100U);
    uart_char('.');
    uart_char((char)('0' + (scaled / 10U) % 10U));
    uart_char((char)('0' + scaled % 10U));
}

/* ---------------- 6. Buzzer pada GPIO PA6 dan uji PWM TIM3 ---------------- */

/* TIM2 menjadwalkan tiap langkah dalam satuan 10 ms. TIM3 menghasilkan nada uji. */
typedef enum { BUZZER_OFF, BUZZER_DC, BUZZER_PWM } BuzzerMode;
typedef struct { BuzzerMode mode; uint8_t duration; uint16_t frequency_hz; } BuzzerStep;
static const BuzzerStep shoot_tones[] = {
    {BUZZER_DC, 15U, 0U}
};
static const BuzzerStep hit_tones[] = {
    {BUZZER_DC, 20U, 0U}, {BUZZER_OFF, 12U, 0U}, {BUZZER_DC, 20U, 0U},
    {BUZZER_OFF, 12U, 0U}, {BUZZER_DC, 40U, 0U}
};
static const BuzzerStep miss_tones[] = {
    {BUZZER_DC, 100U, 0U}
};
static const BuzzerStep test_tones[] = {
    {BUZZER_DC, 200U, 0U}, {BUZZER_OFF, 50U, 0U},
    {BUZZER_PWM, 150U, 1000U}, {BUZZER_PWM, 150U, 2000U},
    {BUZZER_PWM, 150U, 2500U}, {BUZZER_PWM, 150U, 3000U},
    {BUZZER_PWM, 150U, 4000U}, {BUZZER_PWM, 150U, 5000U}
};
static const BuzzerStep *tone_sequence;
static uint8_t tone_count, tone_index;
static uint32_t tone_deadline;
static bool buzzer_test_enabled;

static void buzzer_pwm_init(void)
{
    TIM3->CR1 = 0U;
    TIM3->PSC = 0U;
    TIM3->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2; /* Mode PWM 1 */
    TIM3->CCER = TIM_CCER_CC1E;
}

static void buzzer_set(BuzzerMode mode, uint16_t frequency_hz)
{
    if (mode == BUZZER_PWM) {
        const uint32_t period = CPU_HZ / frequency_hz;
        TIM3->CR1 = 0U;
        TIM3->ARR = period - 1U;
        TIM3->CCR1 = period / 2U;
        TIM3->EGR = TIM_EGR_UG;
        TIM3->CR1 = TIM_CR1_CEN;
        GPIOA->MODER = (GPIOA->MODER & ~(3UL << 12)) | (2UL << 12);
        return;
    }

    GPIOA->BSRR = mode == BUZZER_DC ? BIT(6) : BIT(22);
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << 12)) | (1UL << 12);
    TIM3->CR1 = 0U;
}

static void start_sound(const BuzzerStep *sequence, uint8_t count)
{
    if (sequence == 0 || count == 0U) {
        tone_sequence = 0;
        buzzer_set(BUZZER_OFF, 0U);
        return;
    }
    tone_sequence = sequence;
    tone_count = count;
    tone_index = 0U;
    buzzer_set(sequence[0].mode, sequence[0].frequency_hz);
    tone_deadline = ticks + sequence[0].duration;
}

static void service_sound(uint32_t now)
{
    if (tone_sequence != 0) {
        if ((int32_t)(now - tone_deadline) < 0) { return; }
        if (++tone_index < tone_count) {
            const BuzzerStep *step = &tone_sequence[tone_index];
            buzzer_set(step->mode, step->frequency_hz);
            tone_deadline = now + step->duration;
            return;
        }
        start_sound(0, 0U);
    }

    if (buzzer_test_enabled) {
        start_sound(test_tones, (uint8_t)(sizeof(test_tones) / sizeof(test_tones[0])));
    }
}

static void service_buzzer_key(uint32_t now)
{
    static bool pressed;
    static bool candidate_pressed;
    static uint32_t candidate_tick;
    const bool raw_pressed = (GPIOA->IDR & BUZZER_KEY_MASK) == 0U;

    if (raw_pressed != candidate_pressed) {
        candidate_pressed = raw_pressed;
        candidate_tick = now;
    }
    if (candidate_pressed == pressed ||
        (uint32_t)(now - candidate_tick) < DEBOUNCE_TICKS) {
        return;
    }

    pressed = candidate_pressed;
    if (pressed) {
        buzzer_test_enabled = !buzzer_test_enabled;
        if (!buzzer_test_enabled && tone_sequence == test_tones) {
            start_sound(0, 0U);
        }
    }
}

/* ---------------- 7. Periferal I2C1 sebagai master dan SSD1306 ---------------- */

#define I2C_ERRORS (BIT(8) | BIT(9) | BIT(10) | BIT(11) | BIT(14))

static void i2c_init(void)
{
    RCC->APB1RSTR |= BIT(21);
    RCC->APB1RSTR &= ~BIT(21);

    I2C1->CR1 = 0U;               /* PE=0 selama pengaturan waktu */
    I2C1->CR2 = 16U;              /* Frekuensi clock APB1 dalam MHz */
    /* Mode cepat dengan rasio waktu LOW terhadap HIGH 2:1. CCR=ceil(16 MHz/(3*400 kHz))=14.
       Frekuensi nominal SCL 380.95 kHz, masih di bawah batas 400 kHz. */
    I2C1->CCR = BIT(15) | 14U;
    I2C1->TRISE = 5U;             /* floor(16 MHz * 300 ns) + 1 */
    I2C1->OAR1 = BIT(14);         /* Bit cadangan ini harus bernilai 1. */
    I2C1->CR1 = BIT(0);           /* PE=1 */
}

static bool i2c_wait_sr1(uint32_t flag)
{
    uint32_t start = ticks;
    for (;;) {
        uint32_t sr1 = I2C1->SR1;
        if ((sr1 & I2C_ERRORS) != 0U) { return false; }
        if ((sr1 & flag) == flag) { return true; }
        if ((uint32_t)(ticks - start) >= 4U) { return false; }
    }
}

static bool i2c_write(uint8_t address, uint8_t control,
                      const uint8_t *data, uint16_t len)
{
    uint32_t start = ticks;

    while ((I2C1->SR2 & BIT(1)) != 0U) { /* BUSY */
        if ((uint32_t)(ticks - start) >= 4U) { goto fail; }
    }
    I2C1->CR1 |= BIT(8);          /* START */
    if (!i2c_wait_sr1(BIT(0))) { goto fail; } /* SB */

    I2C1->DR = (uint32_t)address << 1; /* Alamat 7 bit, operasi tulis */
    if (!i2c_wait_sr1(BIT(1))) { goto fail; } /* ADDR */

    (void)I2C1->SR1;
    (void)I2C1->SR2;              /* Baca SR1 lalu SR2 untuk menghapus ADDR. */

    if (!i2c_wait_sr1(BIT(7))) { goto fail; } /* TXE */
    I2C1->DR = control;
    for (uint16_t i = 0; i < len; ++i) {
        if (!i2c_wait_sr1(BIT(7))) { goto fail; }
        I2C1->DR = data[i];
    }
    if (!i2c_wait_sr1(BIT(2))) { goto fail; } /* BTF menandakan byte terakhir sudah terkirim. */
    I2C1->CR1 |= BIT(9);          /* STOP */
    return true;

fail:
    if ((I2C1->SR2 & BIT(0)) != 0U) { I2C1->CR1 |= BIT(9); }
    I2C1->SR1 &= ~I2C_ERRORS;
    i2c_init();                  /* Coba akses OLED lagi nanti agar program tidak macet. */
    return false;
}

static bool oled_init(void)
{
    static const uint8_t init[] = {
        0xAE,              /* Matikan layar */
        0xD5, 0x80,        /* Atur clock layar */
        0xA8, 0x3F,        /* Atur rasio multipleks 1/64 */
        0xD3, 0x00, 0x40,  /* Atur pergeseran tampilan dan baris awal */
        0x8D, 0x14,        /* Aktifkan pompa muatan internal */
        0x20, 0x00,        /* Gunakan pengalamatan horizontal */
        0xA1, 0xC8,        /* Petakan ulang segmen dan balik arah pemindaian COM */
        0xDA, 0x12,        /* Atur pin COM untuk layar 128x64 */
        0x81, 0x7F,        /* Atur kontras */
        0xD9, 0xF1,        /* Atur waktu pengisian awal */
        0xDB, 0x40,        /* VCOMH */
        0xA4, 0xA6, 0x2E, /* Tampilkan isi RAM dalam mode normal dan matikan pengguliran */
        0xAF               /* Nyalakan layar */
    };
    return i2c_write(OLED_ADDR, 0x00U, init, (uint16_t)sizeof(init));
}

static bool oled_flush(void)
{
    static const uint8_t window[] = {0x21, 0, 127, 0x22, 0, 7};
    if (!i2c_write(OLED_ADDR, 0x00U, window, (uint16_t)sizeof(window))) {
        return false;
    }
    return i2c_write(OLED_ADDR, 0x40U, frame, OLED_BYTES);
}

/* ---------------- 8. Penyangga tampilan, fon 5x7, dan grafis ---------------- */

/* Tabel bitmap ringkas buatan sendiri, disusun per kolom (LSB di atas).
   Semua huruf menggunakan bentuk kapital. */
static const uint8_t digit_font[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}
};
static const uint8_t letter_font[26][5] = {
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
};

static uint8_t glyph(char c, int column)
{
    if (c >= '0' && c <= '9') { return digit_font[c - '0'][column]; }
    if (c >= 'A' && c <= 'Z') { return letter_font[c - 'A'][column]; }
    switch (c) {
        case ':': return column == 2 ? 0x36U : 0U;
        case '.': return column == 2 ? 0x40U : 0U;
        case '-': return 0x08U;
        case '+': return column == 2 ? 0x3EU : 0x08U;
        case '/': return (uint8_t)(0x40U >> column);
        case '%': {
            static const uint8_t percent[] = {0x63,0x13,0x08,0x64,0x63};
            return percent[column];
        }
        default: return 0U;
    }
}

static void pixel(uint8_t *buffer, int x, int y)
{
    if (x >= 0 && x < OLED_WIDTH && y >= 0 && y < OLED_HEIGHT) {
        buffer[(uint32_t)(y >> 3) * OLED_WIDTH + (uint32_t)x]
            |= (uint8_t)(1U << (y & 7));
    }
}

static void line(uint8_t *buffer, int x0, int y0, int x1, int y1,
                 int top_clip)
{
    int dx = x1 >= x0 ? x1 - x0 : x0 - x1;
    int sx = x0 < x1 ? 1 : -1;
    int dy = -(y1 >= y0 ? y1 - y0 : y0 - y1);
    int sy = y0 < y1 ? 1 : -1;
    int error = dx + dy;

    for (;;) {
        if (y0 >= top_clip) { pixel(buffer, x0, y0); }
        if (x0 == x1 && y0 == y1) { break; }
        int e2 = 2 * error;
        if (e2 >= dy) { error += dy; x0 += sx; }
        if (e2 <= dx) { error += dx; y0 += sy; }
    }
}

static void draw_text(int x, int y, const char *s)
{
    while (*s != '\0' && x < OLED_WIDTH) {
        for (int col = 0; col < 5; ++col) {
            uint8_t bits = glyph(*s, col);
            for (int row = 0; row < 7; ++row) {
                if ((bits & (1U << row)) != 0U) {
                    pixel(frame, x + col, y + row);
                }
            }
        }
        x += 6;
        ++s;
    }
}

static void draw_number(int x, int y, uint32_t n, uint8_t digits)
{
    char s[11];
    if (digits > 10U) { digits = 10U; }
    s[digits] = '\0';
    for (int i = (int)digits - 1; i >= 0; --i) {
        s[i] = (char)('0' + n % 10U);
        n /= 10U;
    }
    draw_text(x, y, s);
}

static int screen_x(float x)
{
    return LAUNCH_PX + (int)(x * ((TARGET_PX - LAUNCH_PX) / TARGET_X));
}

static int screen_y(float y)
{
    return GROUND_PX - (int)(y * 4.0f + 0.5f);
}

/* Aproksimasi sin/cos tanpa libm berlaku untuk rentang 10..60 derajat.
 * Deret Taylor orde tujuh untuk sin dan orde enam untuk cos. */
static float sin_angle(uint8_t degrees)
{
    float x = (float)degrees * PI / 180.0f;
    float x2 = x * x;
    return x * (1.0f + x2 * (-1.0f/6.0f +
              x2 * (1.0f/120.0f - x2/5040.0f)));
}

static float cos_angle(uint8_t degrees)
{
    float x = (float)degrees * PI / 180.0f;
    float x2 = x * x;
    return 1.0f + x2 * (-0.5f + x2 * (1.0f/24.0f - x2/720.0f));
}

static void draw_target(void)
{
    int cy = screen_y(TARGET_Y);
    /* Tampak samping sasaran memperlihatkan bidang vertikal dan zona skor. */
    line(frame, TARGET_PX, screen_y(TARGET_Y + TARGET_RADIUS),
         TARGET_PX, screen_y(TARGET_Y - TARGET_RADIUS), SCENE_TOP);
    line(frame, TARGET_PX - 3, cy - 6, TARGET_PX + 3, cy - 6, SCENE_TOP);
    line(frame, TARGET_PX - 4, cy + 6, TARGET_PX + 4, cy + 6, SCENE_TOP);
    line(frame, TARGET_PX - 4, cy, TARGET_PX + 4, cy, SCENE_TOP);
    line(frame, TARGET_PX - 2, cy - 3, TARGET_PX + 2, cy - 3, SCENE_TOP);
    line(frame, TARGET_PX - 2, cy + 3, TARGET_PX + 2, cy + 3, SCENE_TOP);
    /* Penyangga sasaran */
    line(frame, TARGET_PX, cy + 7, TARGET_PX, GROUND_PX, SCENE_TOP);
}

static void draw_bow(void)
{
    int y = screen_y(LAUNCH_HEIGHT);
    line(frame, LAUNCH_PX - 3, y - 7, LAUNCH_PX + 2, y - 4, SCENE_TOP);
    line(frame, LAUNCH_PX + 2, y - 4, LAUNCH_PX + 2, y + 4, SCENE_TOP);
    line(frame, LAUNCH_PX + 2, y + 4, LAUNCH_PX - 3, y + 7, SCENE_TOP);
    line(frame, LAUNCH_PX - 3, y - 7, LAUNCH_PX - 3, y + 7, SCENE_TOP);

    if (state == AIM) {
        int ax = LAUNCH_PX + (int)(13.0f * cos_angle(aim_angle));
        int ay = y - (int)(8.0f * sin_angle(aim_angle));
        line(frame, LAUNCH_PX, y, ax, ay, SCENE_TOP);
        if (button_armed) {
            line(frame, LAUNCH_PX - 6, y, LAUNCH_PX - 3, y - 7, SCENE_TOP);
            line(frame, LAUNCH_PX - 6, y, LAUNCH_PX - 3, y + 7, SCENE_TOP);
        }
    }
}

static void draw_arrow(void)
{
    int x = screen_x(arrow.x);
    int y = screen_y(arrow.y);
    if (x < 0 || x >= OLED_WIDTH || y < SCENE_TOP || y >= OLED_HEIGHT) {
        return;
    }
    pixel(frame, x, y);
    if (y > SCENE_TOP) { pixel(frame, x, y - 1); }
    pixel(frame, x, y + 1);
    pixel(frame, x - 1, y);
    pixel(frame, x + 1, y);
}

static void draw_game(void)
{
    for (uint32_t i = 0U; i < OLED_BYTES; ++i) { frame[i] = trail[i]; }

    /* HUD terdiri dari dua baris setinggi 8 piksel. Lebar tiap karakter 6 piksel. */
    int wind = (int)wind_tenths;
    int mag = wind < 0 ? -wind : wind;
    draw_text(0, 0, "W:");
    draw_text(12, 0, wind < 0 ? "-" : "+");
    draw_number(18, 0, (uint32_t)(mag / 10), 1U);
    draw_text(24, 0, ".");
    draw_number(30, 0, (uint32_t)(mag % 10), 1U);
    draw_text(36, 0, "M/S");
    draw_text(66, 0, "R:");
    draw_number(78, 0, round_no % 1000U, 3U);
    /* Panah menunjukkan arah angin. Tanda arah juga selalu tampil pada nilai kecepatan. */
    line(frame, 112, 3, 125, 3, 0);
    if (wind > 0) {
        line(frame, 121, 0, 125, 3, 0);
        line(frame, 121, 6, 125, 3, 0);
    } else {
        line(frame, 116, 0, 112, 3, 0);
        line(frame, 116, 6, 112, 3, 0);
    }

    draw_text(0, 8, "A:");
    draw_number(12, 8, state == AIM ? aim_angle : shot_angle, 2U);
    draw_text(30, 8, "P:");
    draw_number(42, 8, state == AIM ? aim_power : shot_power, 3U);
    draw_text(60, 8, "%");
    draw_text(72, 8, "T:");
    draw_number(84, 8, total_score % 10000U, 4U);
    line(frame, 0, 16, 127, 16, 0);

    line(frame, 0, GROUND_PX, 127, GROUND_PX, SCENE_TOP);
    draw_target();
    draw_bow();

    if (state != AIM) { draw_arrow(); }

    if (state == AIM) {
        if (!adc_valid) { draw_text(27, 19, "ADC ERROR"); }
        else if (button_armed) { draw_text(27, 19, "RELEASE"); }
        else { draw_text(21, 19, "HOLD TO DRAW"); }
    } else if (state == FLIGHT) {
        /* Tampilkan hanya lintasan yang terlihat agar teks status tidak menutupi
           piksel lintasan saat anak panah mencapai bagian atas area permainan. */
    } else {
        /* Bersihkan area kecil untuk teks status agar lintasan tidak menutupi tulisan. */
        for (int y = 19; y < 27; ++y) {
            for (int x = 32; x < 98; ++x) {
                frame[(y >> 3) * OLED_WIDTH + x] &= (uint8_t)~(1U << (y & 7));
            }
        }
        draw_text(33, 19, last_score > 0U ? "HIT " : "MISS");
        draw_number(63, 19, last_score, 2U);
        draw_text(78, 19, "/10");
    }
}

/* ---------------- 9. Angin, skor, dan simulasi gerak proyektil ---------------- */

static uint32_t random_u32(void)
{
    uint32_t x = rng_state;
    if (x == 0U) { x = 0xA341316CUL; }
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}

static void next_round(void)
{
    /* Kecepatan angin bertanda berada dalam rentang -5.0..-0.5 atau +0.5..+5.0 m/s.
       Nilainya berubah secara acak semu setiap ronde tanpa urutan tetap. */
    int8_t previous_wind = wind_tenths;
    do {
        int8_t magnitude = (int8_t)(5U + random_u32() % 46U);
        wind_tenths = (random_u32() & 1U) != 0U ? magnitude : -magnitude;
    } while (wind_tenths == previous_wind);
    ++round_no;
    for (uint32_t i = 0U; i < OLED_BYTES; ++i) { trail[i] = 0U; }
    button_armed = false;
    last_score = 0U;
    state = AIM;
}

static uint8_t score_for_error(float e)
{
    if (e <= 0.25f) { return 10U; }
    if (e <= 0.55f) { return 8U; }
    if (e <= 0.90f) { return 6U; }
    if (e <= 1.20f) { return 4U; }
    if (e <= TARGET_RADIUS) { return 2U; }
    return 0U;
}

static void log_shot(void)
{
    /* Kirim satu baris CSV setiap tembakan selesai (115200 baud, 8 bit data, tanpa paritas).
       Nilai negatif berarti angin ke kiri (melawan panah), positif ke kanan (searah panah).
       impact_y_m menyatakan ketinggian aktual panah di bidang sasaran atau titik jatuh.
       error_m=NA jika anak panah tidak mencapai bidang sasaran. */
    uart_u32(round_no);           uart_char(',');
    uart_u32(shot_angle);         uart_char(',');
    uart_u32(shot_power);         uart_char(',');
    uart_float2(shot_speed);      uart_char(',');
    uart_float2(shot_wind);       uart_char(',');
    uart_float2(impact_x);        uart_char(',');
    uart_float2(impact_y);        uart_char(',');
    if (reached_target) { uart_float2(impact_error); }
    else { uart_str("NA"); }
    uart_char(',');
    uart_u32(last_score);        uart_char(',');
    uart_u32(total_score);       uart_char(',');
    switch (outcome) {
        case OUT_HIT: uart_str("HIT"); break;
        case OUT_TARGET_MISS: uart_str("TARGET_MISS"); break;
        case OUT_GROUND: uart_str("GROUND_MISS"); break;
        default: uart_str("TIMEOUT"); break;
    }
    uart_str("\r\n");
}

static void finish_shot(Outcome ending)
{
    outcome = ending;
    impact_x = arrow.x;
    impact_y = arrow.y;
    reached_target = (ending == OUT_HIT || ending == OUT_TARGET_MISS);
    impact_error = reached_target ? impact_y - TARGET_Y : 0.0f;
    if (impact_error < 0.0f) { impact_error = -impact_error; }

    last_score = reached_target ? score_for_error(impact_error) : 0U;
    total_score += last_score;
    if (reached_target) {
        outcome = last_score > 0U ? OUT_HIT : OUT_TARGET_MISS;
    }

    state = RESULT;
    result_tick = ticks;
    button_armed = false;
    if (last_score > 0U) {
        start_sound(hit_tones, (uint8_t)(sizeof(hit_tones)/sizeof(hit_tones[0])));
    } else {
        start_sound(miss_tones, (uint8_t)(sizeof(miss_tones)/sizeof(miss_tones[0])));
    }
    log_shot();                  /* Fungsi ini tidak pernah dipanggil dari ISR. */
}

static void fire_arrow(void)
{
    if (state != AIM || !adc_valid) { return; }
    /* Pertahankan nilai ADC dan kecepatan angin selama anak panah melesat. */
    shot_angle = aim_angle;
    shot_power = aim_power;
    shot_wind = (float)wind_tenths / 10.0f;
    shot_speed = MIN_SPEED + (MAX_SPEED - MIN_SPEED) * shot_power / 100.0f;
    arrow.x = 0.0f;
    arrow.y = LAUNCH_HEIGHT;
    arrow.vx = shot_speed * cos_angle(shot_angle);
    arrow.vy = shot_speed * sin_angle(shot_angle);
    flight_ticks = 0U;
    sim_tick = ticks;
    pixel(trail, screen_x(arrow.x), screen_y(arrow.y));
    state = FLIGHT;
    button_armed = false;
    rng_state ^= ticks;
    start_sound(shoot_tones, (uint8_t)(sizeof(shoot_tones)/sizeof(shoot_tones[0])));
}

/* Lakukan tepat satu langkah integrasi numerik untuk setiap detak TIM2 (10 ms).
 * Gunakan metode titik tengah (RK2) untuk hambatan linear yang bergantung pada kecepatan.
 *   a0 = percepatan(v0), vmid = v0 + a0*dt/2,
 *   posisi baru = posisi lama + vmid*dt,
 *   kecepatan baru = kecepatan lama + percepatan(vmid)*dt.
 * Gunakan interpolasi untuk mencari perpotongan PERTAMA dengan bidang sasaran atau tanah.
 * Anak panah yang jatuh sebelum mencapai sasaran tidak mendapat skor.
 */
static void physics_step(void)
{
    const float ox = arrow.x, oy = arrow.y;
    float ax0 = DRAG * (shot_wind - arrow.vx);
    float ay0 = -GRAVITY - DRAG * arrow.vy;
    float vmx = arrow.vx + ax0 * DT * 0.5f;
    float vmy = arrow.vy + ay0 * DT * 0.5f;
    float nx = ox + vmx * DT;
    float ny = oy + vmy * DT;
    float nvx = arrow.vx + DRAG * (shot_wind - vmx) * DT;
    float nvy = arrow.vy + (-GRAVITY - DRAG * vmy) * DT;

    float target_fraction = 2.0f, ground_fraction = 2.0f;
    bool ended = false;
    Outcome ending = OUT_TIMEOUT;

    if (ox < TARGET_X && nx >= TARGET_X) {
        target_fraction = (TARGET_X - ox) / (nx - ox);
    }
    if (oy > 0.0f && ny <= 0.0f) {
        ground_fraction = oy / (oy - ny);
    }

    if (target_fraction <= 1.0f && target_fraction <= ground_fraction) {
        arrow.x = TARGET_X;
        arrow.y = oy + (ny - oy) * target_fraction;
        ending = OUT_HIT;   /* Skor menentukan hasil HIT atau TARGET_MISS. */
        ended = true;
    } else if (ground_fraction <= 1.0f) {
        arrow.x = ox + (nx - ox) * ground_fraction;
        arrow.y = 0.0f;
        ending = OUT_GROUND;
        ended = true;
    } else {
        arrow.x = nx;
        arrow.y = ny;
        arrow.vx = nvx;
        arrow.vy = nvy;
    }

    line(trail, screen_x(ox), screen_y(oy),
         screen_x(arrow.x), screen_y(arrow.y), SCENE_TOP);

    if (++flight_ticks >= MAX_FLIGHT_TICKS && !ended) {
        ended = true;
        ending = OUT_TIMEOUT;
    }
    if (ended) { finish_shot(ending); }
}

/* ---------------- 10. Debounce nonblokir saat tombol ditekan dan dilepas ---------------- */

static bool button_stable_high, button_candidate_high;
static uint32_t button_seen_seq, button_candidate_tick;

static void button_sync(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    button_stable_high = (GPIOB->IDR & BUTTON_MASK) != 0U;
    button_candidate_high = button_stable_high;
    button_seen_seq = button_edge_seq;
    button_candidate_tick = ticks;
    __set_PRIMASK(primask);
    button_armed = false;   /* Jika tombol ditahan saat mulai, lepaskan lalu tekan kembali. */
}

static void service_button(void)
{
    /* Baca aktivitas EXTI dan kondisi fisik pin secara bersamaan agar datanya konsisten. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = ticks;
    uint32_t seq = button_edge_seq;
    uint32_t edge_at = button_edge_tick;
    bool raw_high = (GPIOB->IDR & BUTTON_MASK) != 0U;
    __set_PRIMASK(mask);

    if (seq != button_seen_seq) {
        button_seen_seq = seq;
        button_candidate_high = raw_high;
        button_candidate_tick = edge_at;
    } else if (raw_high != button_candidate_high) {
        button_candidate_high = raw_high;
        button_candidate_tick = now;
    }

    if (button_candidate_high == button_stable_high ||
        (uint32_t)(now - button_candidate_tick) < DEBOUNCE_TICKS) {
        return;
    }

    button_stable_high = button_candidate_high;
    if (!button_stable_high) {       /* Tepi turun setelah debounce menandai tarikan busur. */
        button_armed = (state == AIM);
    } else {                        /* Lepaskan panah pada tepi naik setelah debounce. */
        bool should_fire = button_armed && state == AIM;
        button_armed = false;
        if (should_fire) { fire_arrow(); }
    }
}

/* ---------------- 11. Titik masuk program dan perulangan utama kooperatif ---------------- */

int main(void)
{
    clock_init();
    gpio_init();
    buzzer_pwm_init();
#ifdef BUZZER_CONTINUOUS_TEST
    buzzer_test_enabled = true;
#endif
    uart_init();
    i2c_init();
    tim2_init();
    adc_init();
    exti12_init();
    button_sync();

    /* Tunggu hingga OLED dan ADC stabil setelah daya dinyalakan. */
    wait_ticks(10U);
    for (uint32_t i = 0U; i < 8U; ++i) {
        update_controls();
        (void)random_u32();
    }
    next_round();
    button_sync();

    uart_str("\r\nARCHERY WIND SIMULATOR - GROUP 1\r\n");
    uart_str("round,angle_deg,power_pct,speed_mps,wind_mps,"
             "impact_x_m,impact_y_m,error_m,score,total,outcome\r\n");

    oled_online = oled_init();
    if (!oled_online) { uart_str("# OLED not responding; check address/wiring.\r\n"); }

    uint32_t last_adc = ticks - ADC_PERIOD;
    uint32_t last_frame = ticks - FRAME_PERIOD;
    uint32_t last_oled_retry = ticks;

    for (;;) {
        uint32_t now = ticks;

        /* Proses SEMUA detak TIM2 yang telah berlalu. Jika hanya mengandalkan satu bit
           penanda interupsi, langkah simulasi bisa terlewat saat transfer data ke OLED. */
        if (state == FLIGHT) {
            while (state == FLIGHT && sim_tick != now) {
                ++sim_tick;
                physics_step();
            }
        }

        now = ticks;  /* physics_step mungkin sudah menyelesaikan dan mencatat tembakan. */
        if (state == RESULT && (uint32_t)(now - result_tick) >= RESULT_TICKS) {
            next_round();
        }

        /* Baca masukan hanya saat membidik agar parameter tembakan tidak berubah. */
        if (state == AIM && (uint32_t)(now - last_adc) >= ADC_PERIOD) {
            last_adc = now;
            update_controls();
        }

        service_button();
        now = ticks;
        service_buzzer_key(now);
        service_sound(now);

        now = ticks;
        if (oled_online && (uint32_t)(now - last_frame) >= FRAME_PERIOD) {
            last_frame = now;
            draw_game();
            if (!oled_flush()) {
                oled_online = false;
                last_oled_retry = ticks;
                uart_str("# OLED transfer failed; retrying.\r\n");
            }
        } else if (!oled_online &&
                   (uint32_t)(now - last_oled_retry) >= TICK_HZ) {
            last_oled_retry = now;
            oled_online = oled_init();
            if (oled_online) { uart_str("# OLED recovered.\r\n"); }
        }

        /* Interupsi membangunkan CPU. Perulangan utama menangani semua pekerjaan berat. */
        __WFI();
    }
}
