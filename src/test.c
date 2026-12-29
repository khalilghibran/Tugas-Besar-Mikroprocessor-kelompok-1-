/*
 * Program diagnostik sementara untuk STM32F411 Black Pill, hanya menggunakan CMSIS.
 * Untuk menjalankan uji ini, atur build_src_filter = +<test.c> lalu unggah program.
 * PA6 tetap dalam mode masukan selama pengujian.
 *
 * Saat LED pengguna di PC13 menyala, PA6 menggunakan pull-up lemah selama 5 s.
 * Saat LED pengguna di PC13 padam, PA6 menggunakan pull-down lemah selama 5 s.
 * Ukur tegangan pada pad A6 terhadap GND selama kedua fase tersebut.
 * Jika PA6 terhubung ke basis transistor NPN melalui resistor 1 kΩ, tegangan
 * pada PA6 bisa jauh di bawah 3.3 V meskipun pull-up lemah aktif. Pembacaan
 * masukan digital LOW saja tidak membuktikan adanya hubung singkat.
 * Pengujian ini menggunakan multimeter. Buzzer tidak perlu berbunyi.
 */
#include "stm32f411xe.h"
#include <stdint.h>

#define MASK(n) (1UL << (n))

static void init_pins(void)
{
    RCC->AHB1ENR |= MASK(0) | MASK(2);
    (void)RCC->AHB1ENR;
    GPIOA->MODER &= ~(3UL << 12);      /* PA6 sebagai masukan */
    GPIOA->PUPDR &= ~(3UL << 12);
    GPIOC->BSRR = MASK(13);            /* LED PC13 mula-mula padam */
    GPIOC->OTYPER &= ~MASK(13);
    GPIOC->OSPEEDR &= ~(3UL << 26);
    GPIOC->PUPDR &= ~(3UL << 26);
    GPIOC->MODER = (GPIOC->MODER & ~(3UL << 26)) | MASK(26);
}

static void phase(uint32_t led_on)
{
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3UL << 12)) |
                   ((led_on ? 1UL : 2UL) << 12);
    GPIOC->BSRR = led_on ? MASK(29) : MASK(13);
}

static void wait_five_seconds(void)
{
    for (uint32_t ms = 0; ms < 5000U; ++ms) {
        while ((SysTick->CTRL & MASK(16)) == 0U) { }
    }
}

int main(void)
{
    init_pins();
    SystemCoreClockUpdate();
    SysTick->CTRL = 0U;
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL = 0U;
    SysTick->CTRL = MASK(2) | MASK(0); /* Clock prosesor, polling tanpa IRQ */
    for (;;) {
        phase(1U);
        wait_five_seconds();
        phase(0U);
        wait_five_seconds();
    }
}
