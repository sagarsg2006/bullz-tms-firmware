#include "clock.h"
#include "tms_config.h"
#include "ch32fun.h"

#define CLOCK_LOCK_TIMEOUT 500000UL
#define TICKS_PER_US (TMS_SYSCLK_HZ / 1000000UL) /* 72 */
#define TICKS_PER_MS (TMS_SYSCLK_HZ / 1000UL)    /* 72000 */

static volatile bool g_hse_failed = false;

static void SysTick_Init_72MHz(void)
{
    SysTick->CTLR = 0; /* Stop counter */
    SysTick->CNT = 0;  /* Reset 64-bit count */
    SysTick->SR = 0;   /* Clear status */
    /* STCLK = 1 (HCLK = 72 MHz), MODE = 0 (upcount), STRE = 0 (free-run), STE = 1 (enable) */
    SysTick->CTLR = (1U << 2) | (1U << 0);
}

bool Clock_Init(void)
{
    uint32_t timeout;

    /* 1. Switch temporarily to HSI so PLL can be safely reconfigured */
    RCC->CTLR |= (1U << 0); /* HSION = 1 */
    timeout = CLOCK_LOCK_TIMEOUT;
    while (!(RCC->CTLR & (1U << 1)) && --timeout)
        ; /* Wait HSIRDY */

    RCC->CFGR0 &= ~(0x3U << 0); /* SW = 00 (HSI) */
    timeout = CLOCK_LOCK_TIMEOUT;
    while (((RCC->CFGR0 & (0x3U << 2)) != 0U) && --timeout)
        ;

    /* 2. Disable PLL before changing its source/multiplier */
    RCC->CTLR &= ~(1U << 24); /* PLLON = 0 */
    timeout = CLOCK_LOCK_TIMEOUT;
    while ((RCC->CTLR & (1U << 25)) && --timeout)
        ; /* Wait PLLRDY == 0 */

    /* 3. Enable 32 MHz HSE crystal */
    RCC->CTLR &= ~(1U << 18); /* HSEBYP = 0 (crystal, not ext clock) */
    RCC->CTLR |= (1U << 16);  /* HSEON = 1 */
    timeout = CLOCK_LOCK_TIMEOUT;
    while (!(RCC->CTLR & (1U << 17))) /* Wait HSERDY */
    {
        if (--timeout == 0U)
        {
            g_hse_failed = true;
            return false;
        }
    }

    /* 4. Configure bus prescalers & ADC clock BEFORE switching to 72 MHz:
     *    HPRE   [7:4]   = 0000 -> HCLK   = SYSCLK / 1 = 72 MHz
     *    PPRE1  [10:8]  = 100  -> PCLK1  = HCLK   / 2 = 36 MHz (CAN/TIM2)
     *    PPRE2  [13:11] = 000  -> PCLK2  = HCLK   / 1 = 72 MHz (ADC/GPIO)
     *    ADCPRE [15:14] = 10   -> ADCCLK = PCLK2  / 6 = 12 MHz (<= 14 MHz max) */
    RCC->CFGR0 &= ~((0xFU << 4) | (0x7U << 8) | (0x7U << 11) | (0x3U << 14));
    RCC->CFGR0 |= ((0x4U << 8) | (0x2U << 14));

    /* 5. Configure PLL: source = HSE / 4 *(PLLXTPRE=0 on RBT6 -> 8 MHz), multiplier = x9 -> 72 MHz */

    RCC->CFGR0 &= ~((1U << 17) | (1U << 16) | (0xFU << 18));
    RCC->CFGR0 |= ((1U << 16) | (0x7U << 18)); /* PLLSRC = 1 (HSE), PLLMUL = 0111 (x9) */

    /* 6. Enable PLL and wait for lock */
    RCC->CTLR |= (1U << 24); /* PLLON = 1 */
    timeout = CLOCK_LOCK_TIMEOUT;
    while (!(RCC->CTLR & (1U << 25))) /* Wait PLLRDY */
    {
        if (--timeout == 0U)
        {
            return false;
        }
    }

    /* 7. Select PLL as SYSCLK */
    RCC->CFGR0 &= ~(0x3U << 0);
    RCC->CFGR0 |= (0x2U << 0); /* SW = 10 (PLL) */
    timeout = CLOCK_LOCK_TIMEOUT;
    while ((RCC->CFGR0 & (0x3U << 2)) != (0x2U << 2))
    {
        if (--timeout == 0U)
        {
            return false;
        }
    }

    /* 8. Enable Clock Security System (auto-switches to HSI + triggers NMI if crystal fails) */
    RCC->CTLR |= (1U << 19); /* CSSON = 1 */

    /* 9. Start 64-bit SysTick at 72 MHz */
    SysTick_Init_72MHz();

    return true;
}

uint32_t Clock_Millis(void)
{
    return (uint32_t)(SysTick->CNT / (uint64_t)TICKS_PER_MS);
}

void Clock_DelayUs(uint32_t us)
{
    uint64_t start = SysTick->CNT;
    uint64_t wait = (uint64_t)us * (uint64_t)TICKS_PER_US;
    while ((SysTick->CNT - start) < wait)
        ;
}

bool Clock_HasHseFailed(void)
{
    return g_hse_failed;
}

/* NMI handler catches Clock Security System (CSSF = bit 7 of RCC_INTR) */
void NMI_Handler(void) __attribute__((interrupt));
void NMI_Handler(void)
{
    if (RCC->INTR & (1U << 7)) /* CSSF set -> HSE crystal failed */
    {
        RCC->INTR |= (1U << 23); /* CSSC = 1 (clear CSS flag) */
        g_hse_failed = true;
    }
}