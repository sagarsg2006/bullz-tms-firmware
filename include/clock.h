#ifndef _CLOCK_H_
#define _CLOCK_H_

#include <stdint.h>
#include <stdbool.h>

/* Configure 8 MHz HSE -> PLL x9 (72 MHz SYSCLK), PCLK2 = 72 MHz,
 * ADCCLK = PCLK2 / 6 (12 MHz), CSS enabled, and 72 MHz SysTick.
 * Returns false if HSE or PLL fails to lock within timeout. */
bool Clock_Init(void);

/* Monotonic uptime in milliseconds (for 10 ms scan scheduling & 1 s timers) */
uint32_t Clock_Millis(void);

/* Blocking microsecond delay (for 100 us mux settling & 1 us ADC t_STAB) */
void Clock_DelayUs(uint32_t us);

/* Check if Clock Security System detected an HSE crystal failure */
bool Clock_HasHseFailed(void);

#endif /* _CLOCK_H_ */