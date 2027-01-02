#ifndef _TMS_CONFIG_H_
#define _TMS_CONFIG_H_

#include <stdint.h>

/* ============================================================================
 * 1. Pack & Multiplexer Geometry
 * ============================================================================ */
#define TMS_NUM_SEGMENTS 6U
#define TMS_NTCS_PER_SEGMENT 8U
#define TMS_TOTAL_NTCS (TMS_NUM_SEGMENTS * TMS_NTCS_PER_SEGMENT) /* 48 */
#define TMS_MUX_STATES 4U                                        /* S1,S0 = 00..11 */
#define TMS_NUM_ADC_CHANNELS 12U                                 /* 2 mux outputs x 6 segs */

/* ============================================================================
 * 2. CH32V203RBT6 (LQFP64) ADC Channel Assignment
 *    Seg 0..5 -> OUT_1 (2Z) and OUT_2 (1Z)
 *    Uses ADC_IN0..11: PA0..PA7 (0..7), PB0..PB1 (8..9), PC0..PC1 (10..11)
 * ============================================================================ */
#define TMS_ADC_CH_SEG0_OUT1 0U  /* PA0 */
#define TMS_ADC_CH_SEG0_OUT2 1U  /* PA1 */
#define TMS_ADC_CH_SEG1_OUT1 2U  /* PA2 */
#define TMS_ADC_CH_SEG1_OUT2 3U  /* PA3 */
#define TMS_ADC_CH_SEG2_OUT1 4U  /* PA4 */
#define TMS_ADC_CH_SEG2_OUT2 5U  /* PA5 */
#define TMS_ADC_CH_SEG3_OUT1 6U  /* PA6 */
#define TMS_ADC_CH_SEG3_OUT2 7U  /* PA7 */
#define TMS_ADC_CH_SEG4_OUT1 8U  /* PB0 */
#define TMS_ADC_CH_SEG4_OUT2 9U  /* PB1 */
#define TMS_ADC_CH_SEG5_OUT1 10U /* PC0 */
#define TMS_ADC_CH_SEG5_OUT2 11U /* PC1 */

/* Segment-board schematic mapping (NMUX1309APWJ, 0-based NTC index 0..7 = NTC_1..NTC_8):
 *   OUT_1 = 1Z (NTC_1..NTC_4), OUT_2 = 2Z (NTC_5..NTC_8)
 *   addr 0 (S1=0,S0=0): 1Y0 -> NTC_1 (0), 2Y0 -> NTC_5 (4)
 *   addr 1 (S1=0,S0=1): 1Y1 -> NTC_2 (1), 2Y1 -> NTC_6 (5)
 *   addr 2 (S1=1,S0=0): 1Y2 -> NTC_3 (2), 2Y2 -> NTC_7 (6)
 *   addr 3 (S1=1,S0=1): 1Y3 -> NTC_4 (3), 2Y3 -> NTC_8 (7)
 */
#define TMS_MUX_OUT1_MAP {0U, 1U, 2U, 3U}
#define TMS_MUX_OUT2_MAP {4U, 5U, 6U, 7U}

/* ============================================================================
 * 3. GPIO Pin Assignment (avoids SWD PA13/14, USART1 PA9/10, CAN1 PB8/9, BOOT1 PB2)
 * ============================================================================ */
/* Mux address outputs (shared daisy chain) */
#define TMS_MUX_S0_PORT GPIOB
#define TMS_MUX_S0_PIN 12U /* PB12 */
#define TMS_MUX_S1_PORT GPIOB
#define TMS_MUX_S1_PIN 13U /* PB13 */

/* Mux address loopback inputs from Segment 6 (T11.9.2 SCS check) */
#define TMS_MUX_FB_S0_PORT GPIOB
#define TMS_MUX_FB_S0_PIN 14U /* PB14 */
#define TMS_MUX_FB_S1_PORT GPIOB
#define TMS_MUX_FB_S1_PIN 15U /* PB15 */

/* Fail-safe shutdown output (active HIGH = OK, external pull-down to GND -> AMS latch) */
#define TMS_OK_PORT GPIOC
#define TMS_OK_PIN 6U /* PC6 */

/* Debug / heartbeat LED for bring-up */
#define TMS_LED_PORT GPIOC
#define TMS_LED_PIN 7U /* PC7 */

/* ============================================================================
 * 4. Clock, ADC & Timing Parameters
 * ============================================================================ */
#define TMS_SYSCLK_HZ 72000000UL  /* 72 MHz SYSCLK / PCLK2 */
#define TMS_ADCCLK_HZ 12000000UL  /* PCLK2 / 6 = 12 MHz (<= 14 MHz max) */
#define TMS_ADC_MAX_COUNTS 4095U  /* 12-bit right-aligned */
#define TMS_MUX_SETTLE_US 100U    /* Settling delay after switching S0/S1 */
#define TMS_ADC_SAMPLES_PER_CH 8U /* 8x oversampling per channel (~45 us/ch, ~2.6 ms/48 NTCs) */

#define TMS_SCAN_PERIOD_MS 50U /* 20 Hz full 48-NTC scan -> 19 ticks = 950 ms, 4 ticks = 200 ms */

/* ============================================================================
 * 5. Analog Front-End & NTC Parameters (Shared Pull-Up on NMUX1309A-Q100 Z1/Z2)
 *
 * ============================================================================ */
#define TMS_R_PULLUP_OHM 10000.0f /* R1, R2 = 10 kOhm */
#define TMS_R_MUX_ON_OHM 95.0f    /* NMUX1309A-Q100 typ R_ON at 3.3 V */
#define TMS_NTC_R25_OHM 10000.0f  /* NTC nominal resistance at 25 C */
#define TMS_NTC_T25_K 298.15f     /* 25.0 C in Kelvin */
#define TMS_NTC_BETA_K 3950.0f    /* NTC B25/85 constant */

/* ============================================================================
 * 6. Safety & Fault Thresholds (EV5.8.4, EV5.8.9, T11.9.2)
 * ============================================================================ */
#define TMS_TEMP_MAX_C 58.0f  /* 2 C safety margin below 60 C rule limit (EV5.8.4) */
#define TMS_TEMP_MIN_C -20.0f /* low plausibility limit */

/* Raw ADC bounds for short-to-GND (< 40) and open-circuit / short-to-VCC (> 4055) */
#define TMS_ADC_SHORT_LIMIT 40U
#define TMS_ADC_OPEN_LIMIT 4055U

/* Persistence timers (in 10 ms scan ticks) */
#define TMS_OVERTEMP_TRIP_MS 950U                                      /* Trip slightly under 1000 ms (EV5.8.9) */
#define TMS_OVERTEMP_TICKS (TMS_OVERTEMP_TRIP_MS / TMS_SCAN_PERIOD_MS) /* 95 ticks */
#define TMS_FAULT_TRIP_MS 200U                                         /* Open/short/mux-loopback fault debounce */
#define TMS_FAULT_TICKS (TMS_FAULT_TRIP_MS / TMS_SCAN_PERIOD_MS)       /* 20 ticks */

#endif /* _TMS_CONFIG_H_ */