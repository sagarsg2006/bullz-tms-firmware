#ifndef _ADC_H_
#define _ADC_H_

#include <stdint.h>
#include <stdbool.h>
#include "tms_config.h"

/* Configure GPIOA/B/C analog pins, enable ADC1 clock, set 55.5-cycle sample time,
 * and run hardware self-calibration. Returns false if calibration times out. */
bool ADC_Init(void);

/* Perform one software-triggered 12-bit conversion on a single channel (0..15).
 * Returns false if EOC times out. */
bool ADC_ReadChannel(uint8_t channel, uint16_t *out_val);

/* Read all 12 TMS analog channels (Seg 0..5 OUT_1 & OUT_2) into out_buf[12].
 * Takes ~75 us at 12 MHz ADCCLK. Returns false if any conversion times out. */
bool ADC_ReadAll12(uint16_t out_buf[TMS_NUM_ADC_CHANNELS]);

#endif /* _ADC_H_ */