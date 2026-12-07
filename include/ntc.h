#ifndef _NTC_H_
#define _NTC_H_

#include <stdint.h>
#include "tms_config.h"

typedef enum
{
    NTC_STATUS_OK = 0,
    NTC_STATUS_FAULT_SHORT,    /* ADC near 0 (short to GND or R_ntc <= 0) */
    NTC_STATUS_FAULT_OPEN,     /* ADC near 4095 (open circuit or short to VCC) */
    NTC_STATUS_FAULT_RANGE_LOW /* Valid ADC, but temp < TMS_TEMP_MIN_C (implausible) */
} NtcStatus_t;

typedef struct
{
    uint16_t raw_adc;     /* 12-bit ADC count (0..4095) */
    float resistance_ohm; /* Compensated R_NTC after subtracting R_ON */
    float temp_c;         /* Calculated temperature in degC */
    NtcStatus_t status;   /* Sensor health status */
} NtcReading_t;

/* Convert a single 12-bit ADC count into resistance, temperature, and fault status */
NtcReading_t NTC_Convert(uint16_t raw_adc);

/* Convert an entire 6x8 raw ADC matrix into 48 NtcReading_t results */
void NTC_ConvertAll48(
    const uint16_t raw_ntc[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT],
    NtcReading_t out_readings[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT]);

#endif /* _NTC_H_ */