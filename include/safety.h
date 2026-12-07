#ifndef _SAFETY_H_
#define _SAFETY_H_

#include <stdint.h>
#include <stdbool.h>
#include "tms_config.h"
#include "mux.h"
#include "ntc.h"

/* Fault reason bitmask */
#define SAFETY_FAULT_NONE 0x00U
#define SAFETY_FAULT_OVERTEMP (1U << 0)     /* >= TMS_TEMP_MAX_C for >= 950 ms (EV5.8.9) */
#define SAFETY_FAULT_NTC_OPEN (1U << 1)     /* Open circuit / short to VCC (T11.9.2) */
#define SAFETY_FAULT_NTC_SHORT (1U << 2)    /* Short to GND (T11.9.2) */
#define SAFETY_FAULT_NTC_RANGE (1U << 3)    /* Temp < TMS_TEMP_MIN_C (T11.9.2c) */
#define SAFETY_FAULT_MUX_LOOPBACK (1U << 4) /* S0/S1 readback mismatch (T11.9.2a) */
#define SAFETY_FAULT_ADC_TIMEOUT (1U << 5)  /* ADC conversion hung */
#define SAFETY_FAULT_CLOCK_HSE (1U << 6)    /* HSE crystal failed (CSS triggered) */

typedef struct
{
    bool tms_ok;          /* True = healthy (TMS_OK pin HIGH), False = tripped (LOW) */
    uint8_t fault_flags;  /* Bitmask of SAFETY_FAULT_* */
    uint8_t fault_seg;    /* Segment (0..5) of first NTC that tripped */
    uint8_t fault_ntc;    /* NTC (0..7) of first NTC that tripped */
    float max_temp_c;     /* Highest valid cell temp in current scan */
    uint8_t max_temp_seg; /* Segment (0..5) of hottest NTC */
    uint8_t max_temp_ntc; /* NTC (0..7) of hottest NTC */
} SafetyState_t;

/* Configure TMS_OK (defaults LOW = safe) and heartbeat LED GPIOs */
void Safety_Init(void);

/* Enable CH32V203 Independent Watchdog (~250 ms timeout on 40 kHz LSI).
 * Call once after boot init succeeds, then call Safety_WatchdogFeed() every 10 ms. */
void Safety_WatchdogStart(void);
void Safety_WatchdogFeed(void);

/* Call once per 10 ms scan cycle with latest MuxStatus + 48 NTC readings.
 * Drives TMS_OK HIGH only after a healthy scan with no latched fault. */
void Safety_Evaluate(
    MuxStatus_t mux_status,
    const NtcReading_t readings[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT]);

/* Read current safety summary (for telemetry.c) */
const SafetyState_t *Safety_GetState(void);

/* Toggle bring-up heartbeat LED */
void Safety_ToggleLed(void);

#endif /* _SAFETY_H_ */