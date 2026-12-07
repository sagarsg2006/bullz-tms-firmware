#ifndef _MUX_H_
#define _MUX_H_

#include <stdint.h>
#include <stdbool.h>
#include "tms_config.h"

typedef enum
{
    MUX_OK = 0,
    MUX_ERR_LOOPBACK,   /* S0/S1 readback from Segment 6 did not match (T11.9.2) */
    MUX_ERR_ADC_TIMEOUT /* ADC conversion timed out */
} MuxStatus_t;

/* Configure S0/S1 as push-pull outputs and S0_FB/S1_FB as pull-down inputs */
void Mux_Init(void);

/* Set mux address (0..3 -> S1,S0 = 00..11) and wait TMS_MUX_SETTLE_US */
void Mux_SetAddress(uint8_t addr);

/* Read looped-back S0_FB/S1_FB pins and return 0..3 */
uint8_t Mux_ReadLoopback(void);

/* Run complete 4-state x 12-ADC scan into raw_ntc[seg][ntc] (0..7 = NTC_1..NTC_8).
 * Set check_loopback = false only during single-board bench bring-up;
 * MUST be true in vehicle firmware for T11.9.2 SCS compliance. */
MuxStatus_t Mux_ScanAll48(uint16_t raw_ntc[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT],
                          bool check_loopback);

#endif /* _MUX_H_ */