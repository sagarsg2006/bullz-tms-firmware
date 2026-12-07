#ifndef _TELEMETRY_H_
#define _TELEMETRY_H_

#include <stdint.h>
#include "tms_config.h"
#include "ntc.h"
#include "safety.h"

#define TELEMETRY_UART_BAUD 115200UL

/* Initialize USART1 (PA9 TX / PA10 RX at 115200 8N1).
 * Later: add CAN1_Init() inside this function. */
void Telemetry_Init(void);

/* Call periodically (e.g. every 50-100 ms) from main.c.
 * Streams one segment line per call (~4 ms) so the 10 ms scan loop never stalls.
 * Later: pack & send CAN frames here too. */
void Telemetry_Update(
    const NtcReading_t readings[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT],
    const SafetyState_t *safety);

/* Print a one-line boot/status message */
void Telemetry_PrintStr(const char *s);

#endif /* _TELEMETRY_H_ */