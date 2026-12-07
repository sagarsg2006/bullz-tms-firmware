#include "ch32fun.h"
#include "tms_config.h"
#include "clock.h"
#include "adc.h"
#include "mux.h"
#include "ntc.h"
#include "safety.h"
#include "telemetry.h"

/* Set to false ONLY during single-board bench bring-up without Segment 6 loopback wired.
 * MUST be true in the car for Formula Bharat T11.9.2 SCS compliance. */
#define TMS_ENABLE_LOOPBACK_CHECK true

static uint16_t g_raw_ntc[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT];
static NtcReading_t g_readings[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT];

int main(void)
{
    /* 1. Put TMS_OK LOW (safe state) before touching anything else */
    Safety_Init();

    /* 2. Bring up 72 MHz HSE clock (12 MHz ADCCLK) and 72 MHz SysTick */
    if (!Clock_Init())
    {
        /* Crystal failed to lock — stay in safe state (TMS_OK = LOW) */
        while (1)
            ;
    }

    /* 3. Bring up telemetry, ADC1 (with self-calibration), and Mux GPIOs */
    Telemetry_Init();
    Telemetry_PrintStr("\r\n=== BZR TMS Booting ===\r\n");

    if (!ADC_Init())
    {
        Telemetry_PrintStr("[ERR] ADC1 calibration failed! Staying safe.\r\n");
        while (1)
            ;
    }

    Mux_Init();

    /* 4. Start 250 ms Independent Watchdog now that boot init succeeded */
    Safety_WatchdogStart();
    Telemetry_PrintStr("[OK] Init complete. Starting scan loop.\r\n");

    uint32_t last_scan_ms = Clock_Millis();
    uint8_t led_div = 0U;

    while (1)
    {
        uint32_t now_ms = Clock_Millis();
        if ((now_ms - last_scan_ms) >= TMS_SCAN_PERIOD_MS)
        {
            last_scan_ms = now_ms;

            /* 1. Scan all 4 mux states x 12 ADC channels = 48 NTCs */
            MuxStatus_t mux_status = Mux_ScanAll48(g_raw_ntc, TMS_ENABLE_LOOPBACK_CHECK);

            /* 2. Convert 48 raw ADC codes -> R_NTC (minus R_ON) -> degC + fault flags */
            if (mux_status == MUX_OK)
            {
                NTC_ConvertAll48(g_raw_ntc, g_readings);
            }

            /* 3. Update 950 ms over-temp & 200 ms fault timers, drive TMS_OK */
            Safety_Evaluate(mux_status, g_readings);

            /* 4. Stream one UART telemetry line (~4.3 ms) */
            Telemetry_Update(g_readings, Safety_GetState());

            /* 5. Heartbeat LED (~2 Hz at 50 ms scan) + feed IWDG */
            if (++led_div >= 5U)
            {
                led_div = 0U;
                Safety_ToggleLed();
            }
            Safety_WatchdogFeed();
        }
    }
}