#include "telemetry.h"
#include "ch32fun.h"
#include <stdio.h>

static uint8_t g_tx_step = 0U; /* 0 = summary header, 1..6 = Seg 1..6 */

static void UART1_PutChar(char c)
{
    while (!(USART1->STATR & (1U << 7)))
        ; /* Wait TXE (bit 7) */
    USART1->DATAR = (uint16_t)(uint8_t)c;
}

void Telemetry_PrintStr(const char *s)
{
    while (*s)
    {
        UART1_PutChar(*s++);
    }
}

void Telemetry_Init(void)
{
    /* 1. Enable GPIOA (bit 2) and USART1 (bit 14) clocks on APB2 */
    RCC->APB2PCENR |= (1U << 2) | (1U << 14);

    /* 2. PA9 (TX): Alternate-Function Push-Pull 50 MHz (MODE=11, CNF=10 -> 0xB)
     *    PA10 (RX): Floating Input (MODE=00, CNF=01 -> 0x4) */
    GPIOA->CFGHR &= ~((0xFU << 4) | (0xFU << 8));
    GPIOA->CFGHR |= ((0xBU << 4) | (0x4U << 8));

    /* 3. Baud rate: PCLK2 (72 MHz) / 115200 = 625 (0x0271 -> DIV_M=39, DIV_F=1) */
    USART1->BRR = (uint16_t)((TMS_SYSCLK_HZ + (TELEMETRY_UART_BAUD / 2U)) / TELEMETRY_UART_BAUD);

    /* 4. Enable USART (UE = bit 13) and Transmitter (TE = bit 3) */
    USART1->CTLR1 = (1U << 13) | (1U << 3);

    /* TODO (later): CAN1_Init() on PB8/PB9 */
}

/* Format fixed-point tenths of degC without needing float printf support */
static void FormatTempTenths(char *buf, const NtcReading_t *r)
{
    if (r->status == NTC_STATUS_FAULT_OPEN)
    {
        snprintf(buf, 8, " OPEN");
        return;
    }
    if (r->status == NTC_STATUS_FAULT_SHORT)
    {
        snprintf(buf, 8, " SHRT");
        return;
    }
    if (r->status == NTC_STATUS_FAULT_RANGE_LOW)
    {
        snprintf(buf, 8, " LOW!");
        return;
    }

    int32_t tenths = (int32_t)(r->temp_c * 10.0f);
    int32_t whole = tenths / 10;
    int32_t frac = tenths % 10;
    if (frac < 0)
        frac = -frac;
    snprintf(buf, 8, "%3ld.%1ld", (long)whole, (long)frac);
}

void Telemetry_Update(
    const NtcReading_t readings[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT],
    const SafetyState_t *safety)
{
    char line[96];

    if (g_tx_step == 0U)
    {
        int32_t max_t10 = (int32_t)(safety->max_temp_c * 10.0f);
        int32_t whole = max_t10 / 10;
        int32_t frac = max_t10 % 10;
        if (frac < 0)
            frac = -frac;

        snprintf(line, sizeof(line),
                 "\r\n[TMS] OK=%u FLG=0x%02X MAX=%ld.%1ldC(S%uN%u)\r\n",
                 safety->tms_ok ? 1U : 0U,
                 (unsigned)safety->fault_flags,
                 (long)whole, (long)frac,
                 (unsigned)(safety->max_temp_seg + 1U),
                 (unsigned)(safety->max_temp_ntc + 1U));
        Telemetry_PrintStr(line);
    }
    else
    {
        uint8_t seg = (uint8_t)(g_tx_step - 1U);
        char t[TMS_NTCS_PER_SEGMENT][8];
        for (uint8_t i = 0U; i < TMS_NTCS_PER_SEGMENT; i++)
        {
            FormatTempTenths(t[i], &readings[seg][i]);
        }

        snprintf(line, sizeof(line),
                 "S%u:%s %s %s %s %s %s %s %s\r\n",
                 (unsigned)(seg + 1U),
                 t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7]);
        Telemetry_PrintStr(line);
    }

    g_tx_step++;
    if (g_tx_step > TMS_NUM_SEGMENTS)
    {
        g_tx_step = 0U;
    }

    /* TODO (later): Telemetry_SendCan(readings, safety); */
}