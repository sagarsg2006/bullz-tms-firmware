#include "safety.h"
#include "clock.h"
#include "ch32fun.h"

/* IWDG keys & ~250 ms timeout: LSI (~40 kHz) / 16 = 2.5 kHz -> 625 ticks = 250 ms */
#define IWDG_KEY_UNLOCK 0x5555U
#define IWDG_KEY_FEED 0xAAAAU
#define IWDG_KEY_ENABLE 0xCCCCU
#define IWDG_PRESCALER_16 0x02U /* PR[2:0] = 010 -> /16 */
#define IWDG_RELOAD_250MS 624U  /* (624 + 1) * 0.4 ms = 250 ms */

static uint16_t g_overtemp_ticks[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT];
static uint16_t g_sensor_fault_ticks[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT];
static uint16_t g_sys_fault_ticks = 0U;

static SafetyState_t g_state = {
    .tms_ok = false,
    .fault_flags = SAFETY_FAULT_NONE,
    .fault_seg = 0U,
    .fault_ntc = 0U,
    .max_temp_c = -100.0f,
    .max_temp_seg = 0U,
    .max_temp_ntc = 0U};

static void GPIO_EnablePort(GPIO_TypeDef *port)
{
    if (port == GPIOA)
        RCC->APB2PCENR |= (1U << 2);
    else if (port == GPIOB)
        RCC->APB2PCENR |= (1U << 3);
    else if (port == GPIOC)
        RCC->APB2PCENR |= (1U << 4);
    else if (port == GPIOD)
        RCC->APB2PCENR |= (1U << 5);
}

static void GPIO_ConfigOutputPP(GPIO_TypeDef *port, uint8_t pin)
{
    GPIO_EnablePort(port);
    if (pin < 8U)
    {
        uint32_t shift = (uint32_t)pin * 4U;
        port->CFGLR = (port->CFGLR & ~(0xFU << shift)) | (0x1U << shift); /* PP 10 MHz */
    }
    else
    {
        uint32_t shift = (uint32_t)(pin - 8U) * 4U;
        port->CFGHR = (port->CFGHR & ~(0xFU << shift)) | (0x1U << shift);
    }
}

static void Safety_DriveOkPin(bool ok)
{
    if (ok)
        TMS_OK_PORT->BSHR = (1U << TMS_OK_PIN); /* HIGH = OK */
    else
        TMS_OK_PORT->BCR = (1U << TMS_OK_PIN); /* LOW  = FAULT / OPEN SDC */
}

static void Safety_LatchFault(uint8_t flag, uint8_t seg, uint8_t ntc)
{
    if (g_state.fault_flags == SAFETY_FAULT_NONE)
    {
        g_state.fault_seg = seg;
        g_state.fault_ntc = ntc;
    }
    g_state.fault_flags |= flag;
    g_state.tms_ok = false;
    Safety_DriveOkPin(false);
}

void Safety_Init(void)
{
    /* Configure TMS_OK and immediately force LOW (fail-safe until first healthy scan) */
    GPIO_ConfigOutputPP(TMS_OK_PORT, TMS_OK_PIN);
    Safety_DriveOkPin(false);

    /* Configure bring-up LED */
    GPIO_ConfigOutputPP(TMS_LED_PORT, TMS_LED_PIN);
    TMS_LED_PORT->BCR = (1U << TMS_LED_PIN);

    /* Clear all persistence counters */
    for (uint8_t seg = 0U; seg < TMS_NUM_SEGMENTS; seg++)
    {
        for (uint8_t ntc = 0U; ntc < TMS_NTCS_PER_SEGMENT; ntc++)
        {
            g_overtemp_ticks[seg][ntc] = 0U;
            g_sensor_fault_ticks[seg][ntc] = 0U;
        }
    }
    g_sys_fault_ticks = 0U;
    g_state.tms_ok = false;
    g_state.fault_flags = SAFETY_FAULT_NONE;
}

void Safety_WatchdogStart(void)
{
    IWDG->CTLR = IWDG_KEY_UNLOCK;
    while (IWDG->STATR & (1U << 0))
        ; /* Wait PVU == 0 */
    IWDG->PSCR = IWDG_PRESCALER_16;

    IWDG->CTLR = IWDG_KEY_UNLOCK;
    while (IWDG->STATR & (1U << 1))
        ; /* Wait RVU == 0 */
    IWDG->RLDR = IWDG_RELOAD_250MS;

    IWDG->CTLR = IWDG_KEY_FEED;
    IWDG->CTLR = IWDG_KEY_ENABLE;
}

void Safety_WatchdogFeed(void)
{
    IWDG->CTLR = IWDG_KEY_FEED;
}

void Safety_Evaluate(
    MuxStatus_t mux_status,
    const NtcReading_t readings[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT])
{
    /* 1. Clock Security System check */
    if (Clock_HasHseFailed())
    {
        Safety_LatchFault(SAFETY_FAULT_CLOCK_HSE, 0U, 0U);
        return;
    }

    /* 2. Mux loopback / ADC timeout check (debounced over TMS_FAULT_TICKS) */
    if (mux_status != MUX_OK)
    {
        if (++g_sys_fault_ticks >= TMS_FAULT_TICKS)
        {
            uint8_t flag = (mux_status == MUX_ERR_LOOPBACK)
                               ? SAFETY_FAULT_MUX_LOOPBACK
                               : SAFETY_FAULT_ADC_TIMEOUT;
            Safety_LatchFault(flag, 0U, 0U);
        }
        return;
    }
    g_sys_fault_ticks = 0U;

    /* 3. Evaluate all 48 NTCs for sensor faults and >= TMS_TEMP_MAX_C persistence */
    float max_t = -100.0f;
    uint8_t max_seg = 0U;
    uint8_t max_ntc = 0U;

    for (uint8_t seg = 0U; seg < TMS_NUM_SEGMENTS; seg++)
    {
        for (uint8_t ntc = 0U; ntc < TMS_NTCS_PER_SEGMENT; ntc++)
        {
            const NtcReading_t *r = &readings[seg][ntc];

            if (r->status != NTC_STATUS_OK)
            {
                /* Sensor open/short/range fault */
                if (++g_sensor_fault_ticks[seg][ntc] >= TMS_FAULT_TICKS)
                {
                    uint8_t flag = SAFETY_FAULT_NTC_RANGE;
                    if (r->status == NTC_STATUS_FAULT_OPEN)
                        flag = SAFETY_FAULT_NTC_OPEN;
                    else if (r->status == NTC_STATUS_FAULT_SHORT)
                        flag = SAFETY_FAULT_NTC_SHORT;
                    Safety_LatchFault(flag, seg, ntc);
                }
            }
            else
            {
                g_sensor_fault_ticks[seg][ntc] = 0U;

                if (r->temp_c > max_t)
                {
                    max_t = r->temp_c;
                    max_seg = seg;
                    max_ntc = ntc;
                }

                /* Over-temperature persistence timer (EV5.8.9: > 1 s -> trip at 950 ms) */
                if (r->temp_c >= TMS_TEMP_MAX_C)
                {
                    if (++g_overtemp_ticks[seg][ntc] >= TMS_OVERTEMP_TICKS)
                    {
                        Safety_LatchFault(SAFETY_FAULT_OVERTEMP, seg, ntc);
                    }
                }
                else
                {
                    g_overtemp_ticks[seg][ntc] = 0U;
                }
            }
        }
    }

    g_state.max_temp_c = max_t;
    g_state.max_temp_seg = max_seg;
    g_state.max_temp_ntc = max_ntc;

    /* 4. Drive TMS_OK HIGH only if no fault has been latched */
    if (g_state.fault_flags == SAFETY_FAULT_NONE)
    {
        g_state.tms_ok = true;
        Safety_DriveOkPin(true);
    }
    else
    {
        g_state.tms_ok = false;
        Safety_DriveOkPin(false);
    }
}

const SafetyState_t *Safety_GetState(void)
{
    return &g_state;
}

void Safety_ToggleLed(void)
{
    TMS_LED_PORT->OUTDR ^= (1U << TMS_LED_PIN);
}