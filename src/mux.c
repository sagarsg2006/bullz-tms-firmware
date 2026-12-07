#include "mux.h"
#include "adc.h"
#include "clock.h"
#include "ch32fun.h"

/* Schematic mapping (image_dbf718.png): addr 0..3 -> 0-based NTC index (0..7 = NTC_1..NTC_8) */
static const uint8_t g_out1_map[TMS_MUX_STATES] = TMS_MUX_OUT1_MAP;
static const uint8_t g_out2_map[TMS_MUX_STATES] = TMS_MUX_OUT2_MAP;

static void GPIO_EnablePortClock(GPIO_TypeDef *port)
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

static void GPIO_ConfigPin(GPIO_TypeDef *port, uint8_t pin, uint8_t mode_cnf)
{
    GPIO_EnablePortClock(port);
    if (pin < 8U)
    {
        uint32_t shift = (uint32_t)pin * 4U;
        port->CFGLR = (port->CFGLR & ~(0xFU << shift)) | ((uint32_t)(mode_cnf & 0xFU) << shift);
    }
    else
    {
        uint32_t shift = (uint32_t)(pin - 8U) * 4U;
        port->CFGHR = (port->CFGHR & ~(0xFU << shift)) | ((uint32_t)(mode_cnf & 0xFU) << shift);
    }
}

void Mux_Init(void)
{
    /* S0, S1: General-purpose Push-Pull Output, 10 MHz (MODE=01, CNF=00 -> 0x1) */
    GPIO_ConfigPin(TMS_MUX_S0_PORT, TMS_MUX_S0_PIN, 0x1U);
    GPIO_ConfigPin(TMS_MUX_S1_PORT, TMS_MUX_S1_PIN, 0x1U);

    /* S0_FB, S1_FB: Input with Pull-Down (MODE=00, CNF=10 -> 0x8, ODR bit = 0)
     * Pull-down ensures an open-circuit wire reads 0 instead of floating. */
    GPIO_ConfigPin(TMS_MUX_FB_S0_PORT, TMS_MUX_FB_S0_PIN, 0x8U);
    GPIO_ConfigPin(TMS_MUX_FB_S1_PORT, TMS_MUX_FB_S1_PIN, 0x8U);
    TMS_MUX_FB_S0_PORT->BCR = (1U << TMS_MUX_FB_S0_PIN);
    TMS_MUX_FB_S1_PORT->BCR = (1U << TMS_MUX_FB_S1_PIN);

    /* Start at address 00 */
    Mux_SetAddress(0U);
}

void Mux_SetAddress(uint8_t addr)
{
    if (addr & 0x01U)
        TMS_MUX_S0_PORT->BSHR = (1U << TMS_MUX_S0_PIN);
    else
        TMS_MUX_S0_PORT->BCR = (1U << TMS_MUX_S0_PIN);

    if (addr & 0x02U)
        TMS_MUX_S1_PORT->BSHR = (1U << TMS_MUX_S1_PIN);
    else
        TMS_MUX_S1_PORT->BCR = (1U << TMS_MUX_S1_PIN);

    /* Wait for NMUX1309A-Q100 transition + harness RC settling */
    Clock_DelayUs(TMS_MUX_SETTLE_US);
}

uint8_t Mux_ReadLoopback(void)
{
    uint8_t s0 = (TMS_MUX_FB_S0_PORT->INDR & (1U << TMS_MUX_FB_S0_PIN)) ? 1U : 0U;
    uint8_t s1 = (TMS_MUX_FB_S1_PORT->INDR & (1U << TMS_MUX_FB_S1_PIN)) ? 1U : 0U;
    return (uint8_t)((s1 << 1) | s0);
}

MuxStatus_t Mux_ScanAll48(uint16_t raw_ntc[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT],
                          bool check_loopback)
{
    uint16_t adc_buf[TMS_NUM_ADC_CHANNELS];

    for (uint8_t addr = 0U; addr < TMS_MUX_STATES; addr++)
    {
        Mux_SetAddress(addr);

        if (check_loopback && (Mux_ReadLoopback() != addr))
        {
            return MUX_ERR_LOOPBACK;
        }

        if (!ADC_ReadAll12(adc_buf))
        {
            return MUX_ERR_ADC_TIMEOUT;
        }

        /* Map the 12 ADC readings into [segment 0..5][NTC 0..7] */
        uint8_t idx_out1 = g_out1_map[addr];
        uint8_t idx_out2 = g_out2_map[addr];

        for (uint8_t seg = 0U; seg < TMS_NUM_SEGMENTS; seg++)
        {
            raw_ntc[seg][idx_out1] = adc_buf[seg * 2U];
            raw_ntc[seg][idx_out2] = adc_buf[seg * 2U + 1U];
        }
    }

    return MUX_OK;
}