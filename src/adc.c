#include "adc.h"
#include "clock.h"
#include "ch32fun.h"

#define ADC_TIMEOUT_LOOPS 100000UL
#define ADC_SMP_55_5_CYCLES 5U /* 0b101 -> 55.5 cycles (Table 4-28: up to 50 kOhm) */

/* Fixed list matching Seg 0..5 (OUT_1, OUT_2) from tms_config.h */
static const uint8_t g_tms_adc_channels[TMS_NUM_ADC_CHANNELS] = {
    TMS_ADC_CH_SEG0_OUT1, TMS_ADC_CH_SEG0_OUT2,
    TMS_ADC_CH_SEG1_OUT1, TMS_ADC_CH_SEG1_OUT2,
    TMS_ADC_CH_SEG2_OUT1, TMS_ADC_CH_SEG2_OUT2,
    TMS_ADC_CH_SEG3_OUT1, TMS_ADC_CH_SEG3_OUT2,
    TMS_ADC_CH_SEG4_OUT1, TMS_ADC_CH_SEG4_OUT2,
    TMS_ADC_CH_SEG5_OUT1, TMS_ADC_CH_SEG5_OUT2};

static void ADC_ConfigPinAnalog(uint8_t ch)
{
    if (ch <= 7U) /* PA0..PA7 -> ADC_IN0..7 */
    {
        RCC->APB2PCENR |= (1U << 2);          /* IOPAEN */
        GPIOA->CFGLR &= ~(0xFU << (ch * 4U)); /* MODE=00, CNF=00 (Analog) */
    }
    else if (ch <= 9U) /* PB0..PB1 -> ADC_IN8..9 */
    {
        RCC->APB2PCENR |= (1U << 3); /* IOPBEN */
        GPIOB->CFGLR &= ~(0xFU << ((ch - 8U) * 4U));
    }
    else if (ch <= 15U) /* PC0..PC5 -> ADC_IN10..15 */
    {
        RCC->APB2PCENR |= (1U << 4); /* IOPCEN */
        GPIOC->CFGLR &= ~(0xFU << ((ch - 10U) * 4U));
    }
}

/**
 * @brief Sets the ADC sample time for a specific channel.
 *
 * @param ch        ADC channel number (0-17).
 * @param smp_code  Sample time selection code (3 bits   101 for 55.5 cycles).
 *
 * This function configures the sample time for the specified ADC channel
 * by updating the appropriate SAMPTR1 or SAMPTR2 register.
 */
static void ADC_SetSampleTime(uint8_t ch, uint8_t smp_code)
{
    uint32_t code = (uint32_t)(smp_code & 0x7U); /// 7 bcz 111 lets us write lower 3 bits only
    if (ch <= 9U)                                /// samptr2 is for 0 to 9th channel to write sample time code
    {
        uint32_t shift = (uint32_t)ch * 3U;
        ADC1->SAMPTR2 &= ~(0x7U << shift);
        ADC1->SAMPTR2 |= (code << shift);
    }
    else if (ch <= 17U) /// samptr1 is for 10 to 17th channel
    {
        uint32_t shift = (uint32_t)(ch - 10U) * 3U;
        ADC1->SAMPTR1 &= ~(0x7U << shift);
        ADC1->SAMPTR1 |= (code << shift);
    }
}

bool ADC_Init(void)
{
    uint32_t timeout;

    /* 1. Enable ADC1 clock on APB2 (ADCCLK = PCLK2 / 6 = 12 MHz set in Clock_Init) */
    RCC->APB2PCENR |= (1U << 9); /* ADC1EN = 1 */

    /* Reset ADC1 peripheral to guarantee clean register state */
    RCC->APB2PRSTR |= (1U << 9);
    RCC->APB2PRSTR &= ~(1U << 9);

    /* 2. Configure all 12 TMS pins as Analog Input and set 55.5-cycle sample time */
    for (uint8_t i = 0U; i < TMS_NUM_ADC_CHANNELS; i++)
    {
        uint8_t ch = g_tms_adc_channels[i];
        ADC_ConfigPinAnalog(ch);
        ADC_SetSampleTime(ch, ADC_SMP_55_5_CYCLES);
    }

    /* 3. CTLR1: SCAN = 0 (single-channel polling), BUFEN = 0 (must be 0 for calibration) */
    ADC1->CTLR1 = 0U;

    /* 4. CTLR2: Right-aligned (ALIGN=0), One-shot (CONT=0), SWSTART trigger (EXTSEL=111, EXTTRIG=1) */
    ADC1->CTLR2 = (0x7U << 17) | (1U << 20);

    /* 5. Regular sequence length L[3:0] = 0 -> 1 conversion per trigger */
    ADC1->RSQR1 &= ~(0xFU << 20);

    /* 6. Power on ADC1 and wait >= 1 us (t_STAB) */
    ADC1->CTLR2 |= (1U << 0); /* ADON = 1 */
    Clock_DelayUs(10U);

    /* 7. Reset calibration registers */
    ADC1->CTLR2 |= (1U << 3); /* RSTCAL = 1 */
    timeout = ADC_TIMEOUT_LOOPS;
    while (ADC1->CTLR2 & (1U << 3))
    {
        if (--timeout == 0U)
            return false;
    }

    /* 8. Run self-calibration */
    ADC1->CTLR2 |= (1U << 2); /* CAL = 1 */
    timeout = ADC_TIMEOUT_LOOPS;
    while (ADC1->CTLR2 & (1U << 2))
    {
        if (--timeout == 0U)
            return false;
    }

    return true;
}

bool ADC_ReadChannel(uint8_t channel, uint16_t *out_val)
{
    uint32_t sum = 0U;

    ADC1->RSQR3 = (uint32_t)(channel & 0x1FU); /* Select channel in SQ1 once */

    for (uint8_t s = 0U; s < TMS_ADC_SAMPLES_PER_CH; s++)
    {
        uint32_t timeout = ADC_TIMEOUT_LOOPS;
        ADC1->STATR = 0U;          /* Clear stale EOC/STRT flags */
        ADC1->CTLR2 |= (1U << 22); /* SWSTART = 1 */

        while (!(ADC1->STATR & (1U << 1))) /* Wait for EOC */
        {
            if (--timeout == 0U)
            {
                return false;
            };
        }
        sum += (uint32_t)(ADC1->RDATAR & 0x0FFFU);
    }

    *out_val = (uint16_t)((sum + (TMS_ADC_SAMPLES_PER_CH / 2U)) / TMS_ADC_SAMPLES_PER_CH);
    return true;
}

bool ADC_ReadAll12(uint16_t out_buf[TMS_NUM_ADC_CHANNELS])
{
    for (uint8_t i = 0U; i < TMS_NUM_ADC_CHANNELS; i++)
    {
        if (!ADC_ReadChannel(g_tms_adc_channels[i], &out_buf[i]))
        {
            return false;
        }
    }
    return true;
}