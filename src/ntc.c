#include "ntc.h"

#define KELVIN_OFFSET_C 273.15f
#define NTC_MIN_VALID_OHM 10.0f /* Below this after R_ON subtraction = shorted */

/* Bare-metal ln(x) for x > 0 (accurate to ~3e-8, avoids libm/__errno) */
static float ntc_logf(float x)
{
    union
    {
        float f;
        uint32_t u;
    } v = {.f = x};

    int32_t exp = (int32_t)((v.u >> 23) & 0xFFU) - 127;
    v.u = (v.u & 0x007FFFFFU) | 0x3F800000U; /* Mantissa m in [1.0, 2.0) */

    float m = v.f;
    if (m > 1.41421356f) /* Fold into [0.707, 1.414] */
    {
        m *= 0.5f;
        exp += 1;
    }

    float t = (m - 1.0f) / (m + 1.0f);
    float t2 = t * t;
    float ln_m = 2.0f * t * (1.0f + t2 * (0.33333333f + t2 * (0.2f + t2 * 0.14285714f)));

    return ln_m + ((float)exp * 0.69314718f);
}

NtcReading_t NTC_Convert(uint16_t raw_adc)
{
    NtcReading_t res = {
        .raw_adc = raw_adc,
        .resistance_ohm = 0.0f,
        .temp_c = 0.0f,
        .status = NTC_STATUS_OK};

    /* 1. Hardware rail fault checks (T11.9.2: short to GND / open / short to VCC) */
    if (raw_adc <= TMS_ADC_SHORT_LIMIT)
    {
        res.status = NTC_STATUS_FAULT_SHORT;
        return res;
    }
    if (raw_adc >= TMS_ADC_OPEN_LIMIT)
    {
        res.status = NTC_STATUS_FAULT_OPEN;
        return res;
    }

    /* 2. Ratiometric divider math (independent of supply voltage drift):
     *    VCC -> R_PULLUP -> ADC -> NMUX (R_ON) -> R_NTC -> GND
     *    R_bottom = R_NTC + R_ON = R_PULLUP * (adc / (4095 - adc)) */
    float denom = (float)(TMS_ADC_MAX_COUNTS - raw_adc);
    float r_bottom = TMS_R_PULLUP_OHM * ((float)raw_adc / denom);
    float r_ntc = r_bottom - TMS_R_MUX_ON_OHM;

    if (r_ntc < NTC_MIN_VALID_OHM)
    {
        res.status = NTC_STATUS_FAULT_SHORT;
        return res;
    }
    res.resistance_ohm = r_ntc;

    /* 3. B-parameter equation:
     *    1/T = 1/T25 + (1/B) * ln(R_NTC / R25) */
    float inv_t = (1.0f / TMS_NTC_T25_K) + (ntc_logf(r_ntc / TMS_NTC_R25_OHM) / TMS_NTC_BETA_K);
    float temp_c = (1.0f / inv_t) - KELVIN_OFFSET_C;
    res.temp_c = temp_c;

    /* 4. Plausibility check (T11.9.2c) */
    if (temp_c < TMS_TEMP_MIN_C)
    {
        res.status = NTC_STATUS_FAULT_RANGE_LOW;
    }

    return res;
}

void NTC_ConvertAll48(
    const uint16_t raw_ntc[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT],
    NtcReading_t out_readings[TMS_NUM_SEGMENTS][TMS_NTCS_PER_SEGMENT])
{
    for (uint8_t seg = 0U; seg < TMS_NUM_SEGMENTS; seg++)
    {
        for (uint8_t ntc = 0U; ntc < TMS_NTCS_PER_SEGMENT; ntc++)
        {
            out_readings[seg][ntc] = NTC_Convert(raw_ntc[seg][ntc]);
        }
    }
}