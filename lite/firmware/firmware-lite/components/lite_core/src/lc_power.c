#include "lc_power.h"

uint32_t lc_power_mv(uint16_t adc_raw, uint8_t bits, uint32_t vref_mv,
                     uint32_t r_top_k, uint32_t r_bot_k)
{
    uint32_t full = (bits >= 16) ? 65535u : ((1u << bits) - 1u);
    uint32_t v_adc;
    if (full == 0) return 0;
    v_adc = (uint32_t)(((uint64_t)adc_raw * vref_mv) / full);
    if (r_bot_k == 0) return 0;
    return (uint32_t)(((uint64_t)v_adc * (r_top_k + r_bot_k)) / r_bot_k);
}

uint8_t lc_power_pct(uint32_t mv)
{
    static const uint16_t MV[6]  = { 3300, 3500, 3700, 3900, 4100, 4200 };
    static const uint8_t  PCT[6] = { 0,    10,   40,   70,   95,   100  };
    int i;

    if (mv <= MV[0]) return 0;
    if (mv >= MV[5]) return 100;

    for (i = 0; i < 5; i++) {
        if (mv < MV[i + 1]) {
            uint32_t span_mv = MV[i + 1] - MV[i];
            uint32_t span_p  = PCT[i + 1] - PCT[i];
            return (uint8_t)(PCT[i] + (mv - MV[i]) * span_p / span_mv);
        }
    }
    return 100;
}

bool lc_power_apply(uint8_t *cur, uint8_t raw, uint8_t hyst)
{
    int d;
    if (!cur) return false;
    d = (int)raw - (int)(*cur);
    if (d < 0) d = -d;
    if (d < (int)hyst) return false;
    *cur = raw;
    return true;
}
