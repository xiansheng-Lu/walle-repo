#ifndef LC_POWER_H
#define LC_POWER_H

#include <stdbool.h>
#include <stdint.h>

/* 分压采样 → 毫伏（r_top 接 VBAT，r_bot 接地） */
uint32_t lc_power_mv(uint16_t adc_raw, uint8_t bits, uint32_t vref_mv,
                     uint32_t r_top_k, uint32_t r_bot_k);

/* 3.30V=0% / 3.50=10 / 3.70=40 / 3.90=70 / 4.10=95 / 4.20=100，线性插值 */
uint8_t lc_power_pct(uint32_t mv);

/* 带回差的百分比更新：变化超过 hyst 才采纳 */
bool lc_power_apply(uint8_t *cur, uint8_t raw, uint8_t hyst);

#endif
