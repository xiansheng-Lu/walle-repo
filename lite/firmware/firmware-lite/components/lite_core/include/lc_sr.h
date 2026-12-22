#ifndef LC_SR_H
#define LC_SR_H

#include <stdbool.h>
#include <stdint.h>
#include "lc_cmd.h"

/* MultiNet 8 条词条的下标顺序（与训练词表一致，改顺序就改这里） */
#define LC_SR_WORD_COUNT 8

/* 唤醒后识别窗口与误唤醒策略 */
#define LC_SR_WIN_MS        3000      /* 常态窗口 3s */
#define LC_SR_WIN_WEAK_MS   8000      /* 断网/嘈杂时放宽到 8s */
#define LC_SR_MISFIRE_MAX   2         /* 30 分钟内最多 2 次误唤醒 */
#define LC_SR_MISFIRE_MS    (30u * 60u * 1000u)
#define LC_SR_LOCKOUT_MS    (5u * 60u * 1000u)

typedef struct {
    uint32_t misfire_t[LC_SR_MISFIRE_MAX];   /* 最近误唤醒时间戳 */
    int      n_misfire;
    uint32_t lock_until;
} lc_sr_t;

void lc_sr_init(lc_sr_t *sr);

/* 下标 → 指令；越界返回 -1 */
int lc_sr_map(int idx);

/* 窗口是否仍接受指令（唤醒后 win_ms 内） */
bool lc_sr_window_open(uint32_t now, uint32_t win_t0, uint32_t win_ms);

/* 记一次误唤醒；达到阈值后进入冷却，返回是否已锁定 */
bool lc_sr_note_misfire(lc_sr_t *sr, uint32_t now);

/* 当前是否处于冷却期 */
bool lc_sr_locked(const lc_sr_t *sr, uint32_t now);

#endif
