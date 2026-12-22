#include "lc_sr.h"
#include <string.h>

void lc_sr_init(lc_sr_t *sr)
{
    memset(sr, 0, sizeof(*sr));
}

int lc_sr_map(int idx)
{
    /* 词表顺序（与 esp-sr MultiNet 训练词条一一对应，改词表就改这里）：
     * 0 瓦力过来  1 停下    2 转一圈  3 抬头
     * 4 低头      5 看着我  6 去睡觉  7 起床 */
    switch (idx) {
    case 0: return LC_CMD_COME;
    case 1: return LC_CMD_STOP;
    case 2: return LC_CMD_SPIN;
    case 3: return LC_CMD_HEAD_UP;
    case 4: return LC_CMD_HEAD_DOWN;
    case 5: return LC_CMD_LOOK_AT_ME;
    case 6: return LC_CMD_SLEEP;
    case 7: return LC_CMD_WAKE;
    default: return -1;
    }
}

bool lc_sr_window_open(uint32_t now, uint32_t win_t0, uint32_t win_ms)
{
    return (uint32_t)(now - win_t0) <= win_ms;
}

bool lc_sr_note_misfire(lc_sr_t *sr, uint32_t now)
{
    int i, kept = 0;

    if (lc_sr_locked(sr, now)) return true;

    /* 只保留 30 分钟内的记录 */
    for (i = 0; i < sr->n_misfire; i++) {
        if ((uint32_t)(now - sr->misfire_t[i]) <= LC_SR_MISFIRE_MS) {
            sr->misfire_t[kept++] = sr->misfire_t[i];
        }
    }
    sr->n_misfire = kept;

    if (sr->n_misfire + 1 < LC_SR_MISFIRE_MAX) {
        sr->misfire_t[sr->n_misfire++] = now;
        return false;
    }

    /* 已达阈值：进入冷却，清空计数 */
    sr->lock_until = now + LC_SR_LOCKOUT_MS;
    sr->n_misfire = 0;
    return true;
}

bool lc_sr_locked(const lc_sr_t *sr, uint32_t now)
{
    return (int32_t)(sr->lock_until - now) > 0;
}
