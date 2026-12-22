#ifndef LC_EDGE_H
#define LC_EDGE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    LC_EDGE_READY = 0,
    LC_EDGE_BACKOFF,
    LC_EDGE_LOCKOUT
} lc_edge_mode_t;

typedef struct {
    lc_edge_mode_t mode;
    uint32_t t_mode;     /* 进入当前模式的时刻 */
    uint8_t  cnt;        /* 连续悬空帧数 */
    bool     latched;
    bool     void_now;
    uint32_t n_trig;
} lc_edge_t;

void lc_edge_init(lc_edge_t *e);

/* 每 LC_IR_SAMPLE_MS 调一次。
 * brake_now   : 本帧判定为桌沿（调用方必须立即短路制动）
 * backoff_now : 处于后退段（调用方驱动 40mm/s 后退）
 * 返回 true 表示状态有变化（打点用） */
bool lc_edge_step(lc_edge_t *e, uint32_t now_ms, bool l_void, bool r_void,
                  bool *brake_now, bool *backoff_now);

bool lc_edge_forward_blocked(const lc_edge_t *e);
const char *lc_edge_mode_name(lc_edge_mode_t m);

#endif
