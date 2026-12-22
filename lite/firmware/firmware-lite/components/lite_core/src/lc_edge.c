#include "lc_edge.h"
#include "lc_config.h"
#include <string.h>

static const char *M_NAME[3] = { "READY", "BACKOFF", "LOCKOUT" };

const char *lc_edge_mode_name(lc_edge_mode_t m)
{
    return (m <= LC_EDGE_LOCKOUT) ? M_NAME[m] : "?";
}

void lc_edge_init(lc_edge_t *e)
{
    memset(e, 0, sizeof(*e));
    e->mode = LC_EDGE_READY;
}

static void set_mode(lc_edge_t *e, lc_edge_mode_t m, uint32_t now)
{
    e->mode = m;
    e->t_mode = now;
}

bool lc_edge_step(lc_edge_t *e, uint32_t now_ms, bool l_void, bool r_void,
                  bool *brake_now, bool *backoff_now)
{
    bool changed = false;
    uint32_t dt;
    bool v = l_void || r_void;

    *brake_now = false;
    *backoff_now = false;
    e->void_now = v;

    /* 去抖：连续 2 帧才认 */
    if (v) { if (e->cnt < 255) e->cnt++; }
    else   { e->cnt = 0; e->latched = false; }

    dt = now_ms - e->t_mode;

    switch (e->mode) {
    case LC_EDGE_READY:
        if (e->cnt >= LC_IR_DEBOUNCE_FRAMES) {
            e->latched = true;
            e->n_trig++;
            *brake_now = true;
            set_mode(e, LC_EDGE_BACKOFF, now_ms);
            changed = true;
        }
        break;

    case LC_EDGE_BACKOFF:
        *backoff_now = true;
        if (dt >= LC_EDGE_BACKOFF_MS) {
            set_mode(e, LC_EDGE_LOCKOUT, now_ms);
            changed = true;
        }
        break;

    case LC_EDGE_LOCKOUT:
        if (dt >= LC_EDGE_LOCKOUT_MS) {
            if (!e->latched) {           /* 传感器已恢复才回到 READY */
                set_mode(e, LC_EDGE_READY, now_ms);
                e->cnt = 0;
                changed = true;
            }
        }
        break;

    default:
        break;
    }
    return changed;
}

bool lc_edge_forward_blocked(const lc_edge_t *e)
{
    return e->mode != LC_EDGE_READY || e->latched;
}
