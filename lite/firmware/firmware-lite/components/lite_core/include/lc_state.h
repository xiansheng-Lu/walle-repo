#ifndef LC_STATE_H
#define LC_STATE_H

#include "lc_types.h"

typedef struct {
    lc_state_t state;
    uint32_t   t_enter;
    uint32_t   now;

    bool       net_ok;
    bool       charging;
    bool       table_ok;      /* IR 自检 */
    uint8_t    batt_pct;
    uint8_t    stall_cnt;
    uint8_t    edge_cnt;

    char       emotion[24];
    char       last_stt[96];

    uint32_t   n_wake, n_tts, n_reject, n_timeout;

    void (*on_action)(lc_action_t act, void *user);
    void (*on_enter)(lc_state_t from, lc_state_t to, void *user);
    void *user;
} lc_sm_t;

void        lc_sm_init(lc_sm_t *sm, uint32_t now_ms);
void        lc_sm_event(lc_sm_t *sm, lc_event_t ev, uint32_t now_ms);
void        lc_sm_tick(lc_sm_t *sm, uint32_t now_ms);
void        lc_sm_clear_fault(lc_sm_t *sm, uint32_t now_ms);

bool        lc_sm_motion_allowed(const lc_sm_t *sm);
bool        lc_sm_mic_allowed(const lc_sm_t *sm);

const char *lc_state_name(lc_state_t s);
const char *lc_event_name(lc_event_t e);

#endif
