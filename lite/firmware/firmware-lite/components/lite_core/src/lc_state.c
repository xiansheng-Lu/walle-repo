#include "lc_state.h"
#include "lc_config.h"
#include <string.h>

static const char *S_NAME[LC_STATE_MAX] = {
    "BOOT", "SELFTEST", "IDLE", "WAKING", "LISTEN", "THINK", "SPEAK",
    "FOLLOW", "LOCAL", "SLEEP", "FAULT_STALL", "FAULT_LOWBATT", "FAULT_TABLE"
};

const char *lc_state_name(lc_state_t s)
{
    return (s < LC_STATE_MAX) ? S_NAME[s] : "?";
}

static const char *E_NAME[LC_EV_MAX] = {
    "NONE", "SELFTEST_OK", "SELFTEST_FAIL", "WAKE", "VAD_END", "STT", "LLM",
    "TTS_START", "TTS_END", "EDGE", "STALL", "OVERCURRENT", "5VSAG",
    "LOWBATT", "KEY_SHORT", "KEY_LONG", "NET_OK", "NET_LOST",
    "CMD_SLEEP", "CMD_WAKE"
};

const char *lc_event_name(lc_event_t e)
{
    return (e < LC_EV_MAX) ? E_NAME[e] : "?";
}

static void act(lc_sm_t *sm, lc_action_t a)
{
    if (sm->on_action) sm->on_action(a, sm->user);
}

static void go(lc_sm_t *sm, lc_state_t to, uint32_t now)
{
    lc_state_t from = sm->state;
    if (from == to) return;
    sm->state = to;
    sm->t_enter = now;
    if (sm->on_enter) sm->on_enter(from, to, sm->user);

    switch (to) {
    case LC_IDLE:      act(sm, LC_ACT_STOP_ALL); act(sm, LC_ACT_MIC_ON); act(sm, LC_ACT_EYE_BREATH); break;
    case LC_WAKING:    act(sm, LC_ACT_HEAD_UP);  act(sm, LC_ACT_PLACEHOLDER); break;
    case LC_LISTEN:    act(sm, LC_ACT_MIC_ON);   break;
    case LC_SPEAK:     act(sm, LC_ACT_MIC_OFF);  break;
    case LC_FOLLOW:    act(sm, LC_ACT_HEAD_MID); act(sm, LC_ACT_MIC_ON); break;
    case LC_LOCAL:     act(sm, LC_ACT_STOP_ALL); act(sm, LC_ACT_MIC_ON); act(sm, LC_ACT_LED_LOCAL); break;
    case LC_SLEEP:     act(sm, LC_ACT_EYE_OFF);  act(sm, LC_ACT_MIC_ON); break;
    case LC_FAULT_STALL:
    case LC_FAULT_LOWBATT:
    case LC_FAULT_TABLE: act(sm, LC_ACT_STOP_ALL); act(sm, LC_ACT_LED_FAULT); break;
    case LC_SELFTEST:  act(sm, LC_ACT_STOP_ALL); break;
    default: break;
    }
}

static bool is_fault(lc_state_t s)
{
    return s == LC_FAULT_STALL || s == LC_FAULT_LOWBATT || s == LC_FAULT_TABLE;
}

void lc_sm_init(lc_sm_t *sm, uint32_t now_ms)
{
    memset(sm, 0, sizeof(*sm));
    sm->state = LC_BOOT;
    sm->t_enter = now_ms;
    sm->now = now_ms;
    sm->net_ok = false;
    sm->table_ok = false;
    sm->batt_pct = 100;
}

void lc_sm_event(lc_sm_t *sm, lc_event_t ev, uint32_t now_ms)
{
    sm->now = now_ms;

    switch (ev) {
    case LC_EV_SELFTEST_OK:
        if (sm->state == LC_BOOT || sm->state == LC_SELFTEST || is_fault(sm->state))
            go(sm, sm->net_ok ? LC_IDLE : LC_LOCAL, now_ms);
        break;

    case LC_EV_SELFTEST_FAIL:
        go(sm, LC_FAULT_TABLE, now_ms);
        break;

    case LC_EV_WAKE:
        if (sm->state == LC_IDLE || sm->state == LC_SLEEP ||
            sm->state == LC_LOCAL || sm->state == LC_FOLLOW) {
            sm->n_wake++;
            go(sm, LC_WAKING, now_ms);
        }
        break;

    case LC_EV_VAD_END:
        if (sm->state == LC_LISTEN) go(sm, LC_THINK, now_ms);
        break;

    case LC_EV_STT:      /* 只记录，不迁移 */
        break;

    case LC_EV_LLM:      /* emotion 已在 proto 层解析后写入 sm */
        break;

    case LC_EV_TTS_START:
        if (sm->state == LC_THINK || sm->state == LC_LISTEN || sm->state == LC_WAKING) {
            sm->n_tts++;
            go(sm, LC_SPEAK, now_ms);
        }
        break;

    case LC_EV_TTS_END:
        if (sm->state == LC_SPEAK) go(sm, LC_FOLLOW, now_ms);
        break;

    case LC_EV_EDGE:
        sm->edge_cnt++;
        act(sm, LC_ACT_EYE_FLASH3);
        break;

    case LC_EV_STALL:
    case LC_EV_OVERCURRENT:
        if (sm->stall_cnt < 255) sm->stall_cnt++;
        if (sm->stall_cnt >= 3) go(sm, LC_FAULT_STALL, now_ms);
        break;

    case LC_EV_5VSAG:
        break;

    case LC_EV_LOWBATT:
        if (sm->batt_pct < LC_BATT_CRIT_PCT) go(sm, LC_FAULT_LOWBATT, now_ms);
        break;

    case LC_EV_KEY_SHORT:
        if (sm->state == LC_SPEAK || sm->state == LC_LISTEN || sm->state == LC_THINK)
            go(sm, LC_IDLE, now_ms);
        break;

    case LC_EV_KEY_LONG:
        if (!is_fault(sm->state)) go(sm, LC_IDLE, now_ms);
        break;

    case LC_EV_NET_LOST:
        if (!is_fault(sm->state) && sm->state != LC_LOCAL) {
            sm->net_ok = false;
            go(sm, LC_LOCAL, now_ms);
        }
        break;

    case LC_EV_NET_OK:
        sm->net_ok = true;
        if (sm->state == LC_LOCAL) go(sm, LC_IDLE, now_ms);
        break;

    case LC_EV_CMD_SLEEP:
        if (sm->state == LC_IDLE || sm->state == LC_LOCAL || sm->state == LC_FOLLOW)
            go(sm, LC_SLEEP, now_ms);
        break;

    case LC_EV_CMD_WAKE:
        if (sm->state == LC_SLEEP) go(sm, LC_WAKING, now_ms);
        break;

    default:
        break;
    }
}

void lc_sm_tick(lc_sm_t *sm, uint32_t now_ms)
{
    uint32_t dt;
    sm->now = now_ms;
    dt = now_ms - sm->t_enter;

    switch (sm->state) {
    case LC_BOOT:
        if (dt >= LC_BOOT_MS) go(sm, LC_SELFTEST, now_ms);
        break;

    case LC_SELFTEST:
        if (dt >= LC_SELFTEST_MS) {
            if (sm->table_ok) go(sm, sm->net_ok ? LC_IDLE : LC_LOCAL, now_ms);
            else go(sm, LC_FAULT_TABLE, now_ms);
        }
        break;

    case LC_WAKING:
        if (dt >= LC_HEAD_UP_MS) go(sm, LC_LISTEN, now_ms);
        break;

    case LC_LISTEN:
        if (dt >= LC_LISTEN_NO_SPEECH_MS) {
            sm->n_timeout++;
            act(sm, LC_ACT_FAIL_BEEP);
            go(sm, LC_IDLE, now_ms);
        }
        break;

    case LC_THINK:
        if (dt >= LC_THINK_TIMEOUT_MS) {
            sm->n_timeout++;
            act(sm, LC_ACT_FAIL_BEEP);
            go(sm, LC_IDLE, now_ms);
        }
        break;

    case LC_FOLLOW:
        if (dt >= LC_FOLLOW_MS) go(sm, LC_IDLE, now_ms);
        break;

    case LC_FAULT_STALL:
    case LC_FAULT_LOWBATT:
        if (dt >= LC_FAULT_COOLDOWN_MS) {
            /* 只解除堵转；低电要充电后才解除 */
            if (sm->state == LC_FAULT_STALL) { sm->stall_cnt = 0; go(sm, LC_IDLE, now_ms); }
        }
        break;

    default:
        break;
    }
}

void lc_sm_clear_fault(lc_sm_t *sm, uint32_t now_ms)
{
    sm->stall_cnt = 0;
    if (is_fault(sm->state)) go(sm, sm->net_ok ? LC_IDLE : LC_LOCAL, now_ms);
}

bool lc_sm_motion_allowed(const lc_sm_t *sm)
{
    switch (sm->state) {
    case LC_IDLE:
    case LC_LOCAL:
    case LC_FOLLOW:
        return sm->batt_pct >= LC_BATT_CRIT_PCT && !sm->charging && sm->table_ok;
    default:
        return false;
    }
}

bool lc_sm_mic_allowed(const lc_sm_t *sm)
{
    /* 半双工：播放时关麦 */
    return sm->state != LC_SPEAK;
}
