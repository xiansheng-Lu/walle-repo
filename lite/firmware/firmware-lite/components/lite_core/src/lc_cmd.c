#include "lc_cmd.h"
#include "lc_config.h"

/* 8 条本地指令（firmware-design §4.2）。词条用完整短句，避免单字误识别。 */
static const lc_cmd_def_t CMD_TAB[LC_CMD_MAX] = {
    [LC_CMD_COME] = {
        "瓦力过来", true, true,
        { {LC_STEP_HEAD_UP, 0, 600}, {LC_STEP_FORWARD, 200, 3000}, {LC_STEP_EYE_MAX, 0, 0} }
    },
    [LC_CMD_SPIN] = {
        "转一圈", true, true,
        { {LC_STEP_HEAD_UP, 0, 400}, {LC_STEP_SPIN, 360, 8000}, {LC_STEP_EYE_MAX, 0, 0} }
    },
    [LC_CMD_STOP] = {
        "停下", false, true,
        { {LC_STEP_STOP, 0, 0} }
    },
    [LC_CMD_HEAD_UP] = {
        "抬头", false, true,
        { {LC_STEP_HEAD_UP, 20, 900} }
    },
    [LC_CMD_HEAD_DOWN] = {
        "低头", false, true,
        { {LC_STEP_HEAD_DOWN, -12, 700} }
    },
    [LC_CMD_LOOK_AT_ME] = {
        "看看我", false, true,
        { {LC_STEP_HEAD_MID, 0, 500}, {LC_STEP_HEAD_UP, 20, 600}, {LC_STEP_EYE_MAX, 0, 0} }
    },
    [LC_CMD_SLEEP] = {
        "睡觉", false, true,
        { {LC_STEP_HEAD_DOWN, -12, 700}, {LC_STEP_EYE_OFF, 0, 0} }
    },
    [LC_CMD_WAKE] = {
        "起床", false, false,
        { {LC_STEP_HEAD_UP, 20, 700}, {LC_STEP_EYE_BREATH, 0, 0} }
    }
};

static const char *CMD_NAME[LC_CMD_MAX] = {
    "come", "spin", "stop", "head_up", "head_down", "look_at_me", "sleep", "wake"
};

const char *lc_cmd_name(lc_cmd_id_t id)
{
    return (id < LC_CMD_MAX) ? CMD_NAME[id] : "?";
}

const lc_cmd_def_t *lc_cmd_def(lc_cmd_id_t id)
{
    return (id < LC_CMD_MAX) ? &CMD_TAB[id] : 0;
}

int lc_cmd_step_count(const lc_cmd_def_t *d)
{
    int i = 0;
    if (!d) return 0;
    while (i < 5 && d->steps[i].step != LC_STEP_NONE) i++;
    return i;
}

lc_reject_t lc_cmd_check(lc_cmd_id_t id, const lc_sm_t *sm)
{
    const lc_cmd_def_t *d = lc_cmd_def(id);
    if (!d || !sm) return LC_REJECT_BUSY;

    if (sm->state == LC_FAULT_STALL || sm->state == LC_FAULT_LOWBATT || sm->state == LC_FAULT_TABLE)
        return LC_REJECT_FAULT;

    /* 只看"停止/抬头/低头/看我/睡觉/起床"，睡眠态放行起床 */
    if (d->need_awake && sm->state == LC_SLEEP && id != LC_CMD_WAKE)
        return LC_REJECT_BUSY;

    if (d->need_motion) {
        if (sm->batt_pct < LC_BATT_CRIT_PCT) return LC_REJECT_BATT;
        if (sm->charging)                    return LC_REJECT_CHARGING;
        if (!sm->table_ok)                   return LC_REJECT_TABLE;
        if (!lc_sm_motion_allowed(sm))       return LC_REJECT_BUSY;
    }
    return LC_REJECT_OK;
}
