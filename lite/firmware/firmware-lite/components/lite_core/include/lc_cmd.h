#ifndef LC_CMD_H
#define LC_CMD_H

#include "lc_types.h"
#include "lc_state.h"

typedef enum {
    LC_STEP_NONE = 0,
    LC_STEP_HEAD_UP,
    LC_STEP_HEAD_DOWN,
    LC_STEP_HEAD_MID,
    LC_STEP_EYE_MAX,
    LC_STEP_EYE_BREATH,
    LC_STEP_EYE_OFF,
    LC_STEP_FORWARD,     /* arg = mm */
    LC_STEP_BACK,        /* arg = mm */
    LC_STEP_SPIN,        /* arg = deg */
    LC_STEP_STOP
} lc_step_t;

typedef struct {
    lc_step_t step;
    int       arg;
    uint16_t  dur_ms;
} lc_step_desc_t;

typedef struct {
    const char    *phrase;      /* MultiNet 词条（UTF-8） */
    bool           need_motion; /* 需要运动许可 */
    bool           need_awake;  /* 睡眠态不可用 */
    lc_step_desc_t steps[5];
} lc_cmd_def_t;

const lc_cmd_def_t *lc_cmd_def(lc_cmd_id_t id);
lc_reject_t         lc_cmd_check(lc_cmd_id_t id, const lc_sm_t *sm);
const char         *lc_cmd_name(lc_cmd_id_t id);
int                 lc_cmd_step_count(const lc_cmd_def_t *d);

#endif
