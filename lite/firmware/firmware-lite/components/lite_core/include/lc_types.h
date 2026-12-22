#ifndef LC_TYPES_H
#define LC_TYPES_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/* 状态（firmware-design §3.1） */
typedef enum {
    LC_BOOT = 0,
    LC_SELFTEST,
    LC_IDLE,
    LC_WAKING,
    LC_LISTEN,
    LC_THINK,
    LC_SPEAK,
    LC_FOLLOW,
    LC_LOCAL,
    LC_SLEEP,
    LC_FAULT_STALL,
    LC_FAULT_LOWBATT,
    LC_FAULT_TABLE,
    LC_STATE_MAX
} lc_state_t;

/* 事件（firmware-design §3.2） */
typedef enum {
    LC_EV_NONE = 0,
    LC_EV_SELFTEST_OK,
    LC_EV_SELFTEST_FAIL,
    LC_EV_WAKE,
    LC_EV_VAD_END,
    LC_EV_STT,
    LC_EV_LLM,
    LC_EV_TTS_START,
    LC_EV_TTS_END,
    LC_EV_EDGE,
    LC_EV_STALL,
    LC_EV_OVERCURRENT,
    LC_EV_5VSAG,
    LC_EV_LOWBATT,
    LC_EV_KEY_SHORT,
    LC_EV_KEY_LONG,
    LC_EV_NET_OK,
    LC_EV_NET_LOST,
    LC_EV_CMD_SLEEP,
    LC_EV_CMD_WAKE,
    LC_EV_MAX
} lc_event_t;

/* 进入状态时执行的本地动作，由 bsp 层实现 */
typedef enum {
    LC_ACT_NONE = 0,
    LC_ACT_HEAD_UP,        /* pitch +20, 眼最亮 */
    LC_ACT_HEAD_MID,       /* pitch 回中 */
    LC_ACT_EYE_BREATH,
    LC_ACT_EYE_OFF,
    LC_ACT_EYE_FLASH3,
    LC_ACT_PLACEHOLDER,    /* 播 150ms "嗯？" */
    LC_ACT_STOP_ALL,       /* 停电机 + 关麦 */
    LC_ACT_MIC_ON,
    LC_ACT_MIC_OFF,
    LC_ACT_LED_LOCAL,
    LC_ACT_LED_FAULT,
    LC_ACT_FAIL_BEEP
} lc_action_t;

typedef enum {
    LC_REJECT_OK = 0,
    LC_REJECT_BATT,      /* 电量 <8% */
    LC_REJECT_CHARGING,  /* 充电中禁走 */
    LC_REJECT_TABLE,     /* IR 自检未过 */
    LC_REJECT_FAULT,
    LC_REJECT_BUSY
} lc_reject_t;

typedef enum {
    LC_CMD_COME = 0,
    LC_CMD_SPIN,
    LC_CMD_STOP,
    LC_CMD_HEAD_UP,
    LC_CMD_HEAD_DOWN,
    LC_CMD_LOOK_AT_ME,
    LC_CMD_SLEEP,
    LC_CMD_WAKE,
    LC_CMD_MAX
} lc_cmd_id_t;

#endif
