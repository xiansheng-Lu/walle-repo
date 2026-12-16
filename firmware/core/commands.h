/**
 * @file commands.h
 * @brief 8 条离线指令（v0.1 为"桩"：识别引擎未接，语义/前置条件/动作已完整）。
 *        ID 与 contracts/local_commands_v1.json 的 C1~C8 一一对应。
 */
#ifndef WALLE_COMMANDS_H
#define WALLE_COMMANDS_H

#include <stdint.h>

/* 前置条件位 */
#define PC_ALL_GROUND        (1u << 0)
#define PC_TOF_CLEAR         (1u << 1)
#define PC_BATT_OK           (1u << 2)
#define PC_NOT_CHARGING_MOVE (1u << 3)
#define PC_NOT_SPEAKING      (1u << 4)

typedef struct {
    uint8_t     id;        /* 1..8 */
    const char *cid;       /* "C1".."C8" */
    const char *name;
    const char *pinyin;
    uint8_t     l4;        /* 1 = L4 可用 */
    uint8_t     precond;   /* PC_* 位掩码 */
    uint8_t     conf_min;  /* 识别置信度门限（%） */
} cmd_def_t;

typedef struct {
    uint8_t all_ground;
    uint8_t tof_clear;
    uint8_t batt_ok;
    uint8_t not_charging_move;
    uint8_t not_speaking;
} cmd_ctx_t;

#define WALLE_NCMD 8

const cmd_def_t *cmd_table(void);
const cmd_def_t *cmd_get(uint8_t id);
/** @return 0 满足；否则返回缺失的 PC_* 位 */
uint8_t cmd_precheck(const cmd_def_t *c, const cmd_ctx_t *ctx);

#endif /* WALLE_COMMANDS_H */
