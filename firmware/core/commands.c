/**
 * @file commands.c
 * @brief 离线指令表。L4 子集按已冻结的 local_commands_v1.json：C5/C6/C7/C1。
 */
#include "commands.h"
#include <stddef.h>

static const cmd_def_t TABLE[WALLE_NCMD] = {
    /* id  cid    name       pinyin            l4 precond                                                     conf */
    { 1, "C1", "过来",   "guo lai",          1, PC_TOF_CLEAR | PC_BATT_OK | PC_NOT_CHARGING_MOVE | PC_NOT_SPEAKING, 85 },
    { 2, "C2", "转一圈", "zhuan yi quan",    0, PC_ALL_GROUND | PC_BATT_OK | PC_NOT_CHARGING_MOVE | PC_NOT_SPEAKING, 85 },
    { 3, "C3", "看看我", "kan kan wo",       0, 0,                                                                     85 },
    { 4, "C4", "挥手",   "hui shou",         0, 0,                                                                     85 },
    { 5, "C5", "停下",   "ting xia",         1, 0,                                                                     85 },
    { 6, "C6", "睡觉",   "shui jiao",        1, 0,                                                                     85 },
    { 7, "C7", "起床",   "qi chuang",        1, 0,                                                                     85 },
    { 8, "C8", "你好",   "ni hao",           0, 0,                                                                     92 },  /* 2 音节，门限单独提高 */
};

const cmd_def_t *cmd_table(void) { return TABLE; }

const cmd_def_t *cmd_get(uint8_t id) {
    if (id < 1 || id > WALLE_NCMD) return NULL;
    return &TABLE[id - 1];
}

uint8_t cmd_precheck(const cmd_def_t *c, const cmd_ctx_t *ctx) {
    uint8_t miss = 0;
    if (!c || !ctx) return 0xFF;
    if ((c->precond & PC_ALL_GROUND) && !ctx->all_ground) miss |= PC_ALL_GROUND;
    if ((c->precond & PC_TOF_CLEAR) && !ctx->tof_clear) miss |= PC_TOF_CLEAR;
    if ((c->precond & PC_BATT_OK) && !ctx->batt_ok) miss |= PC_BATT_OK;
    if ((c->precond & PC_NOT_CHARGING_MOVE) && !ctx->not_charging_move) miss |= PC_NOT_CHARGING_MOVE;
    if ((c->precond & PC_NOT_SPEAKING) && !ctx->not_speaking) miss |= PC_NOT_SPEAKING;
    return miss;
}
