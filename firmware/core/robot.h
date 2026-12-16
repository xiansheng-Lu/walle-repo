/**
 * @file robot.h
 * @brief MCU 顶层：协议入口 + 安全 + 运动 + 遥测。不依赖任何 OS / 硬件。
 *
 * 上位（算法侧）只看到 UART 帧；本模块与 tools/fake_mcu 的行为一一对应，
 * 真机只换 port 层（hal_esp32.c ↔ hal_sim.c）。
 */
#ifndef WALLE_ROBOT_H
#define WALLE_ROBOT_H

#include "proto.h"
#include "motion.h"
#include "safety.h"
#include "commands.h"

#define ROBOT_TX_RING 6144

typedef struct {
    proto_dec_t dec;
    motion_t    mo;
    safety_t    sf;
    sensors_t   sen;

    uint32_t now_ms, last_tick_ms, last_state_ms;
    uint16_t tx_seq;
    uint8_t  txbuf[ROBOT_TX_RING];
    uint16_t tx_head, tx_tail;
    uint32_t stat_tx, stat_tx_drop, stat_rx;

    uint8_t  exec_on;        /* 执行轨使能请求（对应 EXEC_EN） */
    uint8_t  armed;
    uint8_t  degrade;
    uint8_t  speaking;
    uint8_t  sleeping;
    uint8_t  charging, full;
    uint8_t  led_mode, led_bri, led_rgb[3];
    uint8_t  preset, preset_vmax, preset_flags;   /* 0x07 */
    uint8_t  filler_ver;                          /* 0x04 的 lib_ver 回读 */
    uint8_t  timing_budget_ms, tof_roi;
    /* I1 v1.2 前进配额（LATCH_TURN_OR_POWER） */
    uint8_t  fwd_burst;                           /* 已用次数，随 STATE[45] 上报 */
    uint8_t  fwd_pending;                         /* 已接受一次前进，等结算位移 */
    float    fwd_start_x;
    float    turn_accum_deg;                      /* 累计转向（≥45° 清配额） */
    uint32_t t_last_fwd;                          /* 最近一次前进命令 */
    float    yaw_prev;
    /* I1 v1.2 r_ref 上电学习（boot_median_5） */
    uint16_t ref_smp[3][REF_LEARN_POINTS];
    uint8_t  ref_n[3];
    uint32_t ref_t_next;
    uint8_t  ref_dirty;                           /* port 层据此写 NVS */
    uint8_t  last_sound;
    uint8_t  backoff_req;
    uint16_t stall_ms[2];
    uint8_t  stall[2];

    state_t  snap;
    uint8_t  have_snap;
} robot_t;

void   robot_init(robot_t *r, uint32_t now_ms);
void   robot_rx(robot_t *r, const uint8_t *data, size_t n, uint32_t now_ms);
void   robot_sensors(robot_t *r, const sensors_t *s, uint32_t now_ms);
void   robot_pi_alive(robot_t *r, uint32_t now_ms);
void   robot_tick(robot_t *r, uint32_t now_ms);
size_t robot_tx_pop(robot_t *r, uint8_t *out, size_t cap);
const state_t *robot_snapshot(robot_t *r);
/** 离线命令词命中（port 层识别引擎调用；v0.1 由测试/桩调用） */
int    robot_cmd_word(robot_t *r, uint8_t id, uint8_t conf, uint32_t now_ms);
/** NVS 回灌 r_ref（port 层启动时调用；未调用则按标称 66.25 学习） */
void   robot_set_ref(robot_t *r, const uint16_t ref_mm[3]);

#endif /* WALLE_ROBOT_H */
