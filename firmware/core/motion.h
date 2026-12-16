/**
 * @file motion.h
 * @brief 8 舵机插补 + 2 履带速度闭环的运动层（不含任何硬件调用）。
 */
#ifndef WALLE_MOTION_H
#define WALLE_MOTION_H

#include "proto.h"
#include "walle_cfg.h"

#define MSEGQ 4

typedef struct {
    uint32_t t0_ms, dur_ms;
    float    p0, p1;
    uint8_t  easing;
} mseg_rt_t;

typedef struct {
    float    pos;
    mseg_rt_t q[MSEGQ];
    uint8_t  head, count;
} joint_rt_t;

typedef struct {
    uint8_t  active, kind;
    float    target;      /* mm 或 rad */
    int8_t   dir;
    float    vmax;
    uint16_t timeout_ms;
    uint32_t t_start;
    float    start_mm, start_yaw;
} movetask_t;

typedef struct {
    joint_rt_t j[WALLE_NJ];
    struct { float v, v_ref, dist_mm; } m[2];
    float       vcap;              /* A3 限速上限（110/80/60 mm/s） */
    float       mv_req[2];         /* I3 v1.1：履带速度关键帧（mm/s） */
    uint32_t    mv_until[2];
    float       x_mm, yaw_rad;
    uint8_t     braking;
    movetask_t  task;
    uint16_t    clamp_mask;    /* 本次 schedule 被限幅的关节位图 */
    uint16_t    eye_fix_mask;
    float       track_gauge_mm;
    float       vmax_mms;
} motion_t;

void    motion_init(motion_t *m, uint32_t now_ms);
/** 排程一段动作脚本；返回 0 成功。clamp_mask/eye_fix 记录被修正的关节 */
int     motion_schedule(motion_t *m, uint32_t now_ms, const mscript_t *sc);
void    motion_step(motion_t *m, uint32_t now_ms, float dt_s);
void    motion_hold(motion_t *m);          /* 平滑停车，舵机保持 */
void    motion_brake(motion_t *m);         /* 立即短接制动 */
void    motion_home(motion_t *m, uint32_t now_ms, uint32_t dur_ms);
int     motion_move(motion_t *m, uint32_t now_ms, const move_t *mv);
void    motion_twist(motion_t *m, uint32_t now_ms, const twist_t *tw);
int32_t motion_pos01(const motion_t *m, int idx);
int32_t motion_tick_servo(motion_t *m, int idx);   /* 返回 0.1 单位整数位置 */
int     motion_busy(const motion_t *m);

#endif /* WALLE_MOTION_H */
