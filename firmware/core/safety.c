/**
 * @file safety.c
 * @brief 安全状态机实现。判据与阈值见 interface-baseline v3.1 §2.7 / §3.2 / §7.4。
 */
#include "safety.h"
#include "walle_cfg.h"
#include <string.h>
#include <stdlib.h>

static void fault(safety_t *s, uint16_t code, uint8_t sev) {
    if (!s->new_fault) { s->new_fault = code; s->new_fault_sev = sev; }
    s->fault_flags = code;
    s->fault_count++;
}

/** 斜距是否落在量程内（规则3 判"无目标/无效"用） */
static int r_valid(uint16_t r) {
    return r >= TOF_VALID_MIN_MM && r <= TOF_VALID_MAX_MM;
}

/** 该颗 ToF 的 r_ref；未学习时回落到标称 66.25（RFC-15 §3.2.1） */
static uint16_t tof_ref(const safety_t *s, int i) {
    return s->tof_ref[i] ? s->tof_ref[i] : (uint16_t)(TOF_REF_DEFAULT_MM + 0.5f);
}

float safety_vmax_cap(const safety_t *s, uint32_t now_ms) {
    if ((now_ms - s->t_last_edge) < EDGE_PENALTY_MS) return MOTOR_VMAX_SAFE_MMS;
    return MOTOR_VMAX_MMS;
}

void safety_init(safety_t *s, uint32_t now_ms) {
    memset(s, 0, sizeof(*s));
    s->state = RS_INIT;
    s->t_boot = now_ms;
    s->last_upd = now_ms;
    s->last_hb = now_ms;
    s->last_frame = now_ms;
    s->last_pi_alive = now_ms;
    s->t_last_edge = now_ms - EDGE_PENALTY_MS - 1;   /* 开机即允许全速 */
    s->edge_rise_mm = EDGE_RISE_MM;
    for (int i = 0; i < 3; i++) s->tof[i].prev = 0xFFFF;
}

void safety_set_ref(safety_t *s, int idx, uint16_t r_mm) {
    if (idx < 0 || idx > 2) return;
    s->tof_ref[idx] = r_mm;
    s->ref_learned |= (uint8_t)(1u << idx);
}

void safety_forget_ref(safety_t *s) {
    for (int i = 0; i < 3; i++) s->tof_ref[i] = 0;
    s->ref_learned = 0;
}

uint8_t safety_ref_ready(const safety_t *s) { return s->ref_learned; }

int safety_dir_banned(const safety_t *s, int dir) {
    if (dir) return ((s->ban_mask | s->ban_hw_mask) & SABAN_REAR) != 0;
    return ((s->ban_mask | s->ban_hw_mask) & (SABAN_FWD_L | SABAN_FWD_R)) != 0;
}

int safety_dir_banned_hw(const safety_t *s, int dir) {
    if (dir) return (s->ban_hw_mask & SABAN_REAR) != 0;
    return (s->ban_hw_mask & (SABAN_FWD_L | SABAN_FWD_R)) != 0;
}

void safety_selftest_restart(safety_t *s, uint32_t now_ms) {
    s->state = RS_SELFTEST;
    s->t_boot = now_ms;
    s->armed = 0;
    s->selftest_done = 0;
    /* 不清 ban_hw / fault：等自检结束按"该路是否恢复"决定 */
}

void safety_on_hb(safety_t *s, uint32_t now_ms) {
    s->last_hb = now_ms;
    if (!s->hb_seen && s->state == RS_L4) s->state = RS_HOLD;
    s->hb_seen = 1;
}

void safety_on_frame(safety_t *s, uint32_t now_ms) { s->last_frame = now_ms; }

void safety_on_pi_alive(safety_t *s, uint32_t now_ms) {
    s->last_pi_alive = now_ms;
    s->pi_alive_ok = 1;
}

int safety_arm(safety_t *s, uint32_t now_ms) {
    if (s->estop_latched || s->state == RS_ESTOP) return -1;
    /* v3.2 §3.2.3：任何锁存故障都不许 ARM 清。
     * 几何型禁行不是 FAULT（只禁方向），硬件型靠重跑自检 / 断电，配额型靠转向或断电。 */
    if (s->state == RS_FAULT) return -2;
    if (s->edge_active) return -3;          /* 正压在边缘上不许使能 */
    s->armed = 1;
    s->state = RS_ARMED;
    s->backoff_done = 1;
    s->hb_seen = 1;
    s->last_hb = now_ms;
    return 0;
}

uint16_t safety_raise(safety_t *s, uint16_t code, uint8_t sev) {
    fault(s, code, sev);
    if (sev >= 2) { s->state = RS_FAULT; s->armed = 0; return SA_STOP | SA_LOCK; }
    return 0;
}

void safety_clear_events(safety_t *s) {
    s->ev_code = 0; s->ev_arg = 0;
    s->new_fault = 0; s->new_fault_sev = 0;
}

/**
 * 规则 1~4（§3.2.1）：每颗 ToF 独立判，2 帧（23ms）确认。
 * 返回 1 表示本 tick 有触发，并把通道/编号/是否锁存写入 safety_t。
 */
static int tof_scan(safety_t *s, const sensors_t *in, uint32_t dt_ms) {
    int hit = 0;
    uint8_t ch = 0, reason = 0, latch = 0;

    for (int i = 0; i < 3; i++) {
        tof_state_t *t = &s->tof[i];
        uint16_t r = in->tof[i];

        uint8_t bit = (i == 2) ? SABAN_REAR : (i == 0 ? SABAN_FWD_L : SABAN_FWD_R);
        if (!r_valid(r)) {
            /* ---- 规则3：无目标/无效 连续 N 帧 → EDGE_STOP（23ms，只报 EVENT） ---- */
            if (t->bad_frames < 255) t->bad_frames++;
            if (t->bad_ms < 0xFFFFFFFF) t->bad_ms += dt_ms;
            t->cfm_ms = 0;
            if (t->bad_frames >= TOF_INVALID_FRAMES) {
                t->trig = 1;
                t->reason = EDGE_R_TOF_INVALID;
                t->latch = 1;
                s->ban_mask |= bit;                 /* 几何型：后退/转向/30s 可解 */
            } else {
                t->trig = 0;
            }
            if (t->bad_ms >= LIP_TOF_FAIL_MS) {
                /* 持续无目标 >900ms：升级为硬件型禁行，转向解不掉 */
                s->ban_hw_mask |= bit;
                if (s->fault_flags != F_EDGE_SENSOR) {
                    fault(s, F_EDGE_SENSOR, 2);
                    s->state = RS_FAULT;
                    s->armed = 0;
                }
            }
        } else {
            int32_t ref = (int32_t)tof_ref(s, i);
            int32_t d   = (int32_t)r - ref;
            uint8_t why = 0;

            t->bad_frames = 0;
            t->bad_ms = 0;
            if (d > (int32_t)s->edge_rise_mm)                          why = EDGE_R_TOF_RISE;
            else if ((int32_t)r > EDGE_ABS_MM && ref < EDGE_ABS_GUARD_REF_MM)
                                                                       why = EDGE_R_TOF_ABS;
            else if (d < OBSTACLE_FALL_MM)                              why = EDGE_R_OBSTACLE;

            if (why) {
                if (t->cfm_ms < 0xFFFF) t->cfm_ms += dt_ms;
                if (t->cfm_ms >= EDGE_CONFIRM_MS) {
                    t->trig = 1;
                    t->reason = why;
                    t->latch = (why != EDGE_R_OBSTACLE);
                }
            } else {
                t->cfm_ms = 0;
                t->trig = 0;
                t->reason = 0;
            }
        }
        t->prev = r;

        if (t->trig && !hit) {
            hit = 1; ch = (uint8_t)(i + 1);
            reason = t->reason; latch = t->latch;
        }
    }
    if (hit) { s->edge_ch = ch; s->edge_reason = reason; s->edge_latch = latch; }
    return hit;
}

/** 5 路 TCRT 否决（3ms），通道号 4~8 */
static int tcrt_scan(safety_t *s, const sensors_t *in, uint32_t dt_ms) {
    for (int i = 0; i < WALLE_NIR; i++) {
        if (in->ir[i]) s->ir_lost_ms[i] = 0;
        else if (s->ir_lost_ms[i] < 0xFFFF) s->ir_lost_ms[i] += dt_ms;
        if (s->ir_lost_ms[i] >= IR_CONFIRM_MS) {
            s->edge_ch = (uint8_t)(4 + i);
            s->edge_reason = EDGE_R_TCRT;
            s->edge_latch = 1;
            return 1;
        }
    }
    return 0;
}

/**
 * §3.2.2 唇口 ↔ ToF 互检。返回 0=一致，1=唇口无地面但 ToF 标称，2=唇口有地面但 ToF 无目标。
 * 只在两颗前 ToF 都完成 r_ref 学习后启用（ToF 缺席时由规则3/自检负责）。
 */
static int lip_interlock(safety_t *s, const sensors_t *in, uint32_t dt_ms) {
    if ((s->ref_learned & 0x03) != 0x03) return 0;
    int lip = in->ir[WALLE_NLIP];
    int v0 = r_valid(in->tof[0]), v1 = r_valid(in->tof[1]);
    int nominal = 0;
    if (v0 && abs((int)in->tof[0] - (int)tof_ref(s, 0)) < LIP_TOF_AGREE_MM) nominal = 1;
    if (v1 && abs((int)in->tof[1] - (int)tof_ref(s, 1)) < LIP_TOF_AGREE_MM) nominal = 1;

    /* v3.2 §3.2.2：两个"矛盾"分支都用 900ms 长窗。
     * 停车与禁行在 23ms 就已发生（规则 3 / TCRT 否决），这里只决定"要不要报 0x0206"。 */
    if (!lip && nominal) s->lip_cfm_ms[0] += dt_ms; else s->lip_cfm_ms[0] = 0;
    if (lip && !v0 && !v1) s->lip_cfm_ms[1] += dt_ms; else s->lip_cfm_ms[1] = 0;

    if (s->lip_cfm_ms[1] >= LIP_TOF_FAIL_MS) {
        s->ban_mask    |= SABAN_FWD_L | SABAN_FWD_R;
        s->ban_hw_mask |= SABAN_FWD_L | SABAN_FWD_R;   /* 硬件型：转向无效 */
        return 2;
    }
    if (s->lip_cfm_ms[0] >= LIP_TOF_FAIL_MS) {
        s->ban_hw_mask |= SABAN_FWD_L | SABAN_FWD_R;
        return 1;
    }
    return 0;
}

/** 边缘判定的总入口：TCRT 否决 > ToF 规则 1/2/3 > ToF 规则 4 */
static int edge_scan(safety_t *s, const sensors_t *in, uint32_t dt_ms) {
    int hit = 0;
    if (tcrt_scan(s, in, dt_ms)) hit = 1;
    else if (tof_scan(s, in, dt_ms)) hit = 1;
    s->edge_active = (uint8_t)hit;
    return hit;
}

uint16_t safety_update(safety_t *s, const sensors_t *in, uint32_t now_ms,
                       uint8_t crc_burst, uint8_t stall_l, uint8_t stall_r) {
    uint16_t act = 0;
    uint32_t dt = now_ms - s->last_upd;
    if (dt > 100) dt = 100;
    s->last_upd = now_ms;

    /* ---- 0. 启动自检（8 路下视全灭 → preset=unknown，禁移动） ---- */
    if (s->state == RS_INIT) { s->state = RS_SELFTEST; s->t_boot = now_ms; }
    if (s->state == RS_SELFTEST) {
        if ((now_ms - s->t_boot) > 200) {
            int ground = 0;
            for (int i = 0; i < 3; i++) if (r_valid(in->tof[i])) ground = 1;
            for (int i = 0; i < WALLE_NIR; i++) if (in->ir[i]) ground = 1;

            /* v3.2：硬件型禁行只有"该路恢复有效"才清（重跑自检 = 人工确认） */
            uint8_t still_bad = 0;
            if ((s->ban_hw_mask & SABAN_FWD_L) && !r_valid(in->tof[0])) still_bad = 1;
            if ((s->ban_hw_mask & SABAN_FWD_R) && !r_valid(in->tof[1])) still_bad = 1;
            if ((s->ban_hw_mask & SABAN_REAR)  && !r_valid(in->tof[2])) still_bad = 1;
            if (s->hw_lip && !in->ir[WALLE_NLIP]) still_bad = 1;

            if (!ground || still_bad) {
                if (!s->fault_flags) fault(s, F_TABLE_UNREADABLE, 2);
                s->state = RS_FAULT;
                s->ev_code = EV_SELFTEST_FAIL;
                s->ev_arg = still_bad ? 2 : 1;      /* 2 = 传感器该路仍未恢复 */
            } else {
                s->ban_hw_mask = 0;
                s->hw_lip = 0;
                s->ban_mask = 0;                    /* 自检通过 = 位姿与地面重新确认 */
                s->lip_latched = 0;
                s->lip_cfm_ms[0] = s->lip_cfm_ms[1] = 0;
                for (int i = 0; i < 3; i++) { s->tof[i].bad_ms = 0; s->tof[i].bad_frames = 0;
                                              s->tof[i].trig = 0; s->tof[i].cfm_ms = 0; }
                for (int i = 0; i < WALLE_NIR; i++) s->ir_lost_ms[i] = 0;
                if (s->fault_flags == F_EDGE_SENSOR) s->fault_flags = 0;
                s->state = RS_HOLD;
                s->selftest_done = 1;
                s->ev_code = EV_BOOT_OK;
            }
        }
        return act;
    }

    /* ---- 1. 急停：最高优先级，锁存 ---- */
    if (in->estop_no) {
        if (!s->estop_latched) {
            s->estop_latched = 1;
            s->armed = 0;
            s->state = RS_ESTOP;
            fault(s, F_ESTOP_ACTIVE, 2);
            s->ev_code = EV_ESTOP; s->ev_arg = 1;
        }
        return SA_STOP | SA_BRAKE | SA_LOCK;
    } else if (s->estop_latched && s->state == RS_ESTOP) {
        return SA_STOP | SA_LOCK;                 /* 释放后仍锁存，等 ARM */
    }

    /* ---- 2. 电芯门限 ---- */
    if (in->soc <= BATT_SHUTDOWN_PCT) {
        if (s->fault_flags != F_BATT_SHUTDOWN) {
            fault(s, F_BATT_SHUTDOWN, 3);
            s->ev_code = EV_DEGRADE; s->ev_arg = 4;
        }
        s->armed = 0;
        s->state = RS_SHIPDOWN;
        return SA_STOP | SA_BRAKE | SA_LOCK | SA_SHUTDOWN;
    }
    if (in->soc <= BATT_NOMOVE_PCT && s->fault_flags != F_BATT_CRIT) {
        fault(s, F_BATT_CRIT, 2);
        act |= SA_LOCK;
    } else if (in->soc <= BATT_WARN_PCT && !s->fault_flags) {
        fault(s, F_BATT_LOW, 1);
    }

    /* ---- 3. 通信/心跳：300ms deadman，1.5s 进 L4 ---- */
    if (crc_burst >= CRC_BURST_LIMIT) {
        if (s->state != RS_L4) {
            fault(s, F_LINK_CRC, 2);
            s->state = RS_L4;
            s->armed = 0;
            s->ev_code = EV_DEGRADE; s->ev_arg = 4;
        }
        return SA_STOP | SA_BRAKE | SA_LOCK;
    }
    if ((now_ms - s->last_pi_alive) > PI_ALIVE_TIMEOUT_MS && s->pi_alive_ok) {
        if (s->state != RS_L4) {
            fault(s, F_PI_ALIVE_LOST, 2);
            s->state = RS_L4;
            s->armed = 0;
            s->ev_code = EV_DEGRADE; s->ev_arg = 4;
        }
        return SA_STOP | SA_LOCK;
    }
    if (s->hb_seen && (now_ms - s->last_hb) > HB_TIMEOUT_MS && s->armed) {
        s->armed = 0;
        s->state = RS_HOLD;
        fault(s, F_HB_TIMEOUT, 1);
        s->ev_code = EV_DEADMAN;
        return SA_STOP | SA_BRAKE | SA_LOCK;
    }

    /* ---- 4a. 唇口 ↔ ToF 互检（0x0206，不允许自动恢复） ---- */
    {
        int lip = lip_interlock(s, in, dt);
        if (lip) {
            if (s->state != RS_FAULT || s->fault_flags != F_EDGE_SENSOR) {
                fault(s, F_EDGE_SENSOR, 2);
                s->state = RS_FAULT;
                s->armed = 0;
                s->lip_latched = (uint8_t)lip;
                s->ev_code = EV_EDGE_STOP;
                s->ev_arg = (lip == 2) ? EDGE_R_TOF_INVALID : EDGE_R_TCRT;
            }
            return SA_STOP | SA_BRAKE | SA_LOCK;
        }
        if (s->lip_latched) {
            if (s->state == RS_FAULT && s->fault_flags == F_EDGE_SENSOR)
                return SA_STOP | SA_LOCK;         /* 条件消失也不许自动恢复 */
            s->lip_latched = 0;
        }
        /* 唇口恒无地面 >900ms：硬件型禁行（转向解不掉，只能断电/自检） */
        if (!s->hw_lip && s->ir_lost_ms[WALLE_NLIP] >= LIP_TOF_FAIL_MS) {
            s->hw_lip = 1;
            s->ban_hw_mask |= SABAN_FWD_L | SABAN_FWD_R;
            if (s->fault_flags != F_EDGE_SENSOR) {
                fault(s, F_EDGE_SENSOR, 2);
                s->state = RS_FAULT;
                s->armed = 0;
                s->ev_code = EV_EDGE_STOP;
                s->ev_arg = EDGE_R_TCRT;
            }
            return SA_STOP | SA_BRAKE | SA_LOCK;
        }
    }

    /* 几何型禁行：30s 无边缘事件即解除（§3.2.3） */
    if (s->ban_mask && (now_ms - s->t_last_edge) >= EDGE_PENALTY_MS) s->ban_mask = 0;

    /* ---- 4b. 边缘判定（每 tick 都做，不受 armed 限制） ---- */
    {
        int trig = edge_scan(s, in, dt);

        if (trig && !s->edge_latch) {
            /* 规则4：障碍/台阶 —— 只停车，不锁存，可 ARM 续行 */
            if (!s->obstacle_on) {
                s->obstacle_on = 1;
                s->ev_code = EV_EDGE_WARN;
                s->ev_arg = EDGE_R_OBSTACLE;
            }
            return SA_STOP | SA_BRAKE;
        }
        if (!trig) s->obstacle_on = 0;

        if (trig && s->state != RS_EDGE_STOP && s->state != RS_FAULT) {
            s->state = RS_EDGE_STOP;
            s->t_edge = now_ms;
            s->t_last_edge = now_ms;
            s->backoff_done = 0;
            s->armed = 0;
            switch (s->edge_reason) {
            case EDGE_R_TCRT:        fault(s, F_EDGE_CORNER, 2);  break;
            case EDGE_R_TOF_INVALID: /* v3.2：23ms 只报 EVENT；运行期不报 0x0020，
                                      * 真故障（>900ms）由 0x0206 承担 */
                                     break;
            default:                 fault(s, F_EDGE_FL, 2);      break;
            }
            s->ev_code = EV_EDGE_STOP;
            s->ev_arg  = (s->edge_reason == EDGE_R_TCRT) ? s->edge_ch : s->edge_reason;
            /* 只有前向（1/2/4/5/8）才后退，后向/侧向就地停 */
            if (s->edge_ch <= 2 || s->edge_ch == 4 || s->edge_ch == 5 || s->edge_ch == 8)
                return SA_STOP | SA_BRAKE | SA_BACKOFF | SA_LOCK;
            return SA_STOP | SA_BRAKE | SA_LOCK;
        }

        if (s->state == RS_EDGE_STOP) {
            if (!s->backoff_done && (now_ms - s->t_edge) > 400) {
                s->backoff_done = 2;              /* 已请求 20mm 后退 */
                return SA_BACKOFF | SA_LOCK;
            }
            if (s->backoff_done == 2 && (now_ms - s->t_edge) > 1200) {
                s->state = RS_HOLD;
                s->backoff_done = 1;
                s->ban_mask = 0;                  /* 后退 20mm 完成 → 几何型禁行解除 */
            }
            return SA_STOP | SA_LOCK;
        }
    }

    /* ---- 5. 堵转 / 自由落体 ---- */
    if (stall_l || stall_r) {
        if (s->state != RS_FAULT) {
            fault(s, F_MOTOR_STALL, 2);
            s->armed = 0;
            s->state = RS_FAULT;
            s->ev_code = EV_STALL; s->ev_arg = stall_l ? 1 : 2;
            return SA_STOP | SA_BRAKE | SA_LOCK;
        }
    }
    {
        int32_t amag = (int32_t)in->acc[0] * in->acc[0] + (int32_t)in->acc[1] * in->acc[1]
                     + (int32_t)in->acc[2] * in->acc[2];
        if (amag < 90000 && s->state == RS_MOVING) {     /* |a| < 0.3g */
            fault(s, F_FREEFALL, 2);
            s->armed = 0;
            s->state = RS_FAULT;
            return SA_STOP | SA_BRAKE | SA_LOCK;
        }
    }

    /* ---- 6. 正常态机 ---- */
    if (s->state == RS_HOLD && s->armed) s->state = RS_ARMED;
    return act;
}
