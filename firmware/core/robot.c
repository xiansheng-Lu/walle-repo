/**
 * @file robot.c
 * @brief 顶层实现：帧分发、安全动作、遥测、离线指令桩。
 */
#include "robot.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ---------------- 发送环形缓冲 ---------------- */
static void tx_push(robot_t *r, const uint8_t *buf, size_t n) {
    for (size_t i = 0; i < n; i++) {
        uint16_t next = (uint16_t)((r->tx_head + 1) % ROBOT_TX_RING);
        if (next == r->tx_tail) { r->stat_tx_drop++; return; }   /* 满：丢弃并计数 */
        r->txbuf[r->tx_head] = buf[i];
        r->tx_head = next;
    }
}

size_t robot_tx_pop(robot_t *r, uint8_t *out, size_t cap) {
    size_t n = 0;
    while (n < cap && r->tx_tail != r->tx_head) {
        out[n++] = r->txbuf[r->tx_tail];
        r->tx_tail = (uint16_t)((r->tx_tail + 1) % ROBOT_TX_RING);
    }
    return n;
}

static void emit(robot_t *r, uint8_t type, const void *payload, uint16_t len) {
    uint8_t tmp[PROTO_MAX_PAYLOAD + PROTO_OVERHEAD];
    size_t n = proto_encode(type, r->tx_seq++, payload, len, tmp, sizeof(tmp));
    if (!n) return;
    tx_push(r, tmp, n);
    r->stat_tx++;
}

static void emit_event(robot_t *r, uint8_t code, uint8_t arg, const char *detail) {
    uint8_t p[80];
    size_t n = proto_pack_event(code, arg, r->now_ms * 1000u, detail, p, sizeof(p));
    if (n) emit(r, PT_EVENT, p, (uint16_t)n);
}

static void emit_ack(robot_t *r, uint8_t type, uint16_t seq, uint8_t status) {
    uint8_t p[4];
    size_t n = proto_pack_ack(type, seq, status, p, sizeof(p));
    if (n) emit(r, PT_ACK, p, (uint16_t)n);
}

/* ---------------- 初始化 ---------------- */
void robot_init(robot_t *r, uint32_t now_ms) {
    memset(r, 0, sizeof(*r));
    proto_dec_init(&r->dec);
    motion_init(&r->mo, now_ms);
    safety_init(&r->sf, now_ms);
    r->now_ms = now_ms;
    r->last_tick_ms = now_ms;
    r->last_state_ms = now_ms;
    r->tx_seq = 1;
    r->degrade = 0;
    r->led_mode = 1;
    r->led_bri = 30;
    r->led_rgb[0] = 255; r->led_rgb[1] = 200; r->led_rgb[2] = 120;
    /* 传感器初值：视为"有地面"，避免一上电就误判 */
    for (int i = 0; i < 3; i++) r->sen.tof[i] = 61;
    for (int i = 0; i < WALLE_NIR; i++) r->sen.ir[i] = 1;
    r->sen.acc[2] = 1000;
    r->sen.soc = 100;
    r->preset = PRESET_AUTO;
    r->preset_vmax = (uint8_t)MOTOR_VMAX_MMS;
    r->sen.vbat_mv = 3900;
    r->ref_t_next = now_ms;
    r->yaw_prev = 0.0f;
    r->t_last_fwd = now_ms - FWD_BURST_CLEAR_S * 1000u;
}

/** NVS 回灌：直接认定"已学习"（跳过 5 点中位数） */
void robot_set_ref(robot_t *r, const uint16_t ref_mm[3]) {
    for (int i = 0; i < 3; i++)
        if (ref_mm[i] >= TOF_VALID_MIN_MM && ref_mm[i] <= TOF_VALID_MAX_MM)
            safety_set_ref(&r->sf, i, ref_mm[i]);
}

/**
 * I1 v1.2：上电静止时每 600ms 采一点，5 点取中位数作为 r_ref。
 * 只在"8 路有地面 + 电机不转"时采样，避免把运动中的读数当桌面。
 */
static uint16_t median5(const uint16_t v[REF_LEARN_POINTS]) {
    uint16_t a[REF_LEARN_POINTS];
    memcpy(a, v, sizeof(a));
    for (int i = 0; i < REF_LEARN_POINTS - 1; i++)
        for (int j = i + 1; j < REF_LEARN_POINTS; j++)
            if (a[j] < a[i]) { uint16_t t = a[i]; a[i] = a[j]; a[j] = t; }
    return a[REF_LEARN_POINTS / 2];
}

static void ref_learn_step(robot_t *r, uint32_t now_ms) {
    if ((r->sf.ref_learned & 0x07) == 0x07) return;
    if (!r->sf.selftest_done) return;
    if (now_ms < r->ref_t_next) return;
    int still = fabsf(r->mo.m[0].v) < 1.0f && fabsf(r->mo.m[1].v) < 1.0f
             && fabsf(r->mo.m[0].v_ref) < 1.0f && fabsf(r->mo.m[1].v_ref) < 1.0f;
    if (!still) return;
    r->ref_t_next = now_ms + REF_LEARN_INTERVAL_MS;
    for (int i = 0; i < 3; i++) {
        if (r->sf.ref_learned & (1u << i)) continue;
        uint16_t v = r->sen.tof[i];
        if (v < TOF_VALID_MIN_MM || v > TOF_VALID_MAX_MM) continue;
        if (r->ref_n[i] < REF_LEARN_POINTS) r->ref_smp[i][r->ref_n[i]++] = v;
        if (r->ref_n[i] >= REF_LEARN_POINTS) {
            safety_set_ref(&r->sf, i, median5(r->ref_smp[i]));
            r->ref_dirty = 1;
        }
    }
}

/* ---------------- 传感器 ---------------- */
void robot_sensors(robot_t *r, const sensors_t *s, uint32_t now_ms) {
    r->sen = *s;
    r->now_ms = now_ms;
}

void robot_pi_alive(robot_t *r, uint32_t now_ms) { safety_on_pi_alive(&r->sf, now_ms); }

/* ---------------- 遥测 ---------------- */
static int16_t rpm_x10(float v_mms) {
    const float c = WALLE_PI * CHASSIS_WHEEL_DIA_MM;
    return (int16_t)lroundf(v_mms / c * 60.0f * 10.0f);
}

/** STATE.tof_min_mm：3 颗 ToF 的最小有效斜距（0~250，255=全无效） */
static uint8_t robot_tof_min(const robot_t *r) {
    uint16_t mn = 0xFFFF;
    for (int i = 0; i < 3; i++) {
        uint16_t v = r->sen.tof[i];
        if (v >= TOF_VALID_MIN_MM && v <= TOF_VALID_MAX_MM && v < mn) mn = v;
    }
    if (mn == 0xFFFF) return 255;
    return mn > 250 ? 250 : (uint8_t)mn;
}

/** STATE.tof_ref_mm（I2 v1.3）：两颗前 ToF 的 r_ref 取较小者；
 *  0~250 有效（>250 饱和到 250，251~254 保留不用），255=未学习（两颗都学完才算学到）。
 *  注意：规则 1/2 内部一律用每颗自己的 r_ref，不读这个上报值。 */
static uint8_t robot_tof_ref(const robot_t *r) {
    if ((r->sf.ref_learned & 0x03) != 0x03) return 255;
    uint16_t ref = r->sf.tof_ref[0] < r->sf.tof_ref[1] ? r->sf.tof_ref[0]
                                                       : r->sf.tof_ref[1];
    return ref > 250 ? 250 : (uint8_t)ref;
}

/** 8 路下视全绿（3 ToF 有量程内回波 + 5 TCRT 都有地面） */
static int robot_all_ground(const robot_t *r) {
    for (int i = 0; i < 3; i++)
        if (r->sen.tof[i] < TOF_VALID_MIN_MM || r->sen.tof[i] > TOF_VALID_MAX_MM) return 0;
    for (int i = 0; i < WALLE_NIR; i++) if (!r->sen.ir[i]) return 0;
    return 1;
}

static const state_t *build_state(robot_t *r) {
    state_t *st = &r->snap;
    memset(st, 0, sizeof(*st));
    st->ts_us   = r->now_ms * 1000u;
    st->vbat_mv = r->sen.vbat_mv;
    st->soc     = r->sen.soc;
    st->ibat_ma = r->sen.ibat_ma;
    st->flags   = 0;
    if (r->exec_on)                    st->flags |= SF_EXEC_ON;
    if (r->sf.estop_latched)           st->flags |= SF_ESTOP;
    if (r->charging)                   st->flags |= SF_CHARGING;
    if (r->full)                       st->flags |= SF_FULL;
    if (r->sf.state == RS_MOVING)      st->flags |= SF_MOVING;
    if (r->sf.armed)                   st->flags |= SF_ARMED;
    if (r->sf.state == RS_L4)          st->flags |= SF_L4;

    for (int i = 0; i < WALLE_NJ; i++) st->joint[i] = (int16_t)motion_pos01(&r->mo, i);
    st->rpm[0] = rpm_x10(r->mo.m[0].v);
    st->rpm[1] = rpm_x10(r->mo.m[1].v);
    for (int i = 0; i < 2; i++) {
        float a = fabsf(r->mo.m[i].v);
        st->ma[i] = (int16_t)(20 + a / MOTOR_VMAX_MMS * 180.0f);
    }
    st->tof[0] = r->sen.tof[0];
    st->tof[1] = r->sen.tof[1];
    st->tof_rear = r->sen.tof[2];
    st->ir_mask = 0;
    for (int i = 0; i < WALLE_NIR; i++) if (r->sen.ir[i]) st->ir_mask |= (uint8_t)(1u << i);
    st->filler_ver   = r->filler_ver;
    st->table_preset = r->preset;
    st->tof_min_mm   = robot_tof_min(r);
    st->tof_ref_mm   = robot_tof_ref(r);
    st->fwd_burst    = r->fwd_burst;
    memcpy(st->imu, r->sen.acc, sizeof(st->imu[0]) * 3);
    memcpy(st->imu + 3, r->sen.gyro, sizeof(st->imu[0]) * 3);
    st->state       = (uint8_t)r->sf.state;
    st->degrade     = r->degrade;
    st->fault_flags = r->sf.fault_flags;
    st->fault_count = r->sf.fault_count;
    r->have_snap = 1;
    return st;
}

const state_t *robot_snapshot(robot_t *r) { return build_state(r); }

/* ---------------- 离线指令 ---------------- */
static void sched1(robot_t *r, uint8_t joint_id, int16_t to, uint16_t t_start,
                   uint16_t dur, uint8_t easing) {
    mscript_t sc;
    memset(&sc, 0, sizeof(sc));
    sc.n_seg = 1;
    sc.priority = 50;
    sc.transition_ms = 80;
    sc.counter = (uint16_t)(r->tx_seq + 1);
    sc.seg[0].joint_id = joint_id;
    sc.seg[0].to = to;
    sc.seg[0].t_start = t_start;
    sc.seg[0].dur = dur;
    sc.seg[0].easing = easing;
    motion_schedule(&r->mo, r->now_ms, &sc);
}

static void sched_sym(robot_t *r, uint8_t jl, uint8_t jr, int16_t to_l, int16_t to_r,
                      uint16_t t_start, uint16_t dur) {
    mscript_t sc;
    memset(&sc, 0, sizeof(sc));
    sc.n_seg = 2;
    sc.priority = 50;
    sc.transition_ms = 80;
    sc.counter = (uint16_t)(r->tx_seq + 1);
    sc.seg[0].joint_id = jl; sc.seg[0].to = to_l;
    sc.seg[0].t_start = t_start; sc.seg[0].dur = dur; sc.seg[0].easing = 1;
    sc.seg[1].joint_id = jr; sc.seg[1].to = to_r;
    sc.seg[1].t_start = t_start; sc.seg[1].dur = dur; sc.seg[1].easing = 1;
    motion_schedule(&r->mo, r->now_ms, &sc);
}

int robot_cmd_word(robot_t *r, uint8_t id, uint8_t conf, uint32_t now_ms) {
    const cmd_def_t *c = cmd_get(id);
    if (!c) return -1;
    if (conf < c->conf_min) return -3;
    /* 0x0207 锁存期间只允许转向（离线词里 1=过来、2=转一圈 会平移/大角度转） */
    if (r->sf.fault_flags == F_EDGE_FWD_LIMIT && (id == 1 || id == 2)) return -2;
    if (id == 1 && safety_dir_banned(&r->sf, 0)) return -2;

    cmd_ctx_t ctx;
    ctx.all_ground = 1;
    for (int i = 0; i < WALLE_NIR; i++) if (!r->sen.ir[i]) ctx.all_ground = 0;
    for (int i = 0; i < 3; i++) if (r->sen.tof[i] > TOF_VALID_MAX_MM) ctx.all_ground = 0;
    ctx.tof_clear = (r->sf.edge_active == 0 && !safety_dir_banned(&r->sf, 0));
    ctx.batt_ok = (r->sen.soc > BATT_NOMOVE_PCT);
    ctx.not_charging_move = (r->charging == 0);
    ctx.not_speaking = (r->speaking == 0);
    if (cmd_precheck(c, &ctx)) return -2;

    uint8_t p4[4];
    size_t n = proto_pack_cmd_word(id, conf, p4, sizeof(p4));
    emit(r, PT_CMD_WORD, p4, (uint16_t)n);
    emit_event(r, EV_CMD_WORD, id, c->name);

    switch (id) {
    case 1: {   /* 过来 */
        move_t mv = { 1, 50, 1500, 4000, 0 };
        motion_move(&r->mo, now_ms, &mv);
        sched1(r, 2, 270, 0, 600, 1);
        r->last_sound = 6;
        break;
    }
    case 2: {   /* 转一圈 */
        move_t mv = { 5, 50, 3600, 8000, 1 };
        motion_move(&r->mo, now_ms, &mv);
        r->last_sound = 8;
        break;
    }
    case 3:     /* 看看我 */
        sched1(r, 2, 270, 0, 600, 1);
        sched_sym(r, 3, 4, 100, 100, 0, 400);
        r->led_bri = 100;
        r->last_sound = 3;
        break;
    case 4:     /* 挥手：肩 20→600→20→600（3 段） */
        sched1(r, 5, 600, 0, 400, 1);
        sched1(r, 6, 600, 0, 400, 1);
        sched1(r, 5, 20, 500, 400, 1);
        sched1(r, 6, 20, 500, 400, 1);
        sched1(r, 5, 600, 1000, 300, 1);
        sched1(r, 6, 600, 1000, 300, 1);
        r->last_sound = 8;
        break;
    case 5:     /* 停下 */
        motion_hold(&r->mo);
        break;
    case 6:     /* 睡觉 */
        motion_home(&r->mo, now_ms, 900);
        r->led_mode = 1; r->led_bri = 10;
        r->sleeping = 1;
        r->last_sound = 7;
        break;
    case 7:     /* 起床 */
        motion_home(&r->mo, now_ms, 500);
        r->led_mode = 1; r->led_bri = 60;
        r->sleeping = 0;
        r->last_sound = 6;
        break;
    case 8:     /* 你好 */
        sched1(r, 2, 200, 0, 400, 1);
        sched_sym(r, 5, 6, 400, 400, 100, 400);
        sched1(r, 2, 0, 600, 400, 1);
        r->last_sound = 8;
        break;
    default:
        return -1;
    }
    return 0;
}

/* ---------------- 接收分发 ---------------- */
static int check_motion_allowed(robot_t *r, const char *why) {
    (void)why;
    if (!r->sf.armed || r->sf.state == RS_ESTOP || r->sf.state == RS_SHIPDOWN) return 0;
    if (r->sf.state == RS_FAULT || r->sf.state == RS_EDGE_STOP || r->sf.state == RS_L4) return 0;
    if (r->charging) return 0;
    if (r->sen.soc <= BATT_NOMOVE_PCT) return 0;
    return 1;
}

static void handle_motion_script(robot_t *r, const frame_t *f) {
    mscript_t sc;
    if (proto_parse_motion(f, &sc) != 0) { emit_event(r, EV_CLAMPED, 0, "bad_script"); return; }
    if (r->sf.fault_flags == F_EDGE_FWD_LIMIT) {          /* 0x0207：只允许转向 */
        emit_event(r, EV_CLAMPED, 8, "fwd_quota_lock");
        return;
    }
    if (!r->sf.armed) { emit_event(r, EV_CLAMPED, 0, "not_armed"); return; }
    motion_schedule(&r->mo, r->now_ms, &sc);
    if (r->mo.clamp_mask) {
        char buf[32];
        snprintf(buf, sizeof(buf), "mask=0x%04X", r->mo.clamp_mask);
        emit_event(r, EV_CLAMPED, 0, buf);
    }
    if (r->mo.eye_fix_mask) emit_event(r, EV_EYE_AHEAD_FIX, (uint8_t)r->mo.eye_fix_mask, "shift");
    if (sc.flags & 0x01) { /* 允许移动 */ }
}

/* ---- I1 v1.2 / §2.7 前进配额 ---- */

/** 结算上一次前进：实际位移 >5mm 才 +1 */
static void fwd_settle(robot_t *r) {
    if (!r->fwd_pending) return;
    r->fwd_pending = 0;
    if (r->mo.x_mm - r->fwd_start_x > (float)FWD_BURST_MOVE_MIN_MM) {
        if (r->fwd_burst < 255) r->fwd_burst++;
    }
}

/** 配额记账：接受一次"前进"命令前调用，返回 0=允许，-1=配额耗尽 */
static int fwd_budget_take(robot_t *r) {
    fwd_settle(r);
    if (r->fwd_burst >= FWD_BURST_MAX) return -1;
    r->fwd_pending = 1;
    r->fwd_start_x = r->mo.x_mm;
    return 0;
}

static void handle_move(robot_t *r, const frame_t *f) {
    move_t mv;
    if (proto_parse_move(f, &mv) != 0) return;

    /* 0x0207 锁存（LATCH_TURN_OR_POWER）：ARM 无效，只放行转向
       —— ≤90°/次、vmax 0.06m/s、8 路全绿 */
    if (r->sf.fault_flags == F_EDGE_FWD_LIMIT) {
        int is_turn = (mv.kind == 3 || mv.kind == 4 || mv.kind == 5 || mv.kind == 6);
        int deg_ok  = (mv.amount == 0) || (abs((int)mv.amount) <= FWD_BURST_TURN_MAX_DEG * 10);
        if (!is_turn || !deg_ok || !robot_all_ground(r)) {
            emit_event(r, EV_CLAMPED, 8, "fwd_quota_lock");
            return;
        }
        float keep = r->mo.vcap;
        r->mo.vcap = (float)FWD_BURST_TURN_VMAX_MMS;
        int rc = motion_move(&r->mo, r->now_ms, &mv);
        r->mo.vcap = keep;
        if (rc) emit_event(r, EV_CLAMPED, 8, "turn_rc");
        return;
    }

    if (!check_motion_allowed(r, "move")) { emit_event(r, EV_CLAMPED, 0, "locked"); return; }

    if (mv.kind == 1 || mv.kind == 7) {
        /* 规则3 / 互检判定后的"该方向禁行" */
        if (safety_dir_banned(&r->sf, 0) || r->sf.edge_active) {
            emit_event(r, EV_CLAMPED, 0, "dir_banned");
            return;
        }
        if (fwd_budget_take(r) != 0) {
            emit_event(r, EV_EDGE_STOP, EDGE_R_QUOTA, "fwd_quota");
            uint8_t fp[10];
            size_t fn = proto_pack_fault(F_EDGE_FWD_LIMIT, r->fwd_burst, 2,
                                         r->now_ms * 1000u, fp, sizeof(fp));
            if (fn) emit(r, PT_FAULT, fp, (uint16_t)fn);
            r->sf.fault_flags = F_EDGE_FWD_LIMIT;      /* 锁存，等转向/断电 */
            r->sf.fault_count++;
            r->sf.state = RS_FAULT;
            r->sf.armed = 0;
            motion_hold(&r->mo);
            return;
        }
        r->t_last_fwd = r->now_ms;
    } else if (mv.kind == 2) {
        if (safety_dir_banned(&r->sf, 1)) {
            emit_event(r, EV_CLAMPED, 0, "dir_banned");
            return;
        }
    }

    int rc = motion_move(&r->mo, r->now_ms, &mv);
    if (rc) {
        char buf[24];
        snprintf(buf, sizeof(buf), "move_rc=%d", rc);
        emit_event(r, EV_CLAMPED, 0, buf);
    }
}

static void handle_twist(robot_t *r, const frame_t *f) {
    twist_t tw;
    if (proto_parse_twist(f, &tw) != 0) return;

    /* 0x0207：只允许转向（双轮反向），限 0.06m/s */
    if (r->sf.fault_flags == F_EDGE_FWD_LIMIT) {
        int turn_only = (tw.v_l > 0 && tw.v_r < 0) || (tw.v_l < 0 && tw.v_r > 0);
        if (!turn_only || !robot_all_ground(r)) {
            emit_event(r, EV_CLAMPED, 8, "fwd_quota_lock");
            return;
        }
        if (tw.v_l >  FWD_BURST_TURN_VMAX_MMS) tw.v_l =  FWD_BURST_TURN_VMAX_MMS;
        if (tw.v_l < -FWD_BURST_TURN_VMAX_MMS) tw.v_l = -FWD_BURST_TURN_VMAX_MMS;
        if (tw.v_r >  FWD_BURST_TURN_VMAX_MMS) tw.v_r =  FWD_BURST_TURN_VMAX_MMS;
        if (tw.v_r < -FWD_BURST_TURN_VMAX_MMS) tw.v_r = -FWD_BURST_TURN_VMAX_MMS;
        if (tw.ttl_ms > HB_TIMEOUT_MS) tw.ttl_ms = HB_TIMEOUT_MS;
        motion_twist(&r->mo, r->now_ms, &tw);
        return;
    }

    if (!check_motion_allowed(r, "twist")) return;

    int fwd = (tw.v_l > 0 && tw.v_r > 0);
    int rev = (tw.v_l < 0 && tw.v_r < 0);
    if ((fwd && (safety_dir_banned(&r->sf, 0) || r->sf.edge_active)) ||
        (rev && safety_dir_banned(&r->sf, 1))) {
        emit_event(r, EV_CLAMPED, 0, "dir_banned");
        return;
    }
    if (fwd && fwd_budget_take(r) != 0) {
        emit_event(r, EV_EDGE_STOP, EDGE_R_QUOTA, "fwd_quota");
        uint8_t fp[10];
        size_t fn = proto_pack_fault(F_EDGE_FWD_LIMIT, r->fwd_burst, 2,
                                     r->now_ms * 1000u, fp, sizeof(fp));
        if (fn) emit(r, PT_FAULT, fp, (uint16_t)fn);
        r->sf.fault_flags = F_EDGE_FWD_LIMIT;
        r->sf.fault_count++;
        r->sf.state = RS_FAULT;
        r->sf.armed = 0;
        motion_hold(&r->mo);
        return;
    }
    if (fwd) r->t_last_fwd = r->now_ms;

    if (tw.ttl_ms > HB_TIMEOUT_MS) tw.ttl_ms = HB_TIMEOUT_MS;
    motion_twist(&r->mo, r->now_ms, &tw);
}

static void handle_preset(robot_t *r, const frame_t *f) {
    preset_t p;
    if (proto_parse_preset(f, &p) != 0) { emit_ack(r, PT_TABLE_PRESET, f->seq, 1); return; }

    r->preset            = p.preset_id;
    r->preset_flags      = p.flags;
    r->timing_budget_ms  = p.timing_budget_ms ? p.timing_budget_ms : 20;
    r->tof_roi           = p.roi;
    r->preset_vmax       = p.vmax_mmps ? p.vmax_mmps : (uint8_t)MOTOR_VMAX_MMS;
    if (p.edge_rise_mm >= 20 && p.edge_rise_mm <= 120) r->sf.edge_rise_mm = p.edge_rise_mm;

    /* I1 v1.2：换桌面 → r_ref 重学（清 NVS 里的旧值，回落到标称值） */
    safety_forget_ref(&r->sf);
    memset(r->ref_n, 0, sizeof(r->ref_n));
    memset(r->ref_smp, 0, sizeof(r->ref_smp));
    r->ref_t_next = r->now_ms;
    r->ref_dirty = 1;
    /* v3.2：0x07 同时是"重跑自检"入口 —— 硬件型禁行只有该路恢复才清 */
    safety_selftest_restart(&r->sf, r->now_ms);

    emit_ack(r, PT_TABLE_PRESET, f->seq, 0);
    /* 上行 4B：preset_id / ground_mask / tof_signal_rate / rsvd */
    uint8_t gm = 0;
    for (int i = 0; i < 5; i++) if (r->sen.ir[i]) gm |= (uint8_t)(1u << (3 + i));
    for (int i = 0; i < 3; i++) if (r->sen.tof[i] <= TOF_VALID_MAX_MM) gm |= (uint8_t)(1u << i);
    uint8_t p4[4];
    size_t n = proto_pack_preset_up(r->preset, gm, r->sen.tof_sig, p4, sizeof(p4));
    if (n) emit(r, PT_TABLE_PRESET, p4, (uint16_t)n);
}

static void handle_config(robot_t *r, const frame_t *f) {
    if (f->len < 2) { emit_ack(r, PT_CONFIG, f->seq, 1); return; }
    uint8_t kl = f->payload[0], vl = f->payload[1];
    if (f->len < (uint16_t)(2 + kl + vl)) { emit_ack(r, PT_CONFIG, f->seq, 1); return; }
    char key[24] = {0}, val[24] = {0};
    memcpy(key, f->payload + 2, kl < 23 ? kl : 23);
    memcpy(val, f->payload + 2 + kl, vl < 23 ? vl : 23);
    if (!strcmp(key, "vmax")) {
        float v = (float)atof(val) * 1000.0f;
        if (v >= 30.0f && v <= MOTOR_VMAX_MMS) r->mo.vmax_mms = v;
    }
    emit_ack(r, PT_CONFIG, f->seq, 0);
    char js[80];
    snprintf(js, sizeof(js), "{\"table\":\"%s\",\"vmax\":%.3f}",
             "light_matte", r->mo.vmax_mms / 1000.0f);
    emit(r, PT_CONFIG_REPORT, js, (uint16_t)strlen(js));
}

void robot_rx(robot_t *r, const uint8_t *data, size_t n, uint32_t now_ms) {
    frame_t frames[8];
    r->now_ms = now_ms;
    int cnt = proto_dec_feed(&r->dec, data, n, frames, 8);
    for (int i = 0; i < cnt; i++) {
        frame_t *f = &frames[i];
        r->stat_rx++;
        safety_on_frame(&r->sf, now_ms);
        switch (f->type) {
        case PT_HEARTBEAT: {
            uint8_t fl = 0, dg = 0; uint16_t ttl = 0;
            if (proto_parse_hb(f, &fl, &dg, &ttl) == 0) {
                safety_on_hb(&r->sf, now_ms);
                r->degrade = dg;
                r->speaking = (dg == 0xFF) ? 1 : 0;
            }
            break;
        }
        case PT_ARM: {
            arm_t a;
            if (proto_parse_arm(f, &a) != 0) { emit_ack(r, PT_ARM, f->seq, 1); break; }
            if (safety_arm(&r->sf, now_ms) == 0) {
                r->armed = 1;
                /* A2：ARM 不重置连续前进计数（否则"第 3 次"永远到不了）；
                   reset 只在转向或 30s 无事件时发生 */
                r->exec_on = 1;
                motion_home(&r->mo, now_ms, 500);
                emit_ack(r, PT_ARM, f->seq, 0);
            } else {
                emit_ack(r, PT_ARM, f->seq, 2);
            }
            break;
        }
        case PT_MOTION_SCRIPT: handle_motion_script(r, f); break;
        case PT_MOVE:          handle_move(r, f);          break;
        case PT_TWIST:         handle_twist(r, f);         break;
        case PT_CONFIG:        handle_config(r, f);        break;
        case PT_TABLE_PRESET:  handle_preset(r, f);        break;
        case PT_TIME_SYNC_REQ: {
            if (f->len >= 4) {
                uint32_t t0 = (uint32_t)f->payload[0] | ((uint32_t)f->payload[1] << 8)
                            | ((uint32_t)f->payload[2] << 16) | ((uint32_t)f->payload[3] << 24);
                uint8_t p[10];
                size_t pl = proto_pack_timesync(t0, now_ms * 1000u, 40, p, sizeof(p));
                if (pl) emit(r, PT_TIME_SYNC_RSP, p, (uint16_t)pl);
            }
            break;
        }
        case PT_LED: {
            if (f->len >= 8) {
                r->led_mode = f->payload[0];
                r->led_rgb[0] = f->payload[2];
                r->led_rgb[1] = f->payload[3];
                r->led_rgb[2] = f->payload[4];
                r->led_bri = f->payload[7];
            }
            break;
        }
        case PT_SAY_LOCAL: {
            say_t sy;
            if (proto_parse_say(f, &sy) == 0) {
                r->last_sound = sy.sound_id;
                if (sy.act == SAY_ACT_STOP_NOW) r->speaking = 0;
                if (sy.lib_ver) r->filler_ver = sy.lib_ver;
            }
            break;
        }
        default: break;
        }
    }
}

/* ---------------- 周期推进 ---------------- */
void robot_tick(robot_t *r, uint32_t now_ms) {
    uint32_t dt_ms = now_ms - r->last_tick_ms;
    if (dt_ms > 100) dt_ms = 100;         /* 防跳变 */
    float dt_s = (float)dt_ms / 1000.0f;
    r->now_ms = now_ms;
    r->last_tick_ms = now_ms;

    /* 堵转判定 */
    for (int i = 0; i < 2; i++) {
        float vr = r->mo.m[i].v_ref, v = r->mo.m[i].v;
        if (fabsf(vr) > 20.0f && fabsf(v) < MOTOR_STALL_MMS) {
            r->stall_ms[i] = (uint16_t)(r->stall_ms[i] + dt_ms);
        } else r->stall_ms[i] = 0;
        r->stall[i] = (r->stall_ms[i] > MOTOR_STALL_MS);
    }

    uint16_t act = safety_update(&r->sf, &r->sen, now_ms, r->dec.crc_burst,
                                 r->stall[0], r->stall[1]);

    /* I1 v1.2：r_ref 上电 5 点中位数学习（静止 + 自检通过） */
    ref_learn_step(r, now_ms);

    /* A3 + 0x07：把限速上限下发到运动层 */
    {
        float cap = safety_vmax_cap(&r->sf, now_ms);
        float pc  = (float)(r->preset_vmax ? r->preset_vmax : (uint8_t)MOTOR_VMAX_MMS);
        if (pc < cap) cap = pc;
        if (r->preset == PRESET_GLASS && cap > MOTOR_VMAX_GLASS_MMS) cap = MOTOR_VMAX_GLASS_MMS;
        r->mo.vcap = cap;
    }

    /* 动作：停 / 制动 / 后退 */
    if (act & SA_BRAKE) motion_brake(&r->mo);
    else if (act & SA_STOP) motion_hold(&r->mo);
    if ((act & SA_BACKOFF) && !r->backoff_req) {
        move_t mv = { 2, 30, 200, 1500, 0 };   /* A2：后退 20mm */
        motion_move(&r->mo, now_ms, &mv);
        r->backoff_req = 1;
    }
    if (r->sf.state != RS_EDGE_STOP) r->backoff_req = 0;

    /* 事件/故障上报 */
    if (r->sf.ev_code) {
        emit_event(r, r->sf.ev_code, r->sf.ev_arg, NULL);
        r->sf.ev_code = 0;
    }
    if (r->sf.new_fault) {
        uint8_t p[10];
        size_t n = proto_pack_fault(r->sf.new_fault, 0, r->sf.new_fault_sev,
                                    now_ms * 1000u, p, sizeof(p));
        if (n) emit(r, PT_FAULT, p, (uint16_t)n);
        r->sf.new_fault = 0;
    }

    motion_step(&r->mo, now_ms, dt_s);

    /* ---- I1 v1.2 前进配额结算 ---- */
    {
        /* 转向累计：任何旋转都算"环境已改变"（≥45° 清配额并解 0x0207 锁） */
        float dy = fabsf(r->mo.yaw_rad - r->yaw_prev);
        r->yaw_prev = r->mo.yaw_rad;
        if (dy > 1e-6f) r->turn_accum_deg += dy * 180.0f / WALLE_PI;
        if (r->turn_accum_deg >= (float)FWD_BURST_CLEAR_TURN_DEG) {
            r->turn_accum_deg = 0.0f;
            r->fwd_burst = 0;
            r->sf.ban_mask = 0;              /* v3.2：转向只解"几何型"禁行 */
            /* ban_hw_mask 不动：硬件型只能断电或重跑自检且该路恢复 */
            if (r->sf.fault_flags == F_EDGE_FWD_LIMIT) {
                r->sf.fault_flags = 0;
                r->sf.state = RS_HOLD;
                emit_event(r, EV_RECOVER, 1, "fwd_quota_cleared");
            }
        }

        /* 前进停下后结算位移（>5mm 才 +1） */
        if (r->fwd_pending && !motion_busy(&r->mo)) fwd_settle(r);

        /* 30s 内既无新边缘事件、也无前进命令 → 清零（不解除 0x0207 锁） */
        if (r->fwd_burst &&
            (now_ms - r->sf.t_last_edge) >= FWD_BURST_CLEAR_S * 1000u &&
            (now_ms - r->t_last_fwd)   >= FWD_BURST_CLEAR_S * 1000u)
            r->fwd_burst = 0;
    }

    /* 状态推导 */
    if (r->sf.state == RS_ARMED && motion_busy(&r->mo)) r->sf.state = RS_MOVING;
    else if (r->sf.state == RS_MOVING && !motion_busy(&r->mo)) r->sf.state = RS_ARMED;
    if (r->sf.state == RS_HOLD && r->sf.armed) r->sf.state = RS_ARMED;
    r->armed = r->sf.armed;
    r->exec_on = r->sf.armed && (r->sf.state != RS_SHIPDOWN);

    /* 遥测 20Hz */
    if ((now_ms - r->last_state_ms) >= STATE_PERIOD_MS) {
        r->last_state_ms = now_ms;
        const state_t *st = build_state(r);
        uint8_t p[PROTO_STATE_LEN];
        size_t n = proto_pack_state(st, p, sizeof(p));
        if (n) emit(r, PT_STATE, p, (uint16_t)n);
    }
}
