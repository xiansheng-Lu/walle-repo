/**
 * @file motion.c
 * @brief 插补/限幅/速度环。与 fake_mcu 的 model.py 同规则（峰值系数、眼睛先行、到点减速）。
 */
#include "motion.h"
#include <math.h>
#include <string.h>

/* ---------------- 缓动 ---------------- */
static float ease(uint8_t kind, float x) {
    if (x <= 0.0f) return 0.0f;
    if (x >= 1.0f) return 1.0f;
    switch (kind) {
    case 0: return x;                                   /* linear */
    case 2: return x * x * x * (10.0f - 15.0f * x + 6.0f * x * x);  /* quintic */
    case 3: {                                            /* 梯形：各 20% 加速/减速 */
        const float a = 0.2f;
        if (x < a) return 0.5f * x * x / a;
        if (x > 1.0f - a) { float y = 1.0f - x; return 1.0f - 0.5f * y * y / a; }
        return 0.5f * a + (x - a);
    }
    default: return x * x * (3.0f - 2.0f * x);          /* scurve */
    }
}

static float peak_factor(uint8_t kind) {
    switch (kind) {
    case 0: return PEAK_FACTOR_LINEAR;
    case 2: return PEAK_FACTOR_QUINTIC;
    case 3: return PEAK_FACTOR_TRAPEZ;
    default: return PEAK_FACTOR_SCURVE;
    }
}

static int joint_index(uint8_t id) {
    if (id >= 1 && id <= WALLE_NJ) return (int)id - 1;
    return -1;
}

static void push_seg(joint_rt_t *j, const mseg_rt_t *s) {
    if (j->count >= MSEGQ) {            /* 队列满：丢最旧，保最新意图 */
        j->head = (uint8_t)((j->head + 1) % MSEGQ);
        j->count--;
    }
    uint8_t idx = (uint8_t)((j->head + j->count) % MSEGQ);
    j->q[idx] = *s;
    j->count++;
}

void motion_init(motion_t *m, uint32_t now_ms) {
    (void)now_ms;
    memset(m, 0, sizeof(*m));
    for (int i = 0; i < WALLE_NJ; i++) m->j[i].pos = (float)WALLE_JOINTS[i].home;
    m->track_gauge_mm = CHASSIS_GAUGE_MM;
    m->vmax_mms = MOTOR_VMAX_MMS;
    m->vcap = MOTOR_VMAX_MMS;
}

int motion_schedule(motion_t *m, uint32_t now_ms, const mscript_t *sc) {
    int head_idx[SEG_MAX_N], eye_idx[SEG_MAX_N];
    int n_head = 0, n_eye = 0;
    m->clamp_mask = 0;
    m->eye_fix_mask = 0;

    for (int i = 0; i < sc->n_seg; i++) {
        const mseg_t *s = &sc->seg[i];
        int ji = joint_index(s->joint_id);

        if (s->joint_id == WALLE_JM1 || s->joint_id == WALLE_JM2) {
            /* 履带：`to` 是速度（0.1mm/s），dur ≥ 1.5·Δv/amax（峰值系数） */
            int mi = (s->joint_id == WALLE_JM1) ? 0 : 1;
            float v = (float)s->to / 10.0f;
            if (v >  m->vcap) { v =  m->vcap; m->clamp_mask |= (uint16_t)(1u << (8 + mi)); }
            if (v < -m->vcap) { v = -m->vcap; m->clamp_mask |= (uint16_t)(1u << (8 + mi)); }
            uint32_t need = (uint32_t)(fabsf(v) * SEG_PEAK_FACTOR / MOTOR_AMAX_MMS2 * 1000.0f + 0.999f);
            uint32_t dur = s->dur;
            if (dur < SEG_MIN_DUR_MS) dur = SEG_MIN_DUR_MS;
            if (dur < need) { dur = need; m->clamp_mask |= (uint16_t)(1u << (8 + mi)); }
            m->mv_req[mi]   = v;
            m->mv_until[mi] = now_ms + s->t_start + dur;
            continue;
        }
        if (ji < 0) continue;
        const joint_cfg_t *cfg = &WALLE_JOINTS[ji];
        joint_rt_t *jr = &m->j[ji];

        /* 串行排程：接在已排队段之后，保证"起点 = 上一段终点"，永不瞬移 */
        uint32_t base_t0 = now_ms;
        float    base_p0 = jr->pos;
        if (jr->count) {
            const mseg_rt_t *last = &jr->q[(uint8_t)((jr->head + jr->count - 1) % MSEGQ)];
            base_t0 = last->t0_ms + last->dur_ms;
            base_p0 = last->p1;
        }

        float target = (float)s->to;
        if (s->seg_flags & 0x01) target = base_p0 + target;      /* 相对 */
        if (target < (float)cfg->min) { target = (float)cfg->min; m->clamp_mask |= (uint16_t)(1u << ji); }
        if (target > (float)cfg->max) { target = (float)cfg->max; m->clamp_mask |= (uint16_t)(1u << ji); }

        float delta = target - base_p0;
        float need  = fabsf(delta) * peak_factor(s->easing) / (float)cfg->vmax * 1000.0f;
        uint32_t dur = s->dur;
        if (dur < SEG_MIN_DUR_MS) dur = SEG_MIN_DUR_MS;
        if ((float)dur < need) { dur = (uint32_t)(need + 0.999f); m->clamp_mask |= (uint16_t)(1u << ji); }

        mseg_rt_t rt;
        rt.t0_ms  = base_t0 + s->t_start;
        rt.dur_ms = dur;
        rt.p0     = base_p0;
        rt.p1     = target;
        rt.easing = s->easing;
        push_seg(jr, &rt);

        if ((ji == 0 || ji == 1) && fabsf(delta) > 50.0f && n_head < SEG_MAX_N) head_idx[n_head++] = ji;
        if ((ji == 2 || ji == 3) && n_eye < SEG_MAX_N) eye_idx[n_eye++] = ji;
    }

    /* 眼睛先行：头段 t0 必须 ≥ 眼段最早 t0 + 80ms */
    if (n_head && n_eye) {
        uint32_t eye_t0 = 0xFFFFFFFFu;
        for (int e = 0; e < n_eye; e++) {
            joint_rt_t *jr = &m->j[eye_idx[e]];
            for (int k = 0; k < jr->count; k++) {
                uint32_t t0 = jr->q[(jr->head + k) % MSEGQ].t0_ms;
                if (t0 < eye_t0) eye_t0 = t0;
            }
        }
        for (int h = 0; h < n_head; h++) {
            joint_rt_t *jr = &m->j[head_idx[h]];
            for (int k = 0; k < jr->count; k++) {
                mseg_rt_t *sg = &jr->q[(jr->head + k) % MSEGQ];
                if (sg->t0_ms < eye_t0 + EYE_AHEAD_MS) {
                    sg->t0_ms = eye_t0 + EYE_AHEAD_MS;
                    m->eye_fix_mask |= (uint16_t)(1u << head_idx[h]);
                }
            }
        }
    }
    return 0;
}

void motion_home(motion_t *m, uint32_t now_ms, uint32_t dur_ms) {
    for (int i = 0; i < WALLE_NJ; i++) {
        const joint_cfg_t *cfg = &WALLE_JOINTS[i];
        joint_rt_t *jr = &m->j[i];
        jr->head = 0; jr->count = 0;
        float delta = (float)cfg->home - jr->pos;
        float need = fabsf(delta) * PEAK_FACTOR_SCURVE / (float)cfg->vmax * 1000.0f;
        if ((float)dur_ms < need) dur_ms = (uint32_t)(need + 0.999f);
        mseg_rt_t rt = { now_ms, dur_ms < SEG_MIN_DUR_MS ? SEG_MIN_DUR_MS : dur_ms,
                         jr->pos, (float)cfg->home, 1 };
        push_seg(jr, &rt);
    }
}

void motion_hold(motion_t *m) {
    m->mv_req[0] = m->mv_req[1] = 0.0f;
    m->mv_until[0] = m->mv_until[1] = 0;
    m->m[0].v_ref = 0.0f;
    m->m[1].v_ref = 0.0f;
    m->task.active = 0;
    m->braking = 0;
}

void motion_brake(motion_t *m) {
    m->mv_req[0] = m->mv_req[1] = 0.0f;
    m->mv_until[0] = m->mv_until[1] = 0;
    m->m[0].v_ref = 0.0f;
    m->m[1].v_ref = 0.0f;
    m->task.active = 0;
    m->braking = 1;
}

void motion_twist(motion_t *m, uint32_t now_ms, const twist_t *tw) {
    float cap = m->vcap > 0.0f ? m->vcap : MOTOR_VMAX_MMS;
    for (int i = 0; i < 2; i++) {
        float v = (float)(i ? tw->v_r : tw->v_l);
        if (v >  cap) v =  cap;
        if (v < -cap) v = -cap;
        m->mv_req[i]   = v;
        m->mv_until[i] = now_ms + tw->ttl_ms;
    }
    m->task.active = 0;
    m->braking = 0;
}

int motion_move(motion_t *m, uint32_t now_ms, const move_t *mv) {
    float cap = m->vcap > 0.0f ? m->vcap : m->vmax_mms;
    int pct = mv->speed_pct > 100 ? 100 : mv->speed_pct;
    float v = cap * (float)pct / 100.0f;
    uint32_t hold = mv->timeout_ms ? mv->timeout_ms : 300;   /* 无 timeout 按 TTL */
    m->braking = 0;
    m->task.active = 0;

    switch (mv->kind) {
    case 0:
        motion_hold(m);
        return 0;
    case 1: case 2: {
        float amt = fabsf((float)mv->amount) / 10.0f;            /* 0.1mm → mm */
        if (amt > (float)MOVE_MAX_MM) return -3;
        float s = (mv->kind == 1) ? v : -v;
        if (mv->kind == 2) {
            if (s < -REVERSE_VMAX_MMS) s = -REVERSE_VMAX_MMS;
            if (amt > (float)REVERSE_MAX_MM) return -3;
        }
        if (mv->amount) {
            m->task.active = 1; m->task.kind = 0;
            m->task.target = amt;
            m->task.dir = (s > 0) ? 1 : -1;
            m->task.vmax = fabsf(s);
            m->task.timeout_ms = mv->timeout_ms;
            m->task.t_start = now_ms;
            m->task.start_mm = m->x_mm;
        } else {
            m->mv_req[0] = m->mv_req[1] = s;
            m->mv_until[0] = m->mv_until[1] = now_ms + hold;
        }
        return 0;
    }
    case 3: case 4: {
        float s = (mv->kind == 3) ? v : -v;
        m->mv_req[0] = s * 0.35f;
        m->mv_req[1] = s;
        m->mv_until[0] = m->mv_until[1] = now_ms + hold;
        return 0;
    }
    case 5: case 6: {
        float w = (mv->kind == 5) ? v : -v;
        float lim = (float)SPIN_VMAX_DPS * WALLE_PI / 180.0f * m->track_gauge_mm * 0.5f;
        if (fabsf(w) > lim) w = (w > 0) ? lim : -lim;            /* 转向限 60°/s */
        if (mv->amount) {
            m->task.active = 1; m->task.kind = 1;
            m->task.target = fabsf((float)mv->amount) / 10.0f * WALLE_PI / 180.0f;
            m->task.dir = (w > 0) ? 1 : -1;
            m->task.vmax = fabsf(w);
            m->task.timeout_ms = mv->timeout_ms;
            m->task.t_start = now_ms;
            m->task.start_yaw = m->yaw_rad;
        } else {
            m->mv_req[0] = -w;
            m->mv_req[1] =  w;
            m->mv_until[0] = m->mv_until[1] = now_ms + hold;
        }
        return 0;
    }
    case 7:
        m->mv_req[0] = m->mv_req[1] = 40.0f;
        m->mv_until[0] = m->mv_until[1] = now_ms + hold;
        return 0;
    default:
        return -1;
    }
}

static float apply_motor(float v, float v_ref, float dt_s, uint8_t braking) {
    if (braking) {
        /* 短接制动：纯斜率（3 m/s²），不受一阶惯量影响 */
        float lim = MOTOR_BRAKE_MMS2 * dt_s;
        float nv = (v > 0) ? v - lim : v + lim;
        if (v > 0 && nv < 0) nv = 0;
        if (v < 0 && nv > 0) nv = 0;
        return nv;
    }
    float tau = 0.12f;
    float k = dt_s / tau;
    if (k > 1.0f) k = 1.0f;
    float nv = v + (v_ref - v) * k;
    float dv = nv - v;
    float lim = MOTOR_AMAX_MMS2 * dt_s;
    if (dv >  lim) dv =  lim;
    if (dv < -lim) dv = -lim;
    return v + dv;
}

void motion_step(motion_t *m, uint32_t now_ms, float dt_s) {
    /* --- 关节插补 --- */
    for (int i = 0; i < WALLE_NJ; i++) {
        joint_rt_t *jr = &m->j[i];
        while (jr->count > 0) {
            mseg_rt_t *sg = &jr->q[jr->head];
            if ((uint64_t)now_ms >= (uint64_t)sg->t0_ms + sg->dur_ms) {
                jr->pos = sg->p1;
                jr->head = (uint8_t)((jr->head + 1) % MSEGQ);
                jr->count--;
            } else break;
        }
        if (jr->count > 0) {
            mseg_rt_t *sg = &jr->q[jr->head];
            if ((uint64_t)now_ms >= sg->t0_ms) {
                float x = sg->dur_ms ? (float)(now_ms - sg->t0_ms) / (float)sg->dur_ms : 1.0f;
                jr->pos = sg->p0 + (sg->p1 - sg->p0) * ease(sg->easing, x);
            }
        }
        if (jr->pos < (float)WALLE_JOINTS[i].min) jr->pos = (float)WALLE_JOINTS[i].min;
        if (jr->pos > (float)WALLE_JOINTS[i].max) jr->pos = (float)WALLE_JOINTS[i].max;
    }

    /* --- 运动任务闭环（到点减速） --- */
    if (m->task.active) {
        if (m->task.timeout_ms && (now_ms - m->task.t_start) > m->task.timeout_ms) {
            m->m[0].v_ref = m->m[1].v_ref = 0.0f;
            m->braking = 1;
            m->task.active = 0;
        } else if (m->task.kind == 0) {
            float done = fabsf(m->x_mm - m->task.start_mm);
            float rem = m->task.target - done;
            if (rem <= 0.5f) {
                m->m[0].v_ref = m->m[1].v_ref = 0.0f;
                m->braking = 1;
                m->task.active = 0;
            } else {
                float vv = sqrtf(2.0f * MOTOR_AMAX_MMS2 * rem);
                if (vv > m->task.vmax) vv = m->task.vmax;
                m->m[0].v_ref = m->m[1].v_ref = vv * (float)m->task.dir;
            }
        } else if (m->task.kind == 1) {
            float done = fabsf(m->yaw_rad - m->task.start_yaw);
            float rem = m->task.target - done;
            if (rem <= 0.01f) {
                m->m[0].v_ref = m->m[1].v_ref = 0.0f;
                m->braking = 1;
                m->task.active = 0;
            } else {
                float vv = m->task.vmax;
                if (vv * vv / (2.0f * MOTOR_AMAX_MMS2) > rem) vv = sqrtf(2.0f * MOTOR_AMAX_MMS2 * rem);
                m->m[0].v_ref = -vv * (float)m->task.dir;
                m->m[1].v_ref =  vv * (float)m->task.dir;
            }
        }
    }

    /* --- 速度关键帧（I3 v1.1 的 M1/M2 段，task 优先） --- */
    if (!m->task.active) {
        for (int i = 0; i < 2; i++) {
            if (m->mv_until[i] && (int32_t)(m->mv_until[i] - now_ms) > 0)
                m->m[i].v_ref = m->mv_req[i];
            else {
                m->m[i].v_ref = 0.0f;
                m->mv_req[i] = 0.0f;
                m->mv_until[i] = 0;
            }
        }
    }

    /* --- 电机积分 --- */
    m->m[0].v = apply_motor(m->m[0].v, m->m[0].v_ref, dt_s, m->braking);
    m->m[1].v = apply_motor(m->m[1].v, m->m[1].v_ref, dt_s, m->braking);
    if (m->braking && fabsf(m->m[0].v) < 0.5f && fabsf(m->m[1].v) < 0.5f) m->braking = 0;

    float ds = (m->m[0].v + m->m[1].v) * 0.5f * dt_s;
    m->x_mm += ds;
    m->m[0].dist_mm += m->m[0].v * dt_s;
    m->m[1].dist_mm += m->m[1].v * dt_s;
    m->yaw_rad += (m->m[1].v - m->m[0].v) / m->track_gauge_mm * dt_s;
}

int32_t motion_pos01(const motion_t *m, int idx) {
    if (idx < 0 || idx >= WALLE_NJ) return 0;
    return (int32_t)lroundf(m->j[idx].pos);
}

int32_t motion_tick_servo(motion_t *m, int idx) { return motion_pos01(m, idx); }

int motion_busy(const motion_t *m) {
    for (int i = 0; i < WALLE_NJ; i++) if (m->j[i].count) return 1;
    if (m->task.active) return 1;
    if (fabsf(m->m[0].v) > 1.0f || fabsf(m->m[1].v) > 1.0f) return 1;
    return 0;
}
