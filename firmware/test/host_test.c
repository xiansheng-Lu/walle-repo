/**
 * @file host_test.c
 * @brief 主机侧单元/集成测试：协议 + 状态机 + 运动限幅 + 防跌落。
 *        不依赖 ESP-IDF，也不需要硬件。构建：make -C test
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

#include "../core/robot.h"
#include "../core/proto.h"
#include "../core/motion.h"
#include "../core/safety.h"
#include "../core/commands.h"

static int g_pass, g_fail;
static const char *g_case = "";

#define CHECK(cond, ...) do {                                    \
    if (cond) { g_pass++; }                                      \
    else { g_fail++; printf("  FAIL [%s] ", g_case);             \
           printf(__VA_ARGS__); printf("\n"); }                  \
} while (0)

#define CHECK_EQ(a, b) CHECK((long)(a) == (long)(b), "%s=%ld 期望 %ld", #a, (long)(a), (long)(b))

/* ---------------- 仿真壳 ---------------- */
typedef struct {
    robot_t r;
    uint32_t t;
    uint16_t seq;
    float edge_ahead, edge_behind, edge0;
    uint32_t n_state, n_event, n_fault, n_ack, n_preset;
    uint8_t  last_preset_up[4];
    uint8_t  last_ack_status;
    uint8_t  estop;
    /* 固定传感器（规则/互检测试用） */
    uint8_t  use_fix;
    uint16_t fix_tof[3];
    uint8_t  fix_ir[WALLE_NIR];
    uint8_t  last_ev_code, last_ev_arg;
    uint16_t last_fault;
} sim_t;

static void sim_feed_rx(sim_t *s, const uint8_t *b, size_t n) {
    robot_rx(&s->r, b, n, s->t);
    s->r.now_ms = s->t;
}

static void sim_send(sim_t *s, uint8_t type, const void *pl, uint16_t len) {
    uint8_t buf[PROTO_MAX_PAYLOAD + PROTO_OVERHEAD];
    size_t n = proto_encode(type, s->seq++, pl, len, buf, sizeof(buf));
    sim_feed_rx(s, buf, n);
}

static void sim_hb(sim_t *s) { uint8_t p[4] = { 0x03, 0, 0x2C, 0x01 }; sim_send(s, PT_HEARTBEAT, p, 4); }

static void sim_arm(sim_t *s) { uint8_t p[2] = { 0xA5, 0x03 }; sim_send(s, PT_ARM, p, 2); }

static void sim_sensors(sim_t *s) {
    sensors_t sen;
    memset(&sen, 0, sizeof(sen));
    if (s->use_fix) {
        for (int i = 0; i < 3; i++) sen.tof[i] = s->fix_tof[i];
        for (int i = 0; i < WALLE_NIR; i++) sen.ir[i] = s->fix_ir[i];
    } else {
        /* 台面上：斜距 r=66.25；越过光斑（前缘前 42mm）后无回波 */
        uint16_t f = (s->edge_ahead > (float)EDGE_LOOKAHEAD_MM) ? 66u : 700u;
        uint16_t b = (s->edge_behind > (float)EDGE_LOOKAHEAD_MM) ? 66u : 700u;
        sen.tof[0] = f; sen.tof[1] = f; sen.tof[2] = b;
        for (int i = 0; i < WALLE_NIR; i++) sen.ir[i] = 1;
        if (s->edge_ahead <= 8.0f)  { sen.ir[0] = 0; sen.ir[1] = 0; sen.ir[4] = 0; }
        if (s->edge_behind <= 8.0f) { sen.ir[2] = 0; sen.ir[3] = 0; }
    }
    sen.acc[0] = 0; sen.acc[1] = 0; sen.acc[2] = 1000;
    sen.gyro[0] = sen.gyro[1] = 0; sen.gyro[2] = 0;
    sen.vbat_mv = 3900; sen.soc = 96; sen.ibat_ma = 300;
    sen.estop_no = s->estop;
    robot_sensors(&s->r, &sen, s->t);
}

static void drain(sim_t *s) {
    uint8_t buf[1024];
    size_t n;
    while ((n = robot_tx_pop(&s->r, buf, sizeof(buf))) > 0) {
        frame_t f[8];
        proto_dec_t d;
        proto_dec_init(&d);
        int c = proto_dec_feed(&d, buf, n, f, 8);
        for (int i = 0; i < c; i++) {
            if (f[i].type == PT_STATE) s->n_state++;
            else if (f[i].type == PT_EVENT) {
                s->n_event++;
                if (f[i].len >= 2) { s->last_ev_code = f[i].payload[0]; s->last_ev_arg = f[i].payload[1]; }
            }
            else if (f[i].type == PT_FAULT) {
                s->n_fault++;
                s->last_fault = (uint16_t)(f[i].payload[0] | (f[i].payload[1] << 8));
            }
            else if (f[i].type == PT_ACK) { s->n_ack++; s->last_ack_status = f[i].payload[3]; }
            else if (f[i].type == PT_CMD_WORD) { /* counted */ }
            else if (f[i].type == PT_TABLE_PRESET && f[i].len >= 4) {
                s->n_preset++;
                memcpy(s->last_preset_up, f[i].payload, 4);
            }
        }
    }
}

static void sim_step(sim_t *s, int ms) {
    for (int i = 0; i < ms; i += 5) {
        s->t += 5;
        sim_sensors(s);
        robot_tick(&s->r, s->t);
        if (!s->use_fix) {
            /* 用里程更新"到桌沿距离" */
            s->edge_ahead  = s->edge0 - s->r.mo.x_mm;
            s->edge_behind = s->edge0 + s->r.mo.x_mm;
        }
        drain(s);
    }
}

static void sim_init(sim_t *s) {
    memset(s, 0, sizeof(*s));
    robot_init(&s->r, 0);
    s->t = 0; s->seq = 1;
    s->edge_ahead = 320.0f; s->edge_behind = 320.0f; s->edge0 = 320.0f;
}

/* 固定传感器：5 路下视全绿 + 3 颗 ToF 同值 */
static void sim_fix(sim_t *s, uint16_t r, int ground) {
    s->use_fix = 1;
    for (int i = 0; i < 3; i++) s->fix_tof[i] = r;
    for (int i = 0; i < WALLE_NIR; i++) s->fix_ir[i] = (uint8_t)(ground ? 1 : 0);
}

/** 自检 + r_ref 5 点中位数学习（600ms/点） */
static void sim_boot_ref(sim_t *s, uint16_t r) {
    sim_init(s);
    sim_fix(s, r, 1);
    sim_step(s, 3000);
}

/** 带心跳的长跑（deadman 300ms，必须每 ≤100ms 发一次） */
static void sim_run(sim_t *s, int ms) {
    for (int i = 0; i < ms; i += 100) { sim_hb(s); sim_step(s, 100); }
}

/* ---------------- 协议测试 ---------------- */
static void t_crc(void) {
    g_case = "crc";
    const char *v = "123456789";
    CHECK_EQ(proto_crc16((const uint8_t *)v, 9), 0x29B1);
}

static void t_roundtrip(void) {
    g_case = "roundtrip";
    uint8_t pl[64];
    uint16_t len;
    for (int i = 0; i < 64; i++) pl[i] = (uint8_t)i;
    len = 16;

    uint8_t buf[256];
    size_t n = proto_encode(PT_MOVE, 42, pl, len, buf, sizeof(buf));
    CHECK_EQ(n, 8 + len + 2);
    CHECK_EQ(buf[0], 0xAA); CHECK_EQ(buf[1], 0x55);
    CHECK_EQ(buf[2], WALLE_PROTO_VER); CHECK_EQ(buf[3], PT_MOVE);
    CHECK_EQ(buf[4] | (buf[5] << 8), 42);
    CHECK_EQ(buf[6] | (buf[7] << 8), 16);

    proto_dec_t d; frame_t f[4];
    proto_dec_init(&d);
    int c = proto_dec_feed(&d, buf, n, f, 4);
    CHECK_EQ(c, 1);
    CHECK_EQ(f[0].type, PT_MOVE);
    CHECK_EQ(f[0].seq, 42);
    CHECK(memcmp(f[0].payload, pl, 16) == 0, "载荷不一致");
    CHECK_EQ(d.stat_ok, 1);
}

static void t_resync(void) {
    g_case = "resync";
    uint8_t junk[5] = { 0x00, 0xFF, 0xAA, 0x11, 0x22 };
    uint8_t pl[2] = { 0xA5, 0x03 };
    uint8_t fr[32];
    size_t n = proto_encode(PT_ARM, 1, pl, 2, fr, sizeof(fr));
    uint8_t stream[64];
    memcpy(stream, junk, 5);
    memcpy(stream + 5, fr, n);
    proto_dec_t d; frame_t f[4];
    proto_dec_init(&d);
    int c = proto_dec_feed(&d, stream, 5 + n, f, 4);
    CHECK_EQ(c, 1);
    CHECK_EQ(f[0].type, PT_ARM);
    CHECK(d.stat_dropped > 0, "应记录丢弃字节");
}

static void t_crc_err(void) {
    g_case = "crc_err";
    uint8_t pl[7] = { 1, 50, 0xE8, 0x03, 0xB8, 0x0B, 0 };
    uint8_t buf[32];
    size_t n = proto_encode(PT_MOVE, 3, pl, 7, buf, sizeof(buf));
    buf[n - 1] ^= 0xFF;
    proto_dec_t d; frame_t f[2];
    proto_dec_init(&d);
    int c = proto_dec_feed(&d, buf, n, f, 2);
    CHECK_EQ(c, 0);
    CHECK_EQ(d.stat_crc_err, 1);
}

static void t_seq_regress(void) {
    g_case = "seq";
    uint8_t pl[2] = { 0xA5, 0x03 };
    uint8_t b1[32], b2[32];
    size_t n1 = proto_encode(PT_ARM, 100, pl, 2, b1, sizeof(b1));
    size_t n2 = proto_encode(PT_ARM, 99, pl, 2, b2, sizeof(b2));
    proto_dec_t d; frame_t f[4];
    proto_dec_init(&d);
    CHECK_EQ(proto_dec_feed(&d, b1, n1, f, 4), 1);
    CHECK_EQ(proto_dec_feed(&d, b2, n2, f, 4), 0);   /* 回退被丢 */
    CHECK(d.stat_seq >= 1, "应统计序号回退");
}

/* 金样本：与 tools/fake_mcu 生成的 70B STATE 逐字节一致（I2 v1.2） */
static const uint8_t GOLDEN_STATE[70] = {
    0x40,0xE2,0x01,0x00,0xD8,0x0E,0x4D,0x21,0xA2,0xFE,0x00,0x00,0x64,0x00,0xCE,0xFF,
    0x32,0x00,0x14,0x00,0x14,0x00,0xBE,0x00,0xBE,0x00,0x64,0x00,0x65,0x00,0x96,0x00,
    0xA0,0x00,0x3D,0x00,0x3E,0x00,0x3F,0x00,0x17,0x03,0x02,0x3D,0x42,0x01,0x00,0x00,
    0x00,0x00,0x00,0x00,0xE8,0x03,0x00,0x00,0x00,0x00,0x0C,0x00,0x04,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00
};

static void t_state_layout(void) {
    g_case = "state70";
    state_t s;
    memset(&s, 0, sizeof(s));
    s.ts_us = 123456; s.vbat_mv = 3800; s.soc = 77; s.flags = 0x21; s.ibat_ma = -350;
    int16_t j[8] = { 0, 100, -50, 50, 20, 20, 190, 190 };
    memcpy(s.joint, j, sizeof(j));
    s.rpm[0] = 100; s.rpm[1] = 101;
    s.ma[0] = 150; s.ma[1] = 160;
    s.tof[0] = 61; s.tof[1] = 62; s.tof_rear = 63;
    s.ir_mask = 0x17; s.filler_ver = 3; s.table_preset = 2;
    s.tof_min_mm = 61; s.tof_ref_mm = 66; s.fwd_burst = 1;
    int16_t imu[6] = { 0, 0, 1000, 0, 0, 12 };
    memcpy(s.imu, imu, sizeof(imu));
    s.state = 4; s.degrade = 0; s.fault_flags = 0; s.fault_count = 0;

    uint8_t out[80];
    size_t n = proto_pack_state(&s, out, sizeof(out));
    CHECK_EQ(n, 70);
    CHECK(memcmp(out, GOLDEN_STATE, 70) == 0, "与 fake_mcu 金样本不一致");

    state_t back;
    CHECK_EQ(proto_parse_state(GOLDEN_STATE, 70, &back), 0);
    CHECK_EQ(back.vbat_mv, 3800);
    CHECK_EQ(back.soc, 77);
    CHECK_EQ(back.joint[7], 190);
    CHECK_EQ(back.tof_rear, 63);
    CHECK_EQ(back.ir_mask, 0x17);
    CHECK_EQ(back.filler_ver, 3);
    CHECK_EQ(back.table_preset, 2);
    CHECK_EQ(back.tof_min_mm, 61);
    CHECK_EQ(back.tof_ref_mm, 66);
    CHECK_EQ(back.fwd_burst, 1);
    CHECK_EQ(back.rsvd[0], 0);
    CHECK_EQ(back.state, 4);
    CHECK_EQ(back.fault_count, 0);
    /* 偏移断言：40~45 的语义不能串位 */
    CHECK_EQ(GOLDEN_STATE[43], 61);
    CHECK_EQ(GOLDEN_STATE[44], 66);
    CHECK_EQ(GOLDEN_STATE[45], 1);
    CHECK_EQ(GOLDEN_STATE[46], 0);
    CHECK_EQ(GOLDEN_STATE[47], 0);
}

/* ---------------- 状态机 / 运动 ---------------- */
static void t_arm_gate(void) {
    g_case = "arm_gate";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    move_t mv = { 1, 100, 1500, 3000, 0 };            /* 150mm，≤200mm 上限 */
    sim_send(&s, PT_MOVE, &mv, 7);
    sim_step(&s, 800);
    CHECK(fabsf(s.r.mo.x_mm) < 0.5f, "未 ARM 却动了 x=%.2f", s.r.mo.x_mm);

    sim_arm(&s); sim_hb(&s);
    sim_send(&s, PT_MOVE, &mv, 7);
    for (int i = 0; i < 400; i++) { if (i % 20 == 0) sim_hb(&s); sim_step(&s, 5); }
    CHECK(s.r.mo.x_mm > 130.0f && s.r.mo.x_mm < 160.0f,
          "ARM 后应走 ~150mm，实际 %.1f", s.r.mo.x_mm);
}

static void t_speed_clamp(void) {
    g_case = "speed_clamp";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);

    mscript_t sc; memset(&sc, 0, sizeof(sc));
    sc.n_seg = 1; sc.priority = 50; sc.transition_ms = 80;
    sc.seg[0].joint_id = 1; sc.seg[0].to = 800; sc.seg[0].t_start = 0;
    sc.seg[0].dur = 100; sc.seg[0].easing = 1;
    uint8_t pl[64];
    /* 手写编码 0x01 载荷 */
    memset(pl, 0, sizeof(pl));
    pl[0] = 1; pl[1] = 0; pl[2] = 50; pl[3] = 0;
    pl[6] = 0x01;               /* hash 低位，仅日志用 */
    pl[10] = 80;                /* transition_ms */
    pl[12] = 1;                 /* counter */
    uint8_t *sg = pl + 14;
    sg[0] = 1; sg[1] = 0;
    sg[2] = 800 & 0xFF; sg[3] = 800 >> 8;
    sg[4] = 0; sg[5] = 0;
    sg[6] = 100; sg[7] = 0;
    sg[8] = 1;
    sim_send(&s, PT_MOTION_SCRIPT, pl, 24);

    float prev = (float)motion_pos01(&s.r.mo, 0);
    float vmax_seen = 0.0f;
    for (int i = 0; i < 400; i++) {
        sim_step(&s, 5);
        float cur = (float)motion_pos01(&s.r.mo, 0);
        float rate = fabsf(cur - prev) / 0.005f;   /* 0.1单位/秒 */
        if (rate > vmax_seen) vmax_seen = rate;
        prev = cur;
    }
    CHECK(vmax_seen <= (float)WALLE_JOINTS[0].vmax * 1.05f,
          "J1 峰值 %0.f 超上限 %d", vmax_seen, WALLE_JOINTS[0].vmax);
    CHECK(fabsf(prev) <= 771.0f, "J1 超出软限位 %.1f", prev);
    CHECK(s.n_event > 0, "应上报 clamped 事件");
}

static void t_eye_ahead(void) {
    g_case = "eye_ahead";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);

    mscript_t sc; memset(&sc, 0, sizeof(sc));
    uint8_t pl[64]; memset(pl, 0, sizeof(pl));
    pl[0] = 3; pl[2] = 50; pl[10] = 80; pl[12] = 1;
    uint8_t *sg = pl + 14;
    /* J1 头 40°，从 t=0 开始 */
    sg[0] = 1; sg[1] = 0; sg[2] = 400 & 0xFF; sg[3] = 1; sg[4] = 0; sg[5] = 0;
    sg[6] = 200; sg[7] = 0; sg[8] = 1;
    /* J3 眼 10°，也从 t=0 */
    sg += 10;
    sg[0] = 3; sg[1] = 0; sg[2] = 100; sg[3] = 0; sg[4] = 0; sg[5] = 0;
    sg[6] = 150; sg[7] = 0; sg[8] = 1;
    /* J4 眼 10° */
    sg += 10;
    sg[0] = 4; sg[1] = 0; sg[2] = 100; sg[3] = 0; sg[4] = 0; sg[5] = 0;
    sg[6] = 150; sg[7] = 0; sg[8] = 1;
    sim_send(&s, PT_MOTION_SCRIPT, pl, 14 + 30);

    uint32_t t_head = s.r.mo.j[0].q[s.r.mo.j[0].head].t0_ms;
    uint32_t t_eye  = s.r.mo.j[2].q[s.r.mo.j[2].head].t0_ms;
    CHECK(t_head >= t_eye + EYE_AHEAD_MS, "头 %u 未晚于眼 %u +80ms", t_head, t_eye);
}

static void t_edge_forward(void) {
    g_case = "edge_fwd";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);
    move_t mv = { 1, 100, 0, 8000, 0 };
    sim_send(&s, PT_MOVE, &mv, 7);
    for (int i = 0; i < 4000 && s.r.sf.state != RS_EDGE_STOP; i++) {
        if (i % 20 == 0) sim_hb(&s);
        sim_step(&s, 5);
    }
    CHECK_EQ(s.r.sf.state, RS_EDGE_STOP);
    CHECK(s.edge_ahead >= (float)EDGE_STOP_MM,
          "停车后距桌沿 %.1fmm < %dmm", s.edge_ahead, EDGE_STOP_MM);
    printf("    edge_fwd: 停在距桌沿 %.1f mm，采到 %u 帧 STATE\n", s.edge_ahead, s.n_state);
    /* v3.2：规则3（无目标）23ms 只报 EVENT(0x51) arg=3，FAULT 要等 900ms 长窗 */
    CHECK_EQ(s.last_ev_arg, EDGE_R_TOF_INVALID);
    CHECK_EQ(s.n_fault, 0);
}

static void t_edge_reverse(void) {
    g_case = "edge_rev";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);
    move_t mv = { 2, 100, 0, 8000, 0 };
    sim_send(&s, PT_MOVE, &mv, 7);
    for (int i = 0; i < 4000 && s.r.sf.state != RS_EDGE_STOP; i++) {
        if (i % 20 == 0) sim_hb(&s);
        sim_step(&s, 5);
    }
    CHECK_EQ(s.r.sf.state, RS_EDGE_STOP);
    CHECK(s.edge_behind >= (float)EDGE_STOP_MM,
          "倒车停车后距桌沿 %.1fmm < %dmm", s.edge_behind, EDGE_STOP_MM);
    printf("    edge_rev: 停在距桌沿 %.1f mm\n", s.edge_behind);
}

static void t_deadman(void) {
    g_case = "deadman";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);
    move_t mv = { 1, 80, 0, 8000, 0 };
    sim_send(&s, PT_MOVE, &mv, 7);
    sim_step(&s, 200);
    float v_before = fabsf(s.r.mo.m[0].v);
    sim_step(&s, 400);          /* 不再发心跳 */
    CHECK(v_before > 10.0f, "先要有速度");
    CHECK(fabsf(s.r.mo.m[0].v) < 1.0f, "心跳丢失后未停车 v=%.1f", s.r.mo.m[0].v);
    CHECK(!s.r.sf.armed, "deadman 后应取消 armed");
}

static void t_estop(void) {
    g_case = "estop";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);
    s.estop = 1;
    sim_step(&s, 50);
    CHECK_EQ(s.r.sf.state, RS_ESTOP);
    CHECK(s.r.sf.estop_latched, "应锁存");
    sim_step(&s, 50);
    s.n_ack = 0;
    sim_arm(&s);
    sim_step(&s, 10);
    CHECK_EQ(s.last_ack_status, 2);       /* 急停中 ARM 必须被拒 */
    CHECK(!s.r.sf.armed, "急停中不许 armed");
    s.estop = 0;
    sim_step(&s, 100);
    CHECK_EQ(s.r.sf.state, RS_ESTOP);      /* 释放后仍锁存 */
}

static void t_stall(void) {
    g_case = "stall";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);
    move_t mv = { 1, 100, 0, 8000, 0 };
    sim_send(&s, PT_MOVE, &mv, 7);
    for (int i = 0; i < 100; i++) {
        if (i % 20 == 0) sim_hb(&s);
        sim_step(&s, 5);
        s.r.mo.m[0].v = 0.0f;             /* 强制堵转 */
        s.r.mo.m[1].v = 0.0f;
    }
    CHECK_EQ(s.r.sf.state, RS_FAULT);
    CHECK(s.r.sf.fault_flags == F_MOTOR_STALL, "故障码应为 stall，实际 0x%04X", s.r.sf.fault_flags);
}

static void t_state_rate(void) {
    g_case = "state_rate";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    s.n_state = 0;
    sim_step(&s, 1000);
    CHECK(s.n_state >= 19 && s.n_state <= 21, "1s 内 STATE=%u，应为 20", s.n_state);
}

static void t_cmd_precond(void) {
    g_case = "cmd";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);

    CHECK_EQ(robot_cmd_word(&s.r, 5, 90, s.t), 0);        /* 停下：无前置 */
    CHECK_EQ(robot_cmd_word(&s.r, 3, 90, s.t), 0);        /* 看看我 */
    CHECK_EQ(robot_cmd_word(&s.r, 8, 80, s.t), -3);       /* 你好：置信度不足 */
    CHECK_EQ(robot_cmd_word(&s.r, 9, 90, s.t), -1);       /* 越界 */

    /* 一只角红外失地 → 转一圈必须被拒 */
    sensors_t sen = s.r.sen;
    sen.ir[0] = 0;
    robot_sensors(&s.r, &sen, s.t);
    CHECK_EQ(robot_cmd_word(&s.r, 2, 90, s.t), -2);
    /* 但"停下"仍可用 */
    CHECK_EQ(robot_cmd_word(&s.r, 5, 90, s.t), 0);
}

static void t_l4_on_crc_burst(void) {
    g_case = "l4";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);
    /* 连续 5 个 CRC 错包 */
    for (int i = 0; i < 5; i++) {
        uint8_t b[16];
        size_t n = proto_encode(PT_HEARTBEAT, (uint16_t)(500 + i), "xx", 2, b, sizeof(b));
        b[n - 1] ^= 0xFF;
        sim_feed_rx(&s, b, n);
    }
    sim_step(&s, 50);
    CHECK_EQ(s.r.sf.state, RS_L4);
    CHECK(!s.r.sf.armed, "L4 后应取消 armed");
}

/* ---------------- I2/I3/I1 v1.1 新增用例 ---------------- */

/* ---------------- I1/I2 v1.2：五条判据 + r_ref 学习 ---------------- */

static void t_ref_learn(void) {
    g_case = "ref_learn";
    sim_t s; sim_init(&s);
    sim_fix(&s, 66, 1);
    sim_step(&s, 1400);
    CHECK(!(s.r.sf.ref_learned & 0x07), "1.4s 内不应学完");
    CHECK_EQ(s.r.sf.tof_ref[0], 0);
    CHECK(s.r.ref_dirty == 0, "未学完不应请求写 NVS");
    sim_step(&s, 1800);
    CHECK_EQ(s.r.sf.ref_learned & 0x07, 0x07);
    CHECK_EQ(s.r.sf.tof_ref[0], 66);
    CHECK_EQ(s.r.sf.tof_ref[1], 66);
    CHECK_EQ(s.r.sf.tof_ref[2], 66);
    CHECK(s.r.ref_dirty == 1, "学完应请求写 NVS");

    /* 中位数：5 点里 2 个离群也不影响 */
    sim_t m; sim_init(&m);
    m.use_fix = 1;
    for (int i = 0; i < WALLE_NIR; i++) m.fix_ir[i] = 1;
    uint16_t pts[5] = { 66, 66, 200, 66, 41 };
    for (int k = 0; k < 5; k++) {
        for (int i = 0; i < 3; i++) m.fix_tof[i] = pts[k];
        sim_step(&m, 600);
    }
    CHECK_EQ(m.r.sf.tof_ref[0], 66);          /* 排序后中位数 = 66 */

    /* NVS 回灌：不再学习 */
    sim_t n; sim_init(&n);
    uint16_t ref[3] = { 70, 70, 70 };
    robot_set_ref(&n.r, ref);
    sim_fix(&n, 66, 1);
    sim_step(&n, 1400);
    CHECK_EQ(n.r.sf.ref_learned & 0x07, 0x07);
    CHECK_EQ(n.r.sf.tof_ref[0], 70);
}

static void t_rule_rise(void) {
    g_case = "rule1_rise";
    sim_t s; sim_boot_ref(&s, 66);
    sim_arm(&s); sim_hb(&s);
    for (int i = 0; i < 3; i++) s.fix_tof[i] = 110;      /* Δr=+44 > +40 */
    sim_run(&s, 100);
    CHECK_EQ(s.r.sf.state, RS_EDGE_STOP);
    CHECK_EQ(s.r.sf.edge_reason, EDGE_R_TOF_RISE);
    CHECK_EQ(s.last_fault, F_EDGE_FL);
    CHECK_EQ(s.last_ev_arg, EDGE_R_TOF_RISE);
    printf("    rule1: Δr=%d → EDGE_STOP\n", 110 - 66);
    /* 条件仍在时不允许 ARM（正压在边缘上） */
    sim_arm(&s); sim_hb(&s);
    sim_step(&s, 20);
    CHECK_EQ(s.last_ack_status, 2);
    /* 恢复台面读数 → 允许 ARM；锁存已解，但规则3 的前向禁行仍在（见 rule3） */
    for (int i = 0; i < 3; i++) s.fix_tof[i] = 66;
    sim_run(&s, 1600);
    CHECK_EQ(s.r.sf.state, RS_HOLD);
    sim_arm(&s); sim_hb(&s);
    sim_step(&s, 20);
    CHECK(s.r.sf.armed, "恢复台面后应允许 ARM");
    CHECK_EQ(s.last_ack_status, 0);
}

static void t_rule_abs(void) {
    g_case = "rule2_abs";
    sim_t s; sim_boot_ref(&s, 115);       /* r_ref=115 < 120 */
    sim_arm(&s); sim_hb(&s);
    for (int i = 0; i < 3; i++) s.fix_tof[i] = 155;      /* 155>150 且 Δr=40（不 >40） */
    sim_run(&s, 100);
    CHECK_EQ(s.r.sf.state, RS_EDGE_STOP);
    CHECK_EQ(s.r.sf.edge_reason, EDGE_R_TOF_ABS);
}

static void t_rule_invalid(void) {
    g_case = "rule3_invalid";
    /* 后向 ToF 无效：唇口互检不覆盖后向，规则3 直接生效 */
    sim_t s; sim_boot_ref(&s, 66);
    sim_arm(&s); sim_hb(&s);
    s.fix_tof[2] = 700;
    sim_run(&s, 100);
    CHECK_EQ(s.r.sf.state, RS_EDGE_STOP);
    CHECK_EQ(s.r.sf.edge_reason, EDGE_R_TOF_INVALID);
    CHECK_EQ(s.last_ev_arg, EDGE_R_TOF_INVALID);
    CHECK_EQ(s.r.sf.ban_mask, SABAN_REAR);
    /* 恢复 → 后退禁行仍生效（断电才清，转向无条件解） */
    s.fix_tof[2] = 66;
    sim_run(&s, 1600);
    sim_arm(&s); sim_hb(&s);
    sim_step(&s, 20);
    float x0 = s.r.mo.x_mm;
    move_t bk = { 2, 40, 300, 3000, 0 };
    sim_send(&s, PT_MOVE, &bk, 7);
    sim_run(&s, 300);
    CHECK(fabsf(s.r.mo.x_mm - x0) < 10.0f, "禁方向仍能后退 %.1f", s.r.mo.x_mm - x0);
    /* 前进不受影响 */
    move_t fw = { 1, 50, 500, 3000, 0 };
    sim_send(&s, PT_MOVE, &fw, 7);
    sim_run(&s, 1200);
    CHECK(s.r.mo.x_mm - x0 > 15.0f, "前向应正常 %.1f", s.r.mo.x_mm - x0);
}

static void t_rule_obstacle(void) {
    g_case = "rule4_obstacle";
    sim_t s; sim_boot_ref(&s, 90);
    sim_arm(&s); sim_hb(&s);
    for (int i = 0; i < 3; i++) s.fix_tof[i] = 45;       /* Δr=-45 < -40 */
    sim_run(&s, 100);
    CHECK(s.r.sf.state != RS_EDGE_STOP && s.r.sf.state != RS_FAULT,
          "障碍不应进 EDGE_STOP/FAULT（不锁存）state=%d", s.r.sf.state);
    CHECK_EQ(s.last_ev_arg, EDGE_R_OBSTACLE);
    CHECK_EQ(s.last_ev_code, EV_EDGE_WARN);
    CHECK(s.r.sf.armed, "障碍停车不取消 armed");
    CHECK(s.r.sf.edge_active, "障碍存在时 edge_active=1");
    /* 障碍还在时前进被拒，但不需要重新 ARM */
    float x0 = s.r.mo.x_mm;
    move_t fw = { 1, 50, 500, 3000, 0 };
    sim_send(&s, PT_MOVE, &fw, 7);
    sim_run(&s, 300);
    CHECK(fabsf(s.r.mo.x_mm - x0) < 10.0f, "障碍未消失应拒绝前进 %.1f", s.r.mo.x_mm - x0);
    /* 拿开障碍 → 不重新 ARM 也能继续 */
    for (int i = 0; i < 3; i++) s.fix_tof[i] = 90;
    sim_run(&s, 100);
    sim_send(&s, PT_MOVE, &fw, 7);
    sim_run(&s, 800);
    CHECK(s.r.mo.x_mm - x0 > 25.0f, "障碍消失后可续行 %.1f", s.r.mo.x_mm - x0);
}

static void t_lip_interlock(void) {
    g_case = "lip_0206";
    /* A：唇口无地面但 ToF 仍标称 → 23ms 只停（TCRT 否决），900ms 才报 0x0206 */
    sim_t s; sim_boot_ref(&s, 66);
    sim_arm(&s); sim_hb(&s);
    s.fix_ir[WALLE_NLIP] = 0;
    sim_run(&s, 200);
    CHECK_EQ(s.r.sf.state, RS_EDGE_STOP);        /* 停车在 23ms（实际 3ms） */
    CHECK(s.last_fault != F_EDGE_SENSOR, "900ms 前不许报 0x0206");
    sim_run(&s, 900);
    CHECK_EQ(s.r.sf.state, RS_FAULT);            /* 900ms 窗口满 → 0x0206 */
    CHECK_EQ(s.last_fault, F_EDGE_SENSOR);
    CHECK_EQ(s.r.sf.lip_latched, 1);
    CHECK(s.r.sf.ban_hw_mask & (SABAN_FWD_L | SABAN_FWD_R), "硬件型禁行");
    /* 人工 ARM 无效：只能断电或重跑自检且该路恢复 */
    sim_arm(&s); sim_hb(&s);
    sim_step(&s, 20);
    CHECK_EQ(s.last_ack_status, 2);
    CHECK_EQ(s.r.sf.state, RS_FAULT);
    /* 唇口恢复 + 0x07 重跑自检 → 通过则清 0x0206 与该路禁行 */
    s.fix_ir[WALLE_NLIP] = 1;
    sim_step(&s, 100);
    uint8_t pl[8] = { PRESET_AUTO, 20, 0, 40, 110, 0x0B, 0, 0 };
    sim_send(&s, PT_TABLE_PRESET, pl, 8);
    sim_run(&s, 400);
    CHECK_EQ(s.r.sf.state, RS_HOLD);
    CHECK_EQ(s.r.sf.fault_flags, 0);
    CHECK_EQ(s.r.sf.ban_hw_mask, 0);
    CHECK_EQ(s.r.sf.hw_lip, 0);
    sim_arm(&s); sim_hb(&s);
    sim_step(&s, 20);
    CHECK_EQ(s.last_ack_status, 0);

    /* B：唇口有地面但两颗前 ToF 都无目标 → 900ms 报 0x0206 + 前向禁行 */
    sim_t b; sim_boot_ref(&b, 66);
    sim_arm(&b); sim_hb(&b);
    b.fix_tof[0] = 700; b.fix_tof[1] = 700;
    sim_run(&b, 200);
    CHECK_EQ(b.r.sf.state, RS_EDGE_STOP);        /* 规则3：只停车 */
    CHECK_EQ(b.n_fault, 0);
    sim_run(&b, 900);
    CHECK_EQ(b.r.sf.state, RS_FAULT);
    CHECK_EQ(b.last_fault, F_EDGE_SENSOR);
    CHECK_EQ(b.r.sf.lip_latched, 2);
    CHECK(b.r.sf.ban_hw_mask & (SABAN_FWD_L | SABAN_FWD_R), "该方向禁行");
    /* 转向解不掉硬件型禁行 */
    move_t sp = { 5, 60, 900, 3000, 1 };
    sim_send(&b, PT_MOVE, &sp, 7);
    sim_run(&b, 1500);
    CHECK(b.r.sf.ban_hw_mask & (SABAN_FWD_L | SABAN_FWD_R), "转向后硬件型禁行仍在");
    /* 该路仍未恢复 → 重跑自检不通过，故障与禁行都保留 */
    sim_send(&b, PT_TABLE_PRESET, pl, 8);
    sim_run(&b, 400);
    CHECK_EQ(b.r.sf.state, RS_FAULT);
    CHECK_EQ(b.last_ev_code, EV_SELFTEST_FAIL);
    CHECK_EQ(b.r.sf.ban_hw_mask & (SABAN_FWD_L | SABAN_FWD_R), 0x03);
    /* 该路恢复后再重跑自检 → 清 */
    b.fix_tof[0] = 66; b.fix_tof[1] = 66;
    b.r.sf.tof[0].bad_ms = 0; b.r.sf.tof[1].bad_ms = 0;
    sim_send(&b, PT_TABLE_PRESET, pl, 8);
    sim_run(&b, 400);
    CHECK_EQ(b.r.sf.state, RS_HOLD);
    CHECK_EQ(b.r.sf.ban_hw_mask, 0);
}

/* ---------------- v3.2 §3.2.3：禁行解除矩阵 ---------------- */

static void t_ban_matrix(void) {
    g_case = "ban_matrix";
    /* 几何型：后退 20mm 完成即解除 */
    sim_t g; sim_boot_ref(&g, 66);
    sim_arm(&g); sim_hb(&g);
    g.fix_tof[2] = 700;                         /* 后向无目标 → 规则3 几何型禁行 */
    sim_run(&g, 100);
    CHECK_EQ(g.r.sf.ban_mask, SABAN_REAR);
    CHECK_EQ(g.r.sf.ban_hw_mask, 0);            /* 23ms 时还不是硬件型 */
    g.fix_tof[2] = 66;
    sim_run(&g, 1600);                          /* 退回 20mm + 1200ms 结算 */
    CHECK(g.r.sf.ban_mask == 0, "后退完成后几何型禁行应解除");
    CHECK_EQ(g.r.sf.state, RS_HOLD);

    /* 几何型：转向 ≥45° 也解除 */
    sim_t t1; sim_boot_ref(&t1, 66);
    sim_arm(&t1); sim_hb(&t1);
    t1.fix_tof[0] = 110;                        /* 规则1 前向几何型 */
    sim_run(&t1, 100);
    t1.fix_tof[0] = 66;
    sim_run(&t1, 1600);
    CHECK_EQ(t1.r.sf.ban_mask, 0);
    sim_arm(&t1); sim_hb(&t1);
    sim_run(&t1, 20);

    /* 硬件型：持续无效 >900ms 升级，转向无效 */
    sim_t h; sim_boot_ref(&h, 66);
    h.fix_tof[2] = 700;
    sim_run(&h, 1000);
    CHECK(h.r.sf.ban_hw_mask & SABAN_REAR, "900ms 持续无效应升级为硬件型");
    CHECK_EQ(h.last_fault, F_EDGE_SENSOR);
    sim_arm(&h); sim_hb(&h);
    sim_step(&h, 20);
    CHECK_EQ(h.last_ack_status, 2);             /* 硬件型故障不许 ARM 清 */
    move_t sp = { 5, 60, 900, 3000, 1 };
    sim_send(&h, PT_MOVE, &sp, 7);
    sim_run(&h, 1500);
    CHECK(h.r.sf.ban_hw_mask & SABAN_REAR, "转向解不掉硬件型禁行");
}

static void t_ref_saturate(void) {
    g_case = "ref_saturate";
    /* 玻璃桌 r_ref>250 → tof_ref_mm 饱和到 250（251~254 保留） */
    sim_t s; sim_init(&s);
    uint16_t ref[3] = { 300, 350, 400 };        /* >250 但仍在 tof_valid 内 */
    robot_set_ref(&s.r, ref);
    sim_fix(&s, 300, 1);
    sim_step(&s, 60);
    state_t *st = (state_t *)robot_snapshot(&s.r);
    CHECK_EQ(st->tof_ref_mm, 250);
    CHECK_EQ(st->tof_min_mm, 250);              /* tof_min_mm 同样 250 饱和 */

    /* 只有一颗学完 → 255（未学习） */
    sim_t p; sim_init(&p);
    uint16_t one[3] = { 66, 0, 0 };
    robot_set_ref(&p.r, one);
    sim_fix(&p, 66, 1);
    sim_step(&p, 60);
    st = (state_t *)robot_snapshot(&p.r);
    CHECK_EQ(st->tof_ref_mm, 255);
}

/* ---------------- I1 v1.2：前进配额（LATCH_TURN_OR_POWER） ---------------- */

static void t_fwd_quota(void) {
    g_case = "fwd_quota";
    sim_t s; sim_init(&s);
    s.edge0 = 2000.0f; s.edge_ahead = 2000.0f; s.edge_behind = 2000.0f;
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);

    move_t fw = { 1, 50, 1500, 3000, 0 };       /* 150mm */
    for (int k = 0; k < 2; k++) {
        sim_send(&s, PT_MOVE, &fw, 7);
        sim_run(&s, 3600);
    }
    CHECK_EQ(s.r.fwd_burst, 2);                  /* 两次 >5mm 的前进 */
    CHECK(s.r.mo.x_mm > 280.0f, "两次前进应走 ~300mm，实际 %.1f", s.r.mo.x_mm);

    /* 第 3 次：拒绝 + FAULT 0x0207 + EVENT(0x51) reason=配额 */
    s.n_fault = 0; s.last_ev_code = 0;
    float x0 = s.r.mo.x_mm;
    sim_send(&s, PT_MOVE, &fw, 7);
    sim_run(&s, 200);
    CHECK_EQ(s.last_fault, F_EDGE_FWD_LIMIT);
    CHECK_EQ(s.last_ev_code, EV_EDGE_STOP);
    CHECK_EQ(s.last_ev_arg, EDGE_R_QUOTA);
    CHECK_EQ(s.r.sf.state, RS_FAULT);
    CHECK(fabsf(s.r.mo.x_mm - x0) < 10.0f, "第 3 次不应动 %.1f", s.r.mo.x_mm - x0);

    /* ARM 无效（LATCH_TURN_OR_POWER） */
    sim_arm(&s); sim_hb(&s);
    sim_step(&s, 20);
    CHECK_EQ(s.last_ack_status, 2);
    CHECK_EQ(s.r.sf.state, RS_FAULT);

    /* 锁存期间：前进/后退一律拒绝 */
    move_t bk = { 2, 40, 300, 3000, 0 };
    sim_send(&s, PT_MOVE, &fw, 7);
    sim_run(&s, 200);
    sim_send(&s, PT_MOVE, &bk, 7);
    sim_run(&s, 200);
    CHECK(fabsf(s.r.mo.x_mm - x0) < 10.0f, "锁存期间不许平移 %.1f", s.r.mo.x_mm - x0);

    /* 只允许转向，且 ≤90°/次、0.06m/s */
    move_t big = { 5, 100, 1800, 3000, 1 };      /* 180° > 90° */
    sim_send(&s, PT_MOVE, &big, 7);
    sim_run(&s, 200);
    CHECK(fabsf(s.r.mo.yaw_rad) < 1e-3f, ">90° 的转向应被拒");
    move_t sp = { 5, 100, 800, 3000, 1 };        /* 80°，speed 100 */
    sim_send(&s, PT_MOVE, &sp, 7);
    sim_run(&s, 100);
    CHECK(fabsf(s.r.mo.m[0].v_ref) <= (float)FWD_BURST_TURN_VMAX_MMS + 0.1f,
          "锁存期转向 vmax 应 ≤60mm/s，实际 %.1f", s.r.mo.m[0].v_ref);

    /* 转向 ≥45° 后配额与 0x0207 一并解除 */
    sim_run(&s, 1600);
    CHECK_EQ(s.r.fwd_burst, 0);
    CHECK_EQ(s.r.sf.fault_flags, 0);
    CHECK(s.r.sf.state != RS_FAULT, "转向后应解除 0x0207 锁");

    sim_arm(&s); sim_hb(&s);
    sim_step(&s, 20);
    float x1 = s.r.mo.x_mm;
    sim_send(&s, PT_MOVE, &fw, 7);
    sim_run(&s, 800);
    CHECK(s.r.mo.x_mm - x1 > 25.0f, "解锁后应能前进 %.1f", s.r.mo.x_mm - x1);
}

static void t_quota_quiet_30s(void) {
    g_case = "quota_30s";
    sim_t s; sim_init(&s);
    s.edge0 = 9000.0f; s.edge_ahead = 9000.0f; s.edge_behind = 9000.0f;
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);
    move_t fw = { 1, 50, 300, 3000, 0 };
    sim_send(&s, PT_MOVE, &fw, 7);
    sim_run(&s, 800);
    CHECK_EQ(s.r.fwd_burst, 1);
    s.r.sf.t_last_edge = s.t - EDGE_PENALTY_MS - 1;   /* 模拟"30s 无边缘事件" */
    s.r.t_last_fwd     = s.t - EDGE_PENALTY_MS - 1;   /* 且 30s 无前进命令 */
    sim_run(&s, 200);
    CHECK_EQ(s.r.fwd_burst, 0);                       /* 30s 静默清零 */
}

static void t_state_v12(void) {
    g_case = "state_v12";
    sim_t s; sim_boot_ref(&s, 66);
    s.fix_tof[0] = 70; s.fix_tof[1] = 60; s.fix_tof[2] = 66;
    s.fix_ir[WALLE_NLIP] = 0;
    s.r.fwd_burst = 1;
    s.r.t_last_fwd = s.t;
    s.t += 5;
    sim_sensors(&s);
    robot_tick(&s.r, s.t);
    const state_t *st = robot_snapshot(&s.r);
    CHECK_EQ(st->tof_min_mm, 60);            /* 3 颗最小有效值 */
    CHECK_EQ(st->tof_ref_mm, 66);            /* 前两颗 r_ref */
    CHECK_EQ(st->fwd_burst, 1);
    CHECK_EQ(st->ir_mask, 0x0F);             /* LIP 失地 → bit4=0 */

    s.fix_tof[0] = 0xFFFF; s.fix_tof[1] = 500; s.fix_tof[2] = 30;
    s.r.sf.tof_ref[0] = 0; s.r.sf.ref_learned &= (uint8_t)~1u;
    s.r.t_last_fwd = s.t;
    s.t += 5;
    sim_sensors(&s);
    robot_tick(&s.r, s.t);
    st = robot_snapshot(&s.r);
    CHECK_EQ(st->tof_min_mm, 255);           /* 全无效 */
    CHECK_EQ(st->tof_ref_mm, 255);           /* 只有一颗学完 → 仍算未学习 */
}

static void t_preset_roundtrip(void) {
    g_case = "preset07";
    sim_t s; sim_boot_ref(&s, 66);
    CHECK_EQ(s.r.sf.ref_learned & 0x07, 0x07);
    sim_arm(&s); sim_hb(&s);
    sim_step(&s, 20);
    s.n_ack = 0; s.n_preset = 0;

    uint8_t pl[8] = { PRESET_GLASS, 50, 1, 60, 80, 0x05, 0, 0 };
    sim_send(&s, PT_TABLE_PRESET, pl, 8);
    sim_step(&s, 20);

    CHECK_EQ(s.n_ack, 1);
    CHECK_EQ(s.last_ack_status, 0);
    CHECK_EQ(s.n_preset, 1);
    CHECK_EQ(s.last_preset_up[0], PRESET_GLASS);
    CHECK(s.last_preset_up[1] & 0x08, "ground_mask 应含 TCRT-FL");
    CHECK_EQ(s.r.sf.edge_rise_mm, 60);
    CHECK_EQ(s.r.preset_vmax, 80);
    /* 0x07 换桌面 → r_ref 重学 */
    CHECK_EQ(s.r.sf.ref_learned & 0x07, 0);
    CHECK(s.r.ref_dirty == 1, "应通知 port 层覆盖 NVS");
    sim_step(&s, 3000);
    CHECK_EQ(s.r.sf.ref_learned & 0x07, 0x07);

    /* 坏长度必须被拒 */
    sim_send(&s, PT_TABLE_PRESET, pl, 4);
    sim_step(&s, 10);
    CHECK_EQ(s.last_ack_status, 1);
}

static void t_peak_factor(void) {
    g_case = "peak_factor";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    sim_arm(&s); sim_hb(&s);

    uint8_t pl[64]; memset(pl, 0, sizeof(pl));
    pl[0] = 1; pl[2] = 50; pl[10] = 80; pl[12] = 1;
    uint8_t *sg = pl + 14;
    sg[0] = 1; sg[2] = 800 & 0xFF; sg[3] = 800 >> 8;  /* J1 → 800 (80°，超软限位) */
    sg[6] = 100; sg[7] = 0; sg[8] = 1;                /* 请求 100ms */
    sim_send(&s, PT_MOTION_SCRIPT, pl, 24);

    const joint_rt_t *jr = &s.r.mo.j[0];
    const mseg_rt_t *last = &jr->q[(jr->head + jr->count - 1) % MSEGQ];
    /* Δ=770(限幅后) × 1.5 / 1200°/s = 962ms */
    CHECK(last->dur_ms >= 960 && last->dur_ms <= 966,
          "dur=%u 应约 962ms（1.5 峰值系数）", last->dur_ms);
    printf("    J1 Δ770 dur=%ums\n", last->dur_ms);
}

static void t_vcap_a3(void) {
    g_case = "a3_vcap";
    sim_t s; sim_init(&s);
    sim_step(&s, 300);
    CHECK_EQ((int)s.r.mo.vcap, 110);
    s.r.sf.t_last_edge = s.t;                 /* 刚发生边缘事件 */
    sim_step(&s, 10);
    CHECK_EQ((int)s.r.mo.vcap, 80);
    s.r.sf.t_last_edge = s.t - EDGE_PENALTY_MS - 1;   /* 30s 静默后恢复 */
    sim_step(&s, 10);
    CHECK_EQ((int)s.r.mo.vcap, 110);
}

int main(void) {
    printf("== walle firmware v%s 主机测试 ==\n", WALLE_VERSION);
    t_crc();
    t_roundtrip();
    t_resync();
    t_crc_err();
    t_seq_regress();
    t_state_layout();
    t_arm_gate();
    t_speed_clamp();
    t_eye_ahead();
    t_edge_forward();
    t_edge_reverse();
    t_deadman();
    t_estop();
    t_stall();
    t_state_rate();
    t_cmd_precond();
    t_l4_on_crc_burst();
    t_ref_learn();
    t_rule_rise();
    t_rule_abs();
    t_rule_invalid();
    t_rule_obstacle();
    t_lip_interlock();
    t_ban_matrix();
    t_ref_saturate();
    t_fwd_quota();
    t_quota_quiet_30s();
    t_state_v12();
    t_preset_roundtrip();
    t_peak_factor();
    t_vcap_a3();
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
