/* 宿主机单元测试：只依赖 lite_core（不依赖 ESP-IDF） */
#include "fake_cloud.h"
#include "lc_cmd.h"
#include "lc_config.h"
#include "lc_console.h"
#include "lc_edge.h"
#include "lc_frame.h"
#include "lc_power.h"
#include "lc_proto.h"
#include "lc_ring.h"
#include "lc_sr.h"
#include "lc_state.h"

#include <stdio.h>
#include <string.h>

static int g_pass, g_fail;
static const char *g_case = "";

#define CHECK(cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL [%s] %s:%d  %s\n", g_case, __FILE__, __LINE__, #cond); } \
} while (0)

#define CHECK_EQ_INT(a, b) do { \
    long _a = (long)(a), _b = (long)(b); \
    if (_a == _b) { g_pass++; } \
    else { g_fail++; printf("  FAIL [%s] %s:%d  %s=%ld != %s=%ld\n", g_case, __FILE__, __LINE__, #a, _a, #b, _b); } \
} while (0)

#define CHECK_STR(a, b) do { \
    if (strcmp((a), (b)) == 0) { g_pass++; } \
    else { g_fail++; printf("  FAIL [%s] %s:%d  \"%s\" != \"%s\"\n", g_case, __FILE__, __LINE__, (a), (b)); } \
} while (0)

/* ---------- 动作 / 迁移记录 ---------- */
static lc_action_t g_act[64]; static int g_nact;
static lc_state_t  g_seq[64]; static int g_nseq;

static void on_action(lc_action_t a, void *u) { (void)u; if (g_nact < 64) g_act[g_nact++] = a; }
static void on_enter(lc_state_t f, lc_state_t t, void *u) { (void)f; (void)u; if (g_nseq < 64) g_seq[g_nseq++] = t; }

static int has_action(lc_action_t a)
{
    int i; for (i = 0; i < g_nact; i++) if (g_act[i] == a) return 1;
    return 0;
}

static void reset_trace(void) { g_nact = 0; g_nseq = 0; }

static void boot_to_idle(lc_sm_t *sm, bool net)
{
    reset_trace();
    lc_sm_init(sm, 0);
    sm->on_action = on_action;
    sm->on_enter = on_enter;
    sm->net_ok = net;
    sm->table_ok = true;
    lc_sm_tick(sm, 300);            /* BOOT → SELFTEST */
    lc_sm_tick(sm, 800);            /* SELFTEST → IDLE/LOCAL */
}

/* ---------- 1. 状态机主路径 ---------- */
static void t_state_happy(void)
{
    lc_sm_t sm;
    g_case = "state/happy";
    boot_to_idle(&sm, true);
    CHECK_EQ_INT(sm.state, LC_IDLE);
    CHECK(has_action(LC_ACT_MIC_ON));

    lc_sm_event(&sm, LC_EV_WAKE, 1000);
    CHECK_EQ_INT(sm.state, LC_WAKING);
    CHECK(has_action(LC_ACT_HEAD_UP));
    CHECK(has_action(LC_ACT_PLACEHOLDER));

    lc_sm_tick(&sm, 1000 + LC_HEAD_UP_MS);
    CHECK_EQ_INT(sm.state, LC_LISTEN);

    lc_sm_event(&sm, LC_EV_VAD_END, 2000);
    CHECK_EQ_INT(sm.state, LC_THINK);

    lc_sm_event(&sm, LC_EV_TTS_START, 2500);
    CHECK_EQ_INT(sm.state, LC_SPEAK);
    CHECK(!lc_sm_mic_allowed(&sm));              /* 半双工：播放关麦 */
    CHECK(!lc_sm_motion_allowed(&sm));           /* R2：说话时禁走 */

    lc_sm_event(&sm, LC_EV_TTS_END, 6000);
    CHECK_EQ_INT(sm.state, LC_FOLLOW);
    CHECK(lc_sm_motion_allowed(&sm));

    lc_sm_tick(&sm, 6000 + LC_FOLLOW_MS);
    CHECK_EQ_INT(sm.state, LC_IDLE);
}

/* ---------- 2. 超时路径 ---------- */
static void t_state_timeouts(void)
{
    lc_sm_t sm;
    g_case = "state/timeout";
    boot_to_idle(&sm, true);

    lc_sm_event(&sm, LC_EV_WAKE, 1000);
    lc_sm_tick(&sm, 1400);
    CHECK_EQ_INT(sm.state, LC_LISTEN);
    lc_sm_tick(&sm, 1400 + LC_LISTEN_NO_SPEECH_MS);
    CHECK_EQ_INT(sm.state, LC_IDLE);
    CHECK_EQ_INT(sm.n_timeout, 1);

    lc_sm_event(&sm, LC_EV_WAKE, 6000);
    lc_sm_tick(&sm, 6400);
    lc_sm_event(&sm, LC_EV_VAD_END, 7000);
    lc_sm_tick(&sm, 7000 + LC_THINK_TIMEOUT_MS + 1);
    CHECK_EQ_INT(sm.state, LC_IDLE);
    CHECK_EQ_INT(sm.n_timeout, 2);
}

/* ---------- 3. 断网降级 / 低电 / 打断 ---------- */
static void t_state_net_batt(void)
{
    lc_sm_t sm;
    g_case = "state/net+batt";
    boot_to_idle(&sm, false);
    CHECK_EQ_INT(sm.state, LC_LOCAL);            /* 无网直接 LOCAL */
    CHECK(has_action(LC_ACT_LED_LOCAL));

    lc_sm_event(&sm, LC_EV_NET_OK, 1000);
    CHECK_EQ_INT(sm.state, LC_IDLE);

    lc_sm_event(&sm, LC_EV_NET_LOST, 2000);
    CHECK_EQ_INT(sm.state, LC_LOCAL);

    sm.batt_pct = 7;
    lc_sm_event(&sm, LC_EV_LOWBATT, 3000);
    CHECK_EQ_INT(sm.state, LC_FAULT_LOWBATT);
    CHECK(!lc_sm_motion_allowed(&sm));

    lc_sm_clear_fault(&sm, 4000);
    sm.batt_pct = 60;
    sm.charging = false;
    lc_sm_clear_fault(&sm, 4200);
    CHECK_EQ_INT(sm.state, LC_LOCAL);            /* 断网时回 LOCAL */

    /* 播放中短按打断 */
    lc_sm_event(&sm, LC_EV_NET_OK, 5000);
    lc_sm_event(&sm, LC_EV_WAKE, 5100);
    lc_sm_tick(&sm, 5500);
    lc_sm_event(&sm, LC_EV_VAD_END, 5600);
    lc_sm_event(&sm, LC_EV_TTS_START, 5700);
    CHECK_EQ_INT(sm.state, LC_SPEAK);
    lc_sm_event(&sm, LC_EV_KEY_SHORT, 5800);
    CHECK_EQ_INT(sm.state, LC_IDLE);
}

/* ---------- 4. 防跌 ---------- */
static void t_edge(void)
{
    lc_edge_t e;
    bool brake, back;
    uint32_t t;
    int i, trig = 0;

    g_case = "edge";
    lc_edge_init(&e);

    /* 单帧毛刺不触发 */
    lc_edge_step(&e, 0, true, false, &brake, &back);
    CHECK(!brake);
    lc_edge_step(&e, 5, false, false, &brake, &back);
    CHECK(!brake);

    /* 连续 2 帧触发（10ms） */
    lc_edge_step(&e, 100, true, false, &brake, &back);
    CHECK(!brake);
    lc_edge_step(&e, 105, true, false, &brake, &back);
    CHECK(brake);
    CHECK_EQ_INT(e.mode, LC_EDGE_BACKOFF);
    CHECK(lc_edge_forward_blocked(&e));

    /* 后退段 375ms */
    for (t = 110; t < 100 + 375; t += 5) {
        lc_edge_step(&e, t, true, true, &brake, &back);
        if (brake) trig++;
    }
    CHECK_EQ_INT(trig, 0);                        /* 不重复制动 */
    lc_edge_step(&e, 480, true, true, &brake, &back);
    CHECK_EQ_INT(e.mode, LC_EDGE_LOCKOUT);

    /* 传感器持续悬空：锁定期后仍禁走，且不再重复制动 */
    for (t = 485; t < 1200; t += 5) {
        lc_edge_step(&e, t, true, true, &brake, &back);
        if (brake) trig++;
    }
    CHECK_EQ_INT(trig, 0);
    CHECK(lc_edge_forward_blocked(&e));

    /* 恢复后回 READY */
    for (i = 0; i < 3; i++) lc_edge_step(&e, 1210 + (uint32_t)i * 5, false, false, &brake, &back);
    lc_edge_step(&e, 1400, false, false, &brake, &back);
    CHECK_EQ_INT(e.mode, LC_EDGE_READY);
    CHECK(!lc_edge_forward_blocked(&e));
    CHECK_EQ_INT(e.n_trig, 1);
}

/* ---------- 5. 帧头 ---------- */
static void t_frame(void)
{
    uint8_t buf[LC_FRAME_HDR_LEN];
    lc_frame_hdr_t h, d;

    g_case = "frame";
    memset(&h, 0, sizeof(h));
    h.version = 1; h.type = LC_FRAME_AUDIO; h.payload_len = 120; h.timestamp = 0x01020304; h.seq = 7;
    CHECK_EQ_INT(lc_frame_encode(buf, &h), 16);
    CHECK_EQ_INT(buf[0], 1);
    CHECK_EQ_INT(buf[1], 0);
    CHECK_EQ_INT(buf[4], 0);            /* 120 = 0x00000078 */
    CHECK_EQ_INT(buf[7], 120);
    CHECK_EQ_INT(lc_frame_decode(buf, &d), 0);
    CHECK_EQ_INT(d.payload_len, 120);
    CHECK_EQ_INT(d.timestamp, 0x01020304);
    CHECK_EQ_INT(d.seq, 7);

    buf[0] = 2;
    CHECK_EQ_INT(lc_frame_decode(buf, &d), -2);   /* 版本不符 */
    buf[0] = 1; buf[4] = 0xFF; buf[5] = 0xFF;
    CHECK_EQ_INT(lc_frame_decode(buf, &d), -3);   /* 超长 */
}

/* ---------- 6. 协议 ---------- */
static void t_proto(void)
{
    lc_msg_t m;
    char buf[256];

    g_case = "proto";
    CHECK(lc_proto_parse("{\"type\":\"stt\",\"text\":\"你好瓦力\"}",
                         strlen("{\"type\":\"stt\",\"text\":\"你好瓦力\"}"), &m));
    CHECK_EQ_INT(m.type, LC_MSG_STT);
    CHECK_STR(m.text, "你好瓦力");

    CHECK(lc_proto_parse("{\"type\":\"llm\",\"emotion\":\"happy\",\"text\":\"a\\\"b\"}",
                         strlen("{\"type\":\"llm\",\"emotion\":\"happy\",\"text\":\"a\\\"b\"}"), &m));
    CHECK_EQ_INT(m.type, LC_MSG_LLM);
    CHECK_STR(m.emotion, "happy");
    CHECK_STR(m.text, "a\"b");                    /* 转义引号 */

    CHECK(lc_proto_parse("{\"type\":\"tts\",\"state\":\"start\",\"text\":\"你好\"}",
                         strlen("{\"type\":\"tts\",\"state\":\"start\",\"text\":\"你好\"}"), &m));
    CHECK_EQ_INT(m.type, LC_MSG_TTS);
    CHECK_STR(m.state, "start");

    CHECK(lc_proto_parse("{\"type\":\"hello\",\"session_id\":\"abc123\",\"audio_params\":{\"sample_rate\":16000,\"channels\":1,\"frame_duration\":60}}",
                         strlen("{\"type\":\"hello\",\"session_id\":\"abc123\",\"audio_params\":{\"sample_rate\":16000,\"channels\":1,\"frame_duration\":60}}"), &m));
    CHECK_EQ_INT(m.type, LC_MSG_HELLO);
    CHECK_EQ_INT(m.sample_rate, 16000);
    CHECK_EQ_INT(m.frame_duration, 60);
    CHECK_STR(m.session, "abc123");

    CHECK(lc_proto_parse("not json", 8, &m) == false);

    CHECK(lc_proto_build_hello(buf, sizeof(buf), 16000, 1, 60) > 0);
    CHECK(strstr(buf, "\"type\":\"hello\"") != NULL);
    CHECK(lc_proto_parse(buf, strlen(buf), &m));
    CHECK_EQ_INT(m.sample_rate, 16000);

    CHECK(lc_proto_build_listen(buf, sizeof(buf), "detect", "auto", "你好小智") > 0);
    CHECK(strstr(buf, "\"detect\":\"你好小智\"") != NULL);
    CHECK(lc_proto_build_abort(buf, sizeof(buf), "s1") > 0);
    CHECK(strstr(buf, "\"type\":\"abort\"") != NULL);
}

/* ---------- 7. 电量 ---------- */
static void t_power(void)
{
    uint8_t pct = 100;
    uint32_t mv;

    g_case = "power";
    mv = lc_power_mv(2048, 12, 1100, 100, 100);
    CHECK(mv > 1090 && mv < 1110);                /* 半量程≈1.1V，×2 ≈ 2.2V */

    mv = lc_power_mv(4095, 12, 3300, 100, 100);   /* 满量程 → 6.6V */
    CHECK(mv > 6500 && mv < 6700);

    CHECK_EQ_INT(lc_power_pct(3300), 0);
    CHECK_EQ_INT(lc_power_pct(3700), 40);
    CHECK_EQ_INT(lc_power_pct(4200), 100);
    CHECK_EQ_INT(lc_power_pct(3000), 0);
    CHECK_EQ_INT(lc_power_pct(4500), 100);
    CHECK(lc_power_pct(3800) > 40 && lc_power_pct(3800) < 70);

    pct = 100;
    CHECK(!lc_power_apply(&pct, 98, LC_BATT_HYST_PCT));   /* 变化未超回差 */
    CHECK_EQ_INT(pct, 100);
    CHECK(lc_power_apply(&pct, 90, LC_BATT_HYST_PCT));
    CHECK_EQ_INT(pct, 90);
}

/* ---------- 8. 环形缓冲 ---------- */
static void t_ring(void)
{
    uint8_t mem[16];
    lc_ring_t r;
    uint8_t out[16];
    uint8_t in[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };

    g_case = "ring";
    lc_ring_init(&r, mem, sizeof(mem));
    CHECK_EQ_INT(lc_ring_free(&r), 15);
    CHECK_EQ_INT(lc_ring_write(&r, in, 8), 8);
    CHECK_EQ_INT(lc_ring_used(&r), 8);
    CHECK_EQ_INT(lc_ring_read(&r, out, 4), 4);
    CHECK_EQ_INT(out[0], 1);
    CHECK_EQ_INT(out[3], 4);
    CHECK_EQ_INT(lc_ring_write(&r, in, 8), 8);     /* 读走 4 后还剩 11，写 8 够 */
    CHECK_EQ_INT(lc_ring_write(&r, in, 8), 3);     /* 只剩 3 空间 */
    CHECK_EQ_INT(r.overruns, 1);
}

/* ---------- 9. 串口命令 ---------- */
static void t_console(void)
{
    lc_con_t c;

    g_case = "console";
    CHECK_EQ_INT(lc_console_parse("M 300 -300\n", &c), LC_C_MOTOR);
    CHECK_EQ_INT(c.a1, 300);
    CHECK_EQ_INT(c.a2, -300);

    CHECK_EQ_INT(lc_console_parse("S -70 25", &c), LC_C_SERVO);
    CHECK_EQ_INT(c.a1, -70);
    CHECK_EQ_INT(c.a2, 25);

    CHECK_EQ_INT(lc_console_parse("IR?", &c), LC_C_IR);
    CHECK_EQ_INT(lc_console_parse("BAT?", &c), LC_C_BAT);
    CHECK_EQ_INT(lc_console_parse("SELFTEST", &c), LC_C_SELFTEST);
    CHECK_EQ_INT(lc_console_parse("WIFI mynet pwd123", &c), LC_C_WIFI);
    CHECK_STR(c.s1, "mynet");
    CHECK_STR(c.s2, "pwd123");
    CHECK_EQ_INT(lc_console_parse("WS ws://192.168.1.9:8000/xiaozhi/v1/", &c), LC_C_WS);
    CHECK_STR(c.s1, "ws://192.168.1.9:8000/xiaozhi/v1/");
    CHECK_EQ_INT(lc_console_parse("FOO bar", &c), LC_C_UNKNOWN);
    CHECK_EQ_INT(lc_console_parse("", &c), LC_C_NONE);
}

/* ---------- 10. 本地指令前置条件 ---------- */
static void t_cmd(void)
{
    lc_sm_t sm;
    g_case = "cmd";

    boot_to_idle(&sm, true);
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_COME, &sm), LC_REJECT_OK);
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_SPIN, &sm), LC_REJECT_OK);
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_STOP, &sm), LC_REJECT_OK);

    sm.charging = true;
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_COME, &sm), LC_REJECT_CHARGING);
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_HEAD_UP, &sm), LC_REJECT_OK);   /* 不动车，允许 */

    sm.charging = false;
    sm.batt_pct = 5;
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_COME, &sm), LC_REJECT_BATT);

    sm.batt_pct = 80;
    lc_sm_event(&sm, LC_EV_TTS_START, 2000);          /* IDLE 下不迁移，仍 IDLE */
    lc_sm_event(&sm, LC_EV_WAKE, 2100);
    lc_sm_tick(&sm, 2600);
    lc_sm_event(&sm, LC_EV_VAD_END, 2700);
    lc_sm_event(&sm, LC_EV_TTS_START, 2800);
    CHECK_EQ_INT(sm.state, LC_SPEAK);
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_COME, &sm), LC_REJECT_BUSY);     /* 播放中禁走 */

    CHECK_EQ_INT(lc_cmd_step_count(lc_cmd_def(LC_CMD_COME)), 3);
    CHECK_STR(lc_cmd_def(LC_CMD_COME)->phrase, "瓦力过来");
}

/* ---------- 11. 端到端：一轮语音 ---------- */
static void t_e2e_round(void)
{
    lc_sm_t sm;
    fc_t fc;

    g_case = "e2e/round";
    fc_reset(&fc);
    boot_to_idle(&sm, true);
    reset_trace();

    /* 设备：唤醒 → 上行 listen detect + 音频帧 */
    lc_sm_event(&sm, LC_EV_WAKE, 1000);
    CHECK_EQ_INT(sm.state, LC_WAKING);

    {
        char j[192];
        lc_proto_build_listen(j, sizeof(j), "detect", "auto", "你好小智");
        fc_dev_send_json(&fc, j);
    }
    fc_dev_send_audio(&fc, (const uint8_t *)"pcm0", 4);
    fc_dev_send_audio(&fc, (const uint8_t *)"pcm1", 4);
    CHECK_EQ_INT(fc.n_audio_frames, 2);
    {
        lc_frame_hdr_t h;
        CHECK_EQ_INT(fc.last_frame_len, LC_FRAME_HDR_LEN + 4);
        CHECK_EQ_INT(lc_frame_decode(fc.last_frame, &h), 0);
        CHECK_EQ_INT(h.type, LC_FRAME_AUDIO);
        CHECK_EQ_INT(h.payload_len, 4);
        CHECK_EQ_INT(h.seq, 1);
        CHECK(memcmp(fc.last_frame + LC_FRAME_HDR_LEN, "pcm1", 4) == 0);
    }

    lc_sm_tick(&sm, 1400);
    CHECK_EQ_INT(sm.state, LC_LISTEN);

    /* 断句 → 上行 listen stop */
    {
        char j[128];
        lc_proto_build_listen(j, sizeof(j), "stop", "auto", NULL);
        fc_dev_send_json(&fc, j);
    }
    lc_sm_event(&sm, LC_EV_VAD_END, 2000);
    CHECK_EQ_INT(sm.state, LC_THINK);

    /* 云：stt → llm → tts start → tts stop */
    fc_srv_json(&fc, "{\"type\":\"stt\",\"text\":\"瓦力转一圈\"}");
    CHECK_EQ_INT(fc_poll(&fc, &sm, 3000), LC_EV_STT);
    CHECK_STR(sm.last_stt, "瓦力转一圈");
    CHECK_EQ_INT(sm.state, LC_THINK);

    fc_srv_json(&fc, "{\"type\":\"llm\",\"emotion\":\"happy\",\"text\":\"好呀\"}");
    CHECK_EQ_INT(fc_poll(&fc, &sm, 3100), LC_EV_LLM);
    CHECK_STR(sm.emotion, "happy");

    fc_srv_json(&fc, "{\"type\":\"tts\",\"state\":\"start\"}");
    CHECK_EQ_INT(fc_poll(&fc, &sm, 3200), LC_EV_TTS_START);
    CHECK_EQ_INT(sm.state, LC_SPEAK);

    fc_srv_json(&fc, "{\"type\":\"tts\",\"state\":\"stop\"}");
    CHECK_EQ_INT(fc_poll(&fc, &sm, 4000), LC_EV_TTS_END);
    CHECK_EQ_INT(sm.state, LC_FOLLOW);

    lc_sm_tick(&sm, 4000 + LC_FOLLOW_MS + 1);
    CHECK_EQ_INT(sm.state, LC_IDLE);

    /* 迁移序列：WAKING → LISTEN → THINK → SPEAK → FOLLOW → IDLE */
    CHECK_EQ_INT(g_nseq, 6);
    CHECK_EQ_INT(g_seq[0], LC_WAKING);
    CHECK_EQ_INT(g_seq[1], LC_LISTEN);
    CHECK_EQ_INT(g_seq[2], LC_THINK);
    CHECK_EQ_INT(g_seq[3], LC_SPEAK);
    CHECK_EQ_INT(g_seq[4], LC_FOLLOW);
    CHECK_EQ_INT(g_seq[5], LC_IDLE);
    CHECK_EQ_INT(sm.n_wake, 1);
    CHECK_EQ_INT(sm.n_tts, 1);
}

/* ---------- 12. 端到端：断网 + 本地指令 ---------- */
static void t_e2e_local(void)
{
    lc_sm_t sm;
    fc_t fc;

    g_case = "e2e/local";
    fc_reset(&fc);
    boot_to_idle(&sm, false);
    CHECK_EQ_INT(sm.state, LC_LOCAL);

    lc_sm_event(&sm, LC_EV_WAKE, 1000);
    lc_sm_tick(&sm, 1400);
    CHECK_EQ_INT(sm.state, LC_LISTEN);

    /* 断网时本地指令直接执行，不上云 */
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_SPIN, &sm), LC_REJECT_BUSY);  /* LISTEN 下禁走 */
    lc_sm_event(&sm, LC_EV_KEY_SHORT, 1500);
    CHECK_EQ_INT(sm.state, LC_IDLE);
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_SPIN, &sm), LC_REJECT_OK);

    /* 直接执行：转一圈的动作链 */
    {
        const lc_cmd_def_t *d = lc_cmd_def(LC_CMD_SPIN);
        CHECK_EQ_INT(lc_cmd_step_count(d), 3);
        CHECK_EQ_INT(d->steps[1].step, LC_STEP_SPIN);
        CHECK_EQ_INT(d->steps[1].arg, 360);
    }

    /* 睡觉 / 起床 */
    lc_sm_event(&sm, LC_EV_CMD_SLEEP, 2000);
    CHECK_EQ_INT(sm.state, LC_SLEEP);
    CHECK(!lc_sm_motion_allowed(&sm));
    CHECK_EQ_INT(lc_cmd_check(LC_CMD_COME, &sm), LC_REJECT_BUSY);
    lc_sm_event(&sm, LC_EV_CMD_WAKE, 3000);
    CHECK_EQ_INT(sm.state, LC_WAKING);
}


/* ---------- 13. 唤醒窗口 / 词条映射 / 误唤醒 ---------- */
static void t_sr(void)
{
    lc_sr_t sr;
    uint32_t now;

    g_case = "sr";
    lc_sr_init(&sr);

    /* 8 条词条 1:1 映射 */
    CHECK_EQ_INT(lc_sr_map(0), LC_CMD_COME);
    CHECK_EQ_INT(lc_sr_map(1), LC_CMD_STOP);
    CHECK_EQ_INT(lc_sr_map(2), LC_CMD_SPIN);
    CHECK_EQ_INT(lc_sr_map(3), LC_CMD_HEAD_UP);
    CHECK_EQ_INT(lc_sr_map(4), LC_CMD_HEAD_DOWN);
    CHECK_EQ_INT(lc_sr_map(5), LC_CMD_LOOK_AT_ME);
    CHECK_EQ_INT(lc_sr_map(6), LC_CMD_SLEEP);
    CHECK_EQ_INT(lc_sr_map(7), LC_CMD_WAKE);
    CHECK_EQ_INT(lc_sr_map(8), -1);
    CHECK_EQ_INT(lc_sr_map(-1), -1);

    /* 窗口：唤醒后 3s 内有效，之后失效 */
    CHECK(lc_sr_window_open(1000, 1000, LC_SR_WIN_MS));
    CHECK(lc_sr_window_open(3999, 1000, LC_SR_WIN_MS));
    CHECK(!lc_sr_window_open(4001, 1000, LC_SR_WIN_MS));
    CHECK(lc_sr_window_open(3999, 3999, LC_SR_WIN_MS));      /* 刚唤醒 */
    CHECK(!lc_sr_locked(&sr, 0));

    /* 误唤醒：第 1 次不锁；第 2 次达到阈值 → 冷却 5min */
    now = 10000;
    CHECK(!lc_sr_note_misfire(&sr, now));
    CHECK(!lc_sr_locked(&sr, now));
    now += 60000;
    CHECK(lc_sr_note_misfire(&sr, now));
    CHECK(lc_sr_locked(&sr, now));
    CHECK(lc_sr_locked(&sr, now + LC_SR_LOCKOUT_MS - 1));
    CHECK(!lc_sr_locked(&sr, now + LC_SR_LOCKOUT_MS + 1));

    /* 超过 30 分钟的旧记录会被清掉，不会累积锁死 */
    lc_sr_init(&sr);
    CHECK(!lc_sr_note_misfire(&sr, 0));
    CHECK(!lc_sr_note_misfire(&sr, LC_SR_MISFIRE_MS + 1000));   /* 旧记录已过期 */
}

int main(void)
{
    printf("lite_core host tests (lv v0.1)\n");
    printf("----------------------------------------\n");

    t_state_happy();
    t_state_timeouts();
    t_state_net_batt();
    t_edge();
    t_frame();
    t_proto();
    t_power();
    t_ring();
    t_console();
    t_cmd();
    t_e2e_round();
    t_e2e_local();
    t_sr();

    printf("----------------------------------------\n");
    printf("PASS %d / FAIL %d\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
