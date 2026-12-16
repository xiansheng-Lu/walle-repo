/**
 * @file proto.h
 * @brief UART 协议（I2）编解码 —— 与 contracts/uart_protocol_v1.md 逐字节一致。
 *
 * 纯 C，无动态内存，无 OS 依赖。
 */
#ifndef WALLE_PROTO_H
#define WALLE_PROTO_H

#include <stdint.h>
#include <stddef.h>
#include "walle_cfg.h"

#define PROTO_SOF0          0xAA
#define PROTO_SOF1          0x55
#define PROTO_MAX_PAYLOAD   1024
#define PROTO_HDR_LEN       8
#define PROTO_OVERHEAD      10          /* SOF2 + ver1 + type1 + seq2 + len2 + crc2 */

/* ---- TYPE ---- */
enum {
    PT_MOTION_SCRIPT = 0x01,
    PT_AUDIO_DOWN    = 0x02,
    PT_LED           = 0x03,
    PT_SAY_LOCAL     = 0x04,
    PT_TWIST         = 0x05,
    PT_MOVE          = 0x06,
    PT_TABLE_PRESET  = 0x07,   /* v1.1 新增（0x05 已被 TWIST 占用） */
    PT_ARM           = 0x08,
    PT_CONFIG        = 0x09,
    PT_STATE         = 0x10,
    PT_EVENT         = 0x11,
    PT_AUDIO_UP      = 0x12,
    PT_FAULT         = 0x13,
    PT_CONFIG_REPORT = 0x14,
    PT_TIME_SYNC_REQ = 0x20,
    PT_TIME_SYNC_RSP = 0x21,
    PT_ACK           = 0x22,
    PT_CMD_WORD      = 0x23,
    PT_HEARTBEAT     = 0x7F,
};

/* ---- EVENT code ---- */
enum {
    EV_WAKE = 0x01, EV_ATTN_START = 0x02, EV_VAD_BEGIN = 0x03, EV_VAD_END = 0x04,
    EV_CMD_WORD = 0x05, EV_BAD_VER = 0x0E,
    EV_BOOT_OK = 0x30, EV_SELFTEST_FAIL = 0x31,
    EV_DEADMAN = 0x40, EV_PI_RESET = 0x41, EV_ESTOP = 0x42, EV_CLAMPED = 0x43,
    EV_EYE_AHEAD_FIX = 0x44, EV_UNDERRUN = 0x45, EV_SPEAK_END = 0x46,
    EV_CLOCK_JUMP = 0x47, EV_UP_OVERFLOW = 0x48, EV_SEQ_REGRESS = 0x49,
    EV_TREF_TIMEOUT = 0x4A,
    EV_EDGE_WARN = 0x50, EV_EDGE_STOP = 0x51, EV_STALL = 0x52, EV_GRIP_EMPTY = 0x53,
    EV_DEGRADE = 0x60, EV_RECOVER = 0x61,
};

/* ---- FAULT code（见 contracts/fault_codes_v1.md） ---- */
enum {
    F_ESTOP_ACTIVE = 0x0001, F_ESTOP_LATCH = 0x0002,
    F_EDGE_FL = 0x0010, F_EDGE_FR = 0x0011, F_EDGE_REAR = 0x0012,
    F_EDGE_CORNER = 0x0013, F_EDGE_MULTI = 0x0014,
    /* 0x0020 仅上电自检期使用（自检窗口内某颗 ToF 一直没有有效读数）；
     * 运行时的测距超时/无目标一律走 F_EDGE_SENSOR(0x0206)，固件运行期不再发本码。 */
    F_TOF_TIMEOUT = 0x0020, F_TOF_INIT = 0x0021, F_TABLE_UNREADABLE = 0x0023,
    F_FREEFALL = 0x0030, F_TILT = 0x0031,
    F_EDGE_SENSOR = 0x0206,   /* 下视通道失效（唇口与 ToF 互检矛盾，停+报障，不自动恢复） */
    F_EDGE_FWD_LIMIT = 0x0207, /* 前进配额耗尽（LATCH_TURN_OR_POWER） */
    F_MOTOR_STALL = 0x0210, F_MOTOR_OC = 0x0211, F_DRV_FAULT = 0x0212,
    F_SERVO_OC = 0x0200, F_GRIP_OC = 0x0231,
    F_LINK_CRC = 0x0300, F_LINK_SILENCE = 0x0301, F_SEQ_REGRESS = 0x0302,
    F_PI_ALIVE_LOST = 0x0303, F_HB_TIMEOUT = 0x0320,
    F_BATT_LOW = 0x0400, F_BATT_CRIT = 0x0401, F_BATT_SHUTDOWN = 0x0402,
    F_CHG_FAULT = 0x0403, F_RAIL_SAG = 0x0405, F_TEMP_HIGH = 0x0410,
    F_BOOT_SELFTEST = 0x0500, F_WDT_RESET = 0x0501, F_PROTO_VER = 0x0504,
};

/* ---- 关节/机器人状态 ---- */
typedef enum {
    RS_INIT = 0, RS_SELFTEST, RS_HOLD, RS_ARMED, RS_MOVING,
    RS_EDGE_STOP, RS_ESTOP, RS_FAULT, RS_L4, RS_SHIPDOWN,
} rstate_t;

typedef struct {
    uint8_t  type;
    uint16_t seq;
    uint16_t len;
    uint8_t  payload[PROTO_MAX_PAYLOAD];
} frame_t;

/* ---------------- 帧层 ---------------- */
uint16_t proto_crc16(const uint8_t *p, size_t n);
size_t   proto_encode(uint8_t type, uint16_t seq, const void *payload, uint16_t len,
                      uint8_t *out, size_t cap);

typedef struct {
    uint8_t  buf[PROTO_MAX_PAYLOAD + PROTO_OVERHEAD];
    uint16_t n;
    uint16_t last_seq;
    uint16_t seq_init;
    uint32_t stat_ok, stat_crc_err, stat_len_err, stat_bad_ver, stat_dropped, stat_seq;
    uint8_t  crc_burst;      /* 连续 CRC 错计数 */
} proto_dec_t;

void proto_dec_init(proto_dec_t *d);
/**
 * @return 解出的完整帧数（写入 out[]，最多 max 个）
 * @note 剩余半帧留在 d->buf 里等下一次喂入。
 */
int  proto_dec_feed(proto_dec_t *d, const uint8_t *data, size_t n,
                    frame_t *out, int max_out);

/* ---------------- 载荷：MOTION_SCRIPT ---------------- */
typedef struct {
    uint8_t  joint_id, seg_flags;
    int16_t  to;
    uint16_t t_start, dur;
    uint8_t  easing;
} mseg_t;

typedef struct {
    uint8_t  n_seg, flags, priority, t_ref;
    uint16_t ref_stream, transition_ms, counter;
    uint32_t hash;
    uint8_t  has_pose;
    int16_t  pose[10];
    mseg_t   seg[SEG_MAX_N];
} mscript_t;

int  proto_parse_motion(const frame_t *f, mscript_t *out);

/* ---------------- 载荷：MOVE / TWIST / ARM / CONFIG ---------------- */
typedef struct {
    uint8_t kind, speed_pct;
    int16_t amount;
    uint16_t timeout_ms;
    uint8_t flags;
} move_t;

typedef struct { int16_t v_l, v_r; uint16_t ttl_ms; } twist_t;

/* 0x07 TABLE_PRESET（v1.1 新增，0x05 已被 TWIST 占用） */
#define PRESET_AUTO        0
#define PRESET_LIGHT_WOOD  1
#define PRESET_WHITE_MATTE 2
#define PRESET_GLASS       3
#define PRESET_DARK_CLOTH  4
#define PRESET_UNKNOWN     5

typedef struct {
    uint8_t preset_id, timing_budget_ms, roi, edge_rise_mm, vmax_mmps, flags;
} preset_t;

/* 0x04 SAY_LOCAL v1.1：act/id/ver */
#define SAY_ACT_PLAY       0
#define SAY_ACT_FADE_OUT   1
#define SAY_ACT_STOP_NOW   2

typedef struct { uint8_t sound_id, gain_pct, act, lib_id, lib_ver; } say_t;
typedef struct { uint8_t magic, flags; } arm_t;

int proto_parse_move(const frame_t *f, move_t *out);
int proto_parse_twist(const frame_t *f, twist_t *out);
int proto_parse_arm(const frame_t *f, arm_t *out);
int proto_parse_preset(const frame_t *f, preset_t *out);
int proto_parse_say(const frame_t *f, say_t *out);
size_t proto_pack_preset_up(uint8_t preset_id, uint8_t ground_mask, uint8_t tof_signal_rate,
                            uint8_t *out, size_t cap);
int proto_parse_hb(const frame_t *f, uint8_t *flags, uint8_t *degrade, uint16_t *ttl);

/* ---------------- 载荷：STATE（70B 定长） ---------------- */
typedef struct {
    uint32_t ts_us;
    uint16_t vbat_mv;
    uint8_t  soc, flags, degrade;
    int16_t  ibat_ma;
    int16_t  joint[WALLE_NJ];
    int16_t  rpm[2], ma[2];
    uint16_t tof[2], tof_rear;
    /* I2 v1.2：偏移 40..47 */
    uint8_t  ir_mask;        /* bit0 FL bit1 FR bit2 RL bit3 RR bit4 LIP，1=有地面 */
    uint8_t  filler_ver;     /* 本地音效库版本（0x04 的 ver 回读） */
    uint8_t  table_preset;   /* 表型预设 ID（0x07 回读） */
    uint8_t  tof_min_mm;     /* 3 颗 ToF 的最小有效斜距（0~250，255=全无效） */
    uint8_t  tof_ref_mm;     /* 前两颗 ToF 的 r_ref（0~250，255=未学习） */
    uint8_t  fwd_burst;      /* 前进配额已用次数（0~2，≥3 应已锁存 0x0207） */
    uint8_t  rsvd[2];        /* 偏移 46..47，置 0 */
    int16_t  imu[6];
    uint8_t  state;
    uint16_t fault_flags;
    uint8_t  fault_count;
} state_t;

#define PROTO_STATE_LEN 70
size_t proto_pack_state(const state_t *s, uint8_t *out, size_t cap);
int    proto_parse_state(const uint8_t *p, uint16_t len, state_t *out);

/* ---------------- 其它上行 ---------------- */
size_t proto_pack_event(uint8_t code, uint8_t arg, uint32_t ts_us,
                        const char *detail, uint8_t *out, size_t cap);
size_t proto_pack_fault(uint16_t code, uint16_t arg, uint8_t sev, uint32_t ts_us,
                        uint8_t *out, size_t cap);
size_t proto_pack_ack(uint8_t acked_type, uint16_t acked_seq, uint8_t status,
                      uint8_t *out, size_t cap);
size_t proto_pack_timesync(uint32_t t0, uint32_t t1, uint16_t proc_us,
                           uint8_t *out, size_t cap);
size_t proto_pack_cmd_word(uint8_t id, uint8_t conf_pct, uint8_t *out, size_t cap);

/* STATE.flags 位定义 */
#define SF_EXEC_ON   (1u << 0)
#define SF_ESTOP     (1u << 1)
#define SF_CHARGING  (1u << 2)
#define SF_FULL      (1u << 3)
#define SF_MOVING    (1u << 4)
#define SF_ARMED     (1u << 5)
#define SF_L4        (1u << 6)

#endif /* WALLE_PROTO_H */
