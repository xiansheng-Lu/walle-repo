/**
 * @file safety.h
 * @brief 安全状态机（防跌落 / 急停 / 看门狗 / 电池门限）。
 *        纯逻辑，输入是传感器快照，输出是"动作请求 + 故障码"。
 *
 * 基线：interface-baseline v3.1 §2.7 / §3.2 / §7.5（8 路下视 = 3 ToF + 5 TCRT）
 *   RFC-15：不再计算边缘余量 c，判据只认相对 r_ref 的变化量：
 *     规则1 Δr>+40 → EDGE_STOP（锁存）   规则2 r>150 且 r_ref<120 → EDGE_STOP（锁存）
 *     规则3 无效 2 帧 → EDGE_STOP + 方向禁行（锁存）
 *     规则4 Δr<-40 → 停车（障碍/台阶，不锁存）   规则5 其余 → 正常
 *   优先级：TCRT 失地 3ms（否决） > ToF 规则 1/2/3（23ms=2 帧） > IMU（已掉下去的损失控制）
 */
#ifndef WALLE_SAFETY_H
#define WALLE_SAFETY_H

#include "proto.h"

#define WALLE_NIR  5      /* FL FR RL RR LIP */
#define WALLE_NLIP 4      /* 前唇在 ir[] 的下标 */

typedef struct {
    uint16_t tof[3];      /* 0=前左 1=前右 2=后；斜距 r，0xFFFF=无效 */
    uint8_t  ir[WALLE_NIR];  /* 1=有地面 0=失地（TCRT 数字 DO） */
    int16_t  acc[3], gyro[3];
    uint16_t vbat_mv;
    uint8_t  soc;
    int16_t  ibat_ma;
    uint8_t  estop_no;    /* 1=急停按下（NO 触点闭合） */
    uint8_t  charging, full;
    uint8_t  tof_sig;     /* 0~4 回波强度档（0x07 上行用，缺失填 0） */
} sensors_t;

/* safety_update 的返回值（动作位图） */
#define SA_STOP      (1u << 0)
#define SA_BRAKE     (1u << 1)
#define SA_BACKOFF   (1u << 2)
#define SA_LOCK      (1u << 3)   /* 禁止新的运动指令 */
#define SA_SHUTDOWN  (1u << 4)

/* EVENT(0x50/0x51) 的 arg —— §3.2.1 的规则编号 + §7.5 的通道号 */
#define EDGE_R_TOF_RISE     1    /* 规则1：Δr>+40（边缘，锁存） */
#define EDGE_R_TOF_ABS      2    /* 规则2：r>150 且 r_ref<120（绝对兜底，锁存） */
#define EDGE_R_TOF_INVALID  3    /* 规则3：无效回波 2 帧（锁存 + 该方向禁行） */
#define EDGE_R_TCRT         4    /* TCRT 失地（arg 取 §7.5 通道号 4~8） */
#define EDGE_R_OBSTACLE     5    /* 规则4：Δr<-40（障碍/台阶，停车不锁存） */
#define EDGE_R_IMU          6
#define EDGE_R_QUOTA        7    /* EVENT(0x51) 专用：前进配额耗尽（0x0207） */

/* "该方向禁行"（v3.2 §3.2.3 分两种性质，解除条件不同）
 *   几何型 ban_mask   ：规则1/2/3 的 EDGE_STOP → 后退20mm完成 / 转向≥45° / 30s 无事件
 *   硬件型 ban_hw_mask：持续无效>900ms、0x0206、唇口恒无地面 → 只能断电或重跑自检且该路恢复
 *   配额型             ：0x0207 → 转向≥45° 或断电（见 robot.c） */
#define SABAN_FWD_L   (1u << 0)
#define SABAN_FWD_R   (1u << 1)
#define SABAN_REAR    (1u << 2)

/* 单颗 ToF 的判据状态（每颗独立，2 帧确认） */
typedef struct {
    uint16_t prev;
    uint32_t cfm_ms;      /* 当前判据已持续的时长（23ms 确认） */
    uint32_t bad_ms;      /* 连续无效时长（>900ms 升级为硬件型禁行） */
    uint8_t  bad_frames;  /* 连续无效帧数 */
    uint8_t  trig;        /* 本 tick 触发 */
    uint8_t  reason;      /* EDGE_R_* */
    uint8_t  latch;       /* 1=锁存（需 ARM/断电），0=仅停车 */
} tof_state_t;

typedef struct {
    rstate_t state;
    uint8_t  armed, estop_latched, degrade;
    uint16_t fault_flags;
    uint8_t  fault_count;
    /* 定时 */
    uint32_t t_boot, last_hb, last_frame, last_pi_alive, last_upd;
    uint8_t  hb_seen, pi_alive_ok;
    /* 边缘检测（3 路 ToF） */
    tof_state_t tof[3];
    uint16_t tof_ref[3];          /* I1 v1.2：每颗 ToF 的 r_ref（mm，0=未学习） */
    uint8_t  ref_learned;         /* bit0/1/2 对应 tof[0..2] */
    /* TCRT 否决（5 路） */
    uint32_t ir_lost_ms[WALLE_NIR];
    /* 唇口 ↔ ToF 互检（0x0206） */
    uint32_t lip_cfm_ms[2];       /* [0]=唇口无地面但 ToF 标称 [1]=唇口有地面但 ToF 无目标 */
    /* 结果 */
    uint8_t  edge_rise_mm;        /* I1 v1.2 edge_rise_mm（0x07 可改） */
    uint8_t  edge_ch;            /* 通道号 1~8，0=无 */
    uint8_t  edge_reason;
    uint8_t  edge_latch;
    uint8_t  edge_active;        /* 本 tick 触发条件仍成立 */
    uint8_t  obstacle_on;        /* 规则4 已上报过（条件消失后复位） */
    uint8_t  lip_latched;        /* 0x0206 已锁存：1=矛盾 2=ToF 无目标，0=无 */
    uint8_t  ban_mask;           /* 几何型禁行：后退完成/转向≥45°/30s */
    uint8_t  ban_hw_mask;        /* 硬件型禁行：只能断电或自检通过 */
    uint8_t  hw_lip;             /* 唇口恒无地面（硬件型，自检时看 ir[4]） */
    uint8_t  backoff_done;
    uint32_t t_edge, t_last_edge;
    /* 上报槽（robot 每 tick 取走） */
    uint8_t  ev_code, ev_arg;
    uint16_t new_fault;
    uint8_t  new_fault_sev;
    uint8_t  selftest_done;
} safety_t;

void     safety_init(safety_t *s, uint32_t now_ms);
/** 每 5ms 调一次；crc_burst = 连续 CRC 错包数；stall_l/r = 堵转标志 */
uint16_t safety_update(safety_t *s, const sensors_t *in, uint32_t now_ms,
                       uint8_t crc_burst, uint8_t stall_l, uint8_t stall_r);
void     safety_on_hb(safety_t *s, uint32_t now_ms);
void     safety_on_frame(safety_t *s, uint32_t now_ms);
void     safety_on_pi_alive(safety_t *s, uint32_t now_ms);
/** 收到合法 ARM：清锁存并进入 ARMED（急停仍按下 / 当前正在触发边缘则拒绝） */
int      safety_arm(safety_t *s, uint32_t now_ms);
uint16_t safety_raise(safety_t *s, uint16_t code, uint8_t sev);
void     safety_clear_events(safety_t *s);

/* ---- r_ref（I1 v1.2 tof_ref_mm / tof_ref_learn=boot_median_5） ---- */
/** 写入学习结果（NVS 回灌 / 上电中位数），idx=0..2 */
void     safety_set_ref(safety_t *s, int idx, uint16_t r_mm);
/** 0x07 换桌面：清学习标志，回落到标称值，重新学 */
void     safety_forget_ref(safety_t *s);
/** v3.2：重跑自检（0x07 触发）。硬件型禁行只有"该路恢复"才清；断电同样会清 */
void     safety_selftest_restart(safety_t *s, uint32_t now_ms);
/** r_ref 是否全部学完（bit0..2） */
uint8_t  safety_ref_ready(const safety_t *s);
/** 该方向是否被禁行（几何型或硬件型；dir: 0=前进 1=后退） */
int      safety_dir_banned(const safety_t *s, int dir);
/** 该方向是否被"硬件型"禁行（转向也解不掉） */
int      safety_dir_banned_hw(const safety_t *s, int dir);

/** A3：由"距上次边缘事件的时间"决定当前允许的最高速度 */
float    safety_vmax_cap(const safety_t *s, uint32_t now_ms);

#endif /* WALLE_SAFETY_H */
