/**
 * @file walle_cfg.h
 * @brief 编译期常量：关节表、底盘几何、安全阈值。
 *
 * 数值来源：contracts/joint_table_v1.json（I1）+ electronics-design.md §2.4/§3.4。
 * 单位约定：位置一律 0.1 单位（0.1° / 0.1mm / 0.1mm/s），除显式标注 float 的物理量。
 * 本文件不依赖 ESP-IDF，主机测试直接包含。
 */
#ifndef WALLE_CFG_H
#define WALLE_CFG_H

#include <stdint.h>

#define WALLE_VERSION          "0.1.3"
#define WALLE_PI               3.14159265358979f
#define WALLE_PROTO_VER        1

/* ---------------- 关节表（I1） ---------------- */
#define WALLE_NJ              8
#define WALLE_JM1             0x10   /* 左履带 */
#define WALLE_JM2             0x11   /* 右履带 */

typedef struct {
    const char *name;
    int32_t min;        /* 0.1 单位，软限位 */
    int32_t max;
    int32_t home;
    int32_t vmax;       /* 0.1 单位/秒，峰值角速度 */
    float   acc;        /* 0.1 单位/s^2 */
    uint8_t ledc_ch;
    int8_t  dir;        /* +1 / -1，镜像安装 */
    uint16_t us_min;    /* 标定：最小脉宽 us */
    uint16_t us_max;
    uint16_t deadband_us;
} joint_cfg_t;

extern const joint_cfg_t WALLE_JOINTS[WALLE_NJ];

/* ---------------- 底盘几何 ---------------- */
#define CHASSIS_WHEEL_DIA_MM   23.0f      /* I1 v1.1：轮径 20→23 */
#define CHASSIS_GAUGE_MM       88.0f
#define CHASSIS_COUNTS_PER_MM  30.45f     /* I1 v1.1：2200 计/圈 ÷ 72.26mm */
#define CHASSIS_MASS_G         620.0f     /* I1 v1.1 */
#define MOTOR_VMAX_MMS         110.0f
#define MOTOR_VMAX_SAFE_MMS    80.0f      /* A3：30s 内有过边缘事件的上限 */
#define MOTOR_VMAX_GLASS_MMS   60.0f      /* 0x07 preset=glass */
#define MOTOR_AMAX_MMS2        300.0f
#define MOTOR_BRAKE_MMS2       3000.0f
#define MOTOR_STALL_MMS        5.0f
#define MOTOR_STALL_MS         200

/* ---------------- 安全（interface-baseline v3.1 §2.7 / §3.2 / §7.5） ---------------- */
/* 防跌落几何：h=28, θ=25°, 光斑 D=42.0mm（前缘前）, 镜头后缩 s=18.05, 标称斜距 r=66.25
 * RFC-15：删掉 c = sqrt(r²-h²)-s 与 edge_clear_mm，判据只认"相对 r_ref 的变化量"。
 *   规则1 Δr = r - r_ref > +40   → EDGE_STOP（锁存）
 *   规则2 r > 150 且 r_ref < 120 → EDGE_STOP（绝对兜底，锁存）
 *   规则3 无效/无目标 连续 2 帧   → EDGE_STOP + 该方向禁行（锁存）
 *   规则4 Δr < -40               → 停车（障碍/台阶，不锁存，可 ARM 续行）
 *   规则5 其余                   → 正常
 */
#define TOF_HEIGHT_MM          28.0f
#define TOF_SPOT_MM            42.0f
#define TOF_REF_DEFAULT_MM     66.25f     /* I1 v1.2 tof_ref_mm，未学习时按标称值 */
#define EDGE_LOOKAHEAD_MM      42         /* 光斑落点（v1.0 的 55 作废） */
#define EDGE_RISE_MM           40         /* I1 v1.2 edge_rise_mm（规则1，0x07 可改） */
#define EDGE_RISE_FRAMES       2          /* I1 v1.2 edge_rise_frames */
#define EDGE_ABS_MM            150        /* I1 v1.2 edge_abs_mm（规则2） */
#define EDGE_ABS_GUARD_REF_MM  120        /* I1 v1.2 edge_abs_guard_ref_mm */
#define OBSTACLE_FALL_MM       (-40)      /* I1 v1.2 obstacle_fall_mm（规则4） */
#define TOF_INVALID_FRAMES     2          /* 规则3：无效回波连续帧数 */
#define REF_LEARN_POINTS       5          /* r_ref 上电 5 点中位数 */
#define REF_LEARN_INTERVAL_MS  600        /* 5 点 / 3s */
#define REF_LEARN_STATIC_MS    3000
#define LIP_TOF_AGREE_MM       20         /* 唇口与 ToF 互检：|r-r_ref|<20 视为"仍标称" */
#define LIP_TOF_FAIL_MS        900        /* 互检 B（唇口有地面但 ToF 无目标）确认窗：
                                             * 留够 20mm 后退把光斑拉回台面的时间，
                                             * 避免"真边缘"被误判成 ToF 故障 */
#define EDGE_CONFIRM_MS        23         /* 20ms 采样 + 2ms 判定 + 1ms 动作 = 2 帧 */
#define EDGE_JUMP_MM           40         /* 兼容旧名：等于 EDGE_RISE_MM */
#define IR_CONFIRM_MS          3          /* TCRT 失地 3ms（否决） */
#define EDGE_STOP_MM           30         /* 验收：停车后距桌沿 */
#define TOF_VALID_MIN_MM       40
#define TOF_VALID_MAX_MM       400
#define TOF_INVALID_HOLD_MS    100       /* 兼容旧名：规则3 已改按帧，保留给日志 */
#define TOF_STALE_MS           100
#define TCRT_LOST_MS           3
#define EDGE_BACKOFF_MM        20        /* A2：后退 20mm（原 25） */
#define FWD_BURST_MAX          2         /* I1 v1.2 fwd_burst_max（ARM 不清零） */
#define FWD_BURST_CLEAR_S      30        /* I1 v1.2 fwd_burst_clear_s */
#define FWD_BURST_CLEAR_TURN_DEG 45      /* I1 v1.2 fwd_burst_clear_turn_deg */
#define FWD_BURST_TURN_MAX_DEG 90        /* 0x0207 锁存期间单次转向 ≤90° */
#define FWD_BURST_TURN_VMAX_MMS 60       /* 0x0207 锁存期间转向 vmax 0.06 m/s */
#define FWD_BURST_MOVE_MIN_MM  5         /* "实际位移 >5mm 的前进"才 +1 */
#define EDGE_QUIET_MS          3000      /* A3：3s 无事件才允许 110mm/s */
#define EDGE_PENALTY_MS        30000     /* A3：30s 内有事件 → 80mm/s */
#define MOVE_MAX_MM            200
#define REVERSE_MAX_MM         40
#define REVERSE_VMAX_MMS       50
#define SPIN_VMAX_DPS          60          /* 原地转向 60°/s */
#define HB_TIMEOUT_MS          300
#define PI_ALIVE_TIMEOUT_MS    1500
#define CRC_BURST_LIMIT        5
#define SAFETY_PERIOD_MS       5
#define MOTION_PERIOD_MS       20
#define STATE_PERIOD_MS        50

/* 电池门限（%） */
#define BATT_WARN_PCT          15
#define BATT_NOMOVE_PCT        8
#define BATT_SHUTDOWN_PCT      3

/* 夹爪 */
#define GRIP_PWM_LIMIT_PCT     40
#define GRIP_CURRENT_MA        350

/* 协议限幅 */
#define EYE_AHEAD_MS           80
#define SEG_MIN_DUR_MS         40
#define SEG_MAX_N              32

/* 缓动峰值系数：dur 必须按峰值速度算 */
#define SEG_PEAK_FACTOR        1.5f      /* I3 v1.1：dur ≥ 1.5Δ/vmax */
#define PEAK_FACTOR_SCURVE     1.5f
#define PEAK_FACTOR_LINEAR     1.0f
#define PEAK_FACTOR_QUINTIC    1.875f
#define PEAK_FACTOR_TRAPEZ     1.25f

#endif /* WALLE_CFG_H */
