#ifndef LC_CONFIG_H
#define LC_CONFIG_H

/* 所有阈值集中在此，禁止在业务代码里散落魔数。
 * 数值来源：firmware-design-lite-v1.0.md §2/§3/§5 */

/* ---- 时间常数 (ms) ---- */
#define LC_BOOT_MS              300
#define LC_SELFTEST_MS          500
#define LC_HEAD_UP_MS           400    /* WAKING 占位，等首包 */
#define LC_LISTEN_SILENCE_MS    700    /* 断句静音 */
#define LC_LISTEN_NO_SPEECH_MS  3000   /* 唤醒后没人说话 */
#define LC_THINK_TIMEOUT_MS     8000   /* LLM 兜底 */
#define LC_FOLLOW_MS            5000   /* 播完注视 */
#define LC_NET_LOST_DEBOUNCE_MS 5000
#define LC_FAULT_COOLDOWN_MS    10000

/* ---- 防跌 ---- */
#define LC_IR_SAMPLE_MS         5
#define LC_IR_DEBOUNCE_FRAMES   2      /* 2 帧 = 10ms */
#define LC_EDGE_BACKOFF_MS      375    /* 15mm @ 0.04m/s */
#define LC_EDGE_LOCKOUT_MS      500
#define LC_EDGE_BACKOFF_MMPS    40     /* 后退速度 0.04 m/s */
#define LC_EDGE_SELFTEST_N      3

/* ---- 电池 ---- */
#define LC_BATT_LOW_PCT         15
#define LC_BATT_CRIT_PCT        8
#define LC_BATT_HYST_PCT        5
#define LC_ADC_BITS             12
#define LC_ADC_VREF_MV          1100   /* 11dB 衰减时的参考，需标定 */
#define LC_VDIV_TOP_K           100
#define LC_VDIV_BOT_K           100

/* ---- 语音 ---- */
#define LC_MN_WINDOW_MS         3000   /* 唤醒后开 MultiNet 的窗口 */
#define LC_MN_WINDOW_LOCAL_MS   8000   /* 断网时放宽 */
#define LC_WAKE_MIN_INTERVAL_MS 1000

/* ---- 电机 ---- */
#define LC_MOTOR_RAMP_MS        300
#define LC_MOTOR_DEADBAND       80     /* duty 千分比死区 */
#define LC_WHEEL_BASE_MM        100
#define LC_SPEED_MMPS_MAX       100

#endif
