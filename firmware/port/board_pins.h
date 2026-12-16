/**
 * @file board_pins.h
 * @brief ESP32-S3 引脚（对应 contracts/pinmap_v1.md §2）。改线只改这里。
 */
#ifndef WALLE_BOARD_PINS_H
#define WALLE_BOARD_PINS_H

/* 舵机 LEDC：4 个 timer × 2 通道 = 8 路，全部 50Hz */
#define PIN_SERVO_BASE   4      /* J1..J4 = GPIO4,5,6,7 */
#define PIN_SERVO_BASE2  15     /* J5..J8 = GPIO15,16,17,18 */

#define PIN_MOTOR_L_A    9      /* MCPWM0A → 左 IN1 */
#define PIN_MOTOR_L_B    10     /* MCPWM0B → 左 IN2 */
#define PIN_MOTOR_R_A    11     /* MCPWM1A → 右 IN1 */
#define PIN_MOTOR_R_B    12     /* MCPWM1B → 右 IN2 */

#define PIN_ENC_L_A      13
#define PIN_ENC_L_B      14
#define PIN_ENC_R_A      22
#define PIN_ENC_R_B      23

#define PIN_I2C_SDA      8
#define PIN_I2C_SCL      42
#define I2C_PORT_NUM     0
#define I2C_FREQ_HZ      400000

#define PIN_I2S0_BCLK    38     /* 麦克风 */
#define PIN_I2S0_WS      39
#define PIN_I2S0_DIN     40
#define PIN_I2S1_BCLK    43     /* 喇叭 */
#define PIN_I2S1_WS      44
#define PIN_I2S1_DOUT    48

#define PIN_UART_TX      47     /* → Pi RX */
#define PIN_UART_RX      24     /* ← Pi TX */
#define UART_PORT_NUM    1
#define UART_BAUD        3000000

#define PIN_WS2812       21
#define PIN_AMP_SD       41     /* 低=静音（下拉） */
#define PIN_EXEC_EN      25     /* 高=执行轨使能（下拉） */
#define PIN_PI_ALIVE     1
#define PIN_EXP_INT      2
#define PIN_KEY_BOOT     0

/* PCA9555（0x20）通道分配 */
/* I6 v1.1：PCA9555 16/16 用满，零备用 */
#define EXP_P0_0_TCRT_FL   0
#define EXP_P0_1_TCRT_FR   1
#define EXP_P0_2_TCRT_RL   2
#define EXP_P0_3_TCRT_RR   3
#define EXP_P0_4_ESTOP     4
#define EXP_P0_5_TCRT_LIP  5      /* v1.1 新增：前唇 8mm 否决通道 */
#define EXP_P0_6_CHRG      6
#define EXP_P0_7_NFAULT    7
#define EXP_P1_0_DONE      8
#define EXP_P1_1_XSHUT_R   9
#define EXP_P1_2_PI_RUN    10
#define EXP_P1_3_CAM_IND   11
#define EXP_P1_4_KEY_FUNC  12
#define EXP_P1_5_NSLEEP    13
#define EXP_P1_6_XSHUT_FR  14
#define EXP_P1_7_XSHUT_FL  15

#define PCA9555_ADDR    0x20
#define INA_EXEC_ADDR   0x40
#define INA_LOGIC_ADDR  0x41
#define MAX17048_ADDR   0x36

#endif /* WALLE_BOARD_PINS_H */
