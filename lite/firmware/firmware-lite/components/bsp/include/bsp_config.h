/* BSP 引脚与音频参数：与 pinmap-lite-v1.0.csv 逐行对应，改引脚只改这里 */
#ifndef BSP_CONFIG_H
#define BSP_CONFIG_H

/* ---- 按键 / 采样 ---- */
#define PIN_KEY_BOOT        0
#define PIN_VBAT_ADC        1
#define PIN_5V_ADC          2

/* ---- I2S 麦克风（INMP441，左声道） ---- */
#define PIN_MIC_BCLK        4
#define PIN_MIC_WS          5
#define PIN_MIC_DIN         6

/* ---- 电机 DRV8833 ---- */
#define PIN_MOT_L_IN1       7
#define PIN_MOT_L_IN2       8
#define PIN_MOT_R_IN1       9
#define PIN_MOT_R_IN2       10

/* ---- 舵机 ---- */
#define PIN_SERVO_YAW       11
#define PIN_SERVO_PITCH     12

/* ---- 防跌 IR ---- */
#define PIN_IR_L            13
#define PIN_IR_R            14

/* ---- I2S 功放 MAX98357 ---- */
#define PIN_SPK_BCLK        15
#define PIN_SPK_WS          16
#define PIN_SPK_DOUT        17
#define PIN_AMP_SD          18

/* ---- 眼灯 / RGB ---- */
#define PIN_EYE_PWM         21
#define PIN_RGB_R           41
#define PIN_RGB_G           42
#define PIN_RGB_B           47

/* ---- 电池 / 保护 ---- */
#define PIN_CHRG_STAT       38
#define PIN_MOT_OC          48

/* 禁用：19/20 USB、26-32 Flash、33-37 PSRAM、45/46 strapping */

/* ---- 音频参数 ---- */
#define APP_MIC_RATE        16000
#define APP_SPK_RATE        16000
#define APP_FRAME_MS        60
#define APP_FRAME_SAMPLES   (APP_MIC_RATE * APP_FRAME_MS / 1000)

#endif
