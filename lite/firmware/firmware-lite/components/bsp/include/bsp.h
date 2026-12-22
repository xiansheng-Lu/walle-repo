#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t bsp_init(void);
uint32_t  bsp_ms(void);

/* 电机：duty 千分比，-1000~1000；0 = 滑行 */
void bsp_motor_set(int l, int r);
void bsp_motor_brake(void);     /* IN1=IN2=1 短路制动 */

/* 舵机：角度 -70~70（yaw）/ -15~25（pitch） */
void bsp_servo_set(int yaw_deg, int pitch_deg);
void bsp_servo_center(void);

/* 眼灯 0~255 */
void bsp_eye_set(uint8_t level);

/* RGB：共阳，传 8bit 亮度 */
void bsp_led_set(uint8_t r, uint8_t g, uint8_t b);

/* IR：低=悬空 */
bool bsp_ir_left_void(void);
bool bsp_ir_right_void(void);

/* 电源 */
uint32_t bsp_vbat_mv(void);
uint32_t bsp_5v_mv(void);
bool     bsp_charging(void);
bool     bsp_overcurrent(void);

/* 音频 */
esp_err_t bsp_audio_init(void);
int  bsp_mic_read(int16_t *buf, int max_samples);          /* 阻塞到录满或超时 */
int  bsp_spk_write(const int16_t *buf, int samples);       /* 阻塞写完 */
void bsp_amp_enable(bool on);

#endif
