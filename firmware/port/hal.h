/**
 * @file hal.h
 * @brief 端口层接口。真机实现 = hal_esp32.c（+ sensors_esp32.c），主机实现 = test/host_sim.c。
 *
 * 约定：本层只做"电平/总线 ↔ 物理量"，所有策略都在 core/。
 */
#ifndef WALLE_HAL_H
#define WALLE_HAL_H

#include <stdint.h>
#include <stddef.h>
#include "../core/safety.h"

typedef struct {
    int      (*init)(void);
    uint32_t (*now_ms)(void);
    void     (*servo_pulse_us)(int idx, uint16_t us);   /* idx 0..7 */
    void     (*motor_set)(int idx, float mms);          /* idx 0=左 1=右 */
    void     (*motor_brake)(int idx);
    void     (*exec_enable)(int on);
    void     (*led_set)(uint8_t mode, uint8_t r, uint8_t g, uint8_t b, uint8_t bri);
    void     (*amp_enable)(int on);
    void     (*read_sensors)(sensors_t *out);
    int      (*uart_read)(uint8_t *buf, size_t cap);    /* 非阻塞，返回字节数 */
    int      (*uart_write)(const uint8_t *buf, size_t n);
    void     (*pi_reset)(void);
    /** I1 v1.2：r_ref 持久化（NVS）。返回 0=成功；未实现时指针为 NULL */
    int      (*ref_load)(uint16_t out_mm[3]);
    int      (*ref_save)(const uint16_t in_mm[3]);
} hal_t;

const hal_t *hal_get(void);

/* 把 0.1° 位置换算成舵机脉宽（含 dir 与标定） */
uint16_t hal_pos01_to_us(int idx, int32_t pos01);

#endif /* WALLE_HAL_H */
