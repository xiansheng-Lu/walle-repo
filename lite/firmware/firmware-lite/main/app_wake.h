#ifndef APP_WAKE_H
#define APP_WAKE_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* 唤醒词 + 本地命令识别（esp-sr）；未启用时全部为空实现 */

esp_err_t app_wake_init(int sample_rate);
bool      app_wake_available(void);

/* 送入一帧 PCM，返回 true 表示命中唤醒词 */
bool app_wake_feed(const int16_t *pcm, int samples);

/* 取一条已识别命令的下标（0~7），无则 -1 */
int app_wake_fetch_cmd(void);

/* 唤醒后进入命令识别窗口；窗口关闭后回到只听唤醒词 */
void app_wake_set_command_mode(bool on);

#endif
