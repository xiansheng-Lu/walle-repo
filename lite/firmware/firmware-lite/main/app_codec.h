#ifndef APP_CODEC_H
#define APP_CODEC_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* 音频编码：CONFIG_LITE_ENABLE_OPUS=1 走 Opus，否则 PCM 直通 */
esp_err_t app_codec_init(int sample_rate, int frame_ms);
bool      app_codec_opus_enabled(void);

/* 编码一帧 PCM（samples 个 int16），输出到 out（容量 out_cap），返回字节数；<0 出错 */
int app_codec_encode(const int16_t *pcm, int samples, uint8_t *out, int out_cap);

/* 解码一帧，输出 PCM 到 out（容量 samples*2 字节），返回样本数；<0 出错 */
int app_codec_decode(const uint8_t *data, int len, int16_t *out, int out_max_samples);

/* 编码器一帧的固定样本数（PCM 模式返回 frame_ms * rate / 1000） */
int app_codec_frame_samples(void);

#endif
