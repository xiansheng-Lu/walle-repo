/* 音频编解码：Opus 与 PCM 直通二选一
 *
 * CONFIG_LITE_ENABLE_OPUS=0（默认）→ PCM 直通，服务端需派 format=pcm。
 * CONFIG_LITE_ENABLE_OPUS=1        → libopus 16k 单声道 60ms 帧。
 *   Opus 头文件来自 esp-extra / espressif 的 opus 组件（见 FIRST_BUILD.md §5）。
 */
#include "app_codec.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "codec";
static int s_rate = 16000;
static int s_frame_ms = 60;

#if CONFIG_LITE_ENABLE_OPUS
#include "opus.h"

static OpusEncoder *s_enc;
static OpusDecoder *s_dec;
static int s_err;

esp_err_t app_codec_init(int sample_rate, int frame_ms)
{
    s_rate = sample_rate;
    s_frame_ms = frame_ms;

    s_enc = opus_encoder_create(s_rate, 1, OPUS_APPLICATION_VOIP, &s_err);
    if (!s_enc || s_err != OPUS_OK) {
        ESP_LOGE(TAG, "encoder create failed: %d", s_err);
        s_enc = NULL;
        return ESP_FAIL;
    }
    opus_encoder_ctl(s_enc, OPUS_SET_BITRATE(24000));
    opus_encoder_ctl(s_enc, OPUS_SET_INBAND_FEC(1));
    opus_encoder_ctl(s_enc, OPUS_SET_PACKET_LOSS_PERC(10));

    s_dec = opus_decoder_create(s_rate, 1, &s_err);
    if (!s_dec || s_err != OPUS_OK) {
        ESP_LOGE(TAG, "decoder create failed: %d", s_err);
        s_dec = NULL;
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "opus %d Hz, %dms", s_rate, s_frame_ms);
    return ESP_OK;
}

bool app_codec_opus_enabled(void) { return s_enc != NULL; }

int app_codec_frame_samples(void) { return s_rate * s_frame_ms / 1000; }

int app_codec_encode(const int16_t *pcm, int samples, uint8_t *out, int out_cap)
{
    if (!s_enc) return -1;
    int n = opus_encode(s_enc, pcm, samples, out, out_cap);
    return (n < 0) ? -2 : n;
}

int app_codec_decode(const uint8_t *data, int len, int16_t *out, int out_max_samples)
{
    if (!s_dec) return -1;
    int n = opus_decode(s_dec, data, len, out, out_max_samples, 0);
    return (n < 0) ? -2 : n;
}

#else  /* PCM 直通 */

esp_err_t app_codec_init(int sample_rate, int frame_ms)
{
    s_rate = sample_rate;
    s_frame_ms = frame_ms;
    ESP_LOGI(TAG, "pcm passthrough %d Hz, %dms", s_rate, s_frame_ms);
    return ESP_OK;
}

bool app_codec_opus_enabled(void) { return false; }
int  app_codec_frame_samples(void) { return s_rate * s_frame_ms / 1000; }

int app_codec_encode(const int16_t *pcm, int samples, uint8_t *out, int out_cap)
{
    int bytes = samples * 2;
    if (bytes > out_cap) return -1;
    memcpy(out, pcm, (size_t)bytes);
    return bytes;
}

int app_codec_decode(const uint8_t *data, int len, int16_t *out, int out_max_samples)
{
    int samples = len / 2;
    if (samples > out_max_samples) return -1;
    memcpy(out, data, (size_t)samples * 2);
    return samples;
}

#endif
