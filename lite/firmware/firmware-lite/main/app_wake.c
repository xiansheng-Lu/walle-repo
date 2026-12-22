/* 唤醒词（WakeNet）+ 本地指令（MultiNet）适配层
 *
 * 编译开关：CONFIG_LITE_ENABLE_SR
 *   =1 → 走 esp-sr；=0 → 空实现（宿主/首版默认，唤醒靠按键或云端）
 *
 * 说明：这里用的是 esp-sr 的经典接口（esp_wn_iface / esp_mn_iface），
 * 不依赖 AFE（还没有硬件 AEC，播放时靠半双工静音麦克风）。
 * 接口在 esp-sr v2.x 上按文档编写；若本地版本字段不同，见 FIRST_BUILD.md §6。
 */
#include "app_wake.h"
#include "esp_log.h"
#include <string.h>

#if CONFIG_LITE_ENABLE_SR

static const char *TAG = "wake";

#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_wn_iface.h"
#include "esp_wn_models.h"
#include "model_path.h"

static srmodel_list_t *s_models;
static model_iface_data_t *s_wn;
static model_iface_data_t *s_mn;
static const esp_mn_iface_t *s_mn_iface;

static int16_t s_wn_buf[1024];
static int     s_wn_len;
static int16_t s_mn_buf[1024];
static int     s_mn_len;

static volatile bool s_cmd_mode;
static volatile int  s_pending = -1;

esp_err_t app_wake_init(int sample_rate)
{
    if (sample_rate != 16000) {
        ESP_LOGE(TAG, "只支持 16k，当前 %d", sample_rate);
        return ESP_ERR_INVALID_ARG;
    }

    s_models = esp_srmodel_init("model");
    if (!s_models || s_models->num <= 0) {
        ESP_LOGE(TAG, "模型分区读取失败，检查 partitions.csv 的 model 分区");
        return ESP_ERR_NOT_FOUND;
    }

    const char *wn_name = esp_srmodel_filter(s_models, ESP_WN_PREFIX, CONFIG_LITE_SR_WN_MODEL);
    if (!wn_name) {
        ESP_LOGE(TAG, "找不到 WakeNet 模型 %s", CONFIG_LITE_SR_WN_MODEL);
        return ESP_ERR_NOT_FOUND;
    }
    s_wn = esp_wn_iface.create(wn_name, DET_MODE_90);
    if (!s_wn) return ESP_FAIL;

    const char *mn_name = esp_srmodel_filter(s_models, ESP_MN_PREFIX, ESP_MN_CHINESE);
    if (mn_name) {
        s_mn_iface = esp_mn_handle_from_name((char *)mn_name);
        if (s_mn_iface) {
            s_mn = s_mn_iface->create(mn_name, esp_wn_iface.get_samp_rate(s_wn));
            if (s_mn) {
                /* 8 条词条在 menuconfig 的 MultiNet 命令词里配，顺序必须与 lc_sr_map() 一致 */
                s_mn_iface->set_det_threshold(s_mn, 0.5f);
            }
        }
    } else {
        ESP_LOGW(TAG, "未找到中文 MultiNet 模型，只启用唤醒词");
    }

    ESP_LOGI(TAG, "wn=%s frame=%d, mn=%s frame=%d",
             wn_name, esp_wn_iface.get_frame_len(s_wn),
             mn_name ? mn_name : "-", s_mn ? s_mn_iface->get_frame_len(s_mn) : 0);
    return ESP_OK;
}

bool app_wake_available(void) { return s_wn != NULL; }

void app_wake_set_command_mode(bool on)
{
    s_cmd_mode = on;
    if (!on) s_mn_len = 0;
}

bool app_wake_feed(const int16_t *pcm, int samples)
{
    bool woke = false;

    if (!s_wn || !pcm || samples <= 0) return false;

    int wn_frame = esp_wn_iface.get_frame_len(s_wn);
    if (wn_frame <= 0 || wn_frame > (int)(sizeof(s_wn_buf) / sizeof(s_wn_buf[0]))) return false;

    for (int i = 0; i < samples; i++) {
        s_wn_buf[s_wn_len++] = pcm[i];
        if (s_wn_len == wn_frame) {
            s_wn_len = 0;
            if (esp_wn_iface.detect(s_wn, s_wn_buf) == WAKENET_DETECTED) {
                ESP_LOGI(TAG, "wake detected");
                woke = true;
            }
        }
    }

    if (s_cmd_mode && s_mn) {
        int mn_frame = s_mn_iface->get_frame_len(s_mn);
        if (mn_frame > 0 && mn_frame <= (int)(sizeof(s_mn_buf) / sizeof(s_mn_buf[0]))) {
            for (int i = 0; i < samples; i++) {
                s_mn_buf[s_mn_len++] = pcm[i];
                if (s_mn_len == mn_frame) {
                    s_mn_len = 0;
                    if (s_mn_iface->detect(s_mn, s_mn_buf) == ESP_MN_STATE_DETECTED) {
                        esp_mn_results_t *res = s_mn_iface->get_results(s_mn);
                        if (res && res->num > 0) {
                            s_pending = res->phrase_id[0];
                            ESP_LOGI(TAG, "cmd phrase_id=%d", s_pending);
                        }
                        s_mn_iface->clean(s_mn);
                    }
                }
            }
        }
    }
    return woke;
}

int app_wake_fetch_cmd(void)
{
    int p = s_pending;
    s_pending = -1;
    return p;
}

#else  /* !CONFIG_LITE_ENABLE_SR —— 空实现（宿主 / 首版默认） */

esp_err_t app_wake_init(int sample_rate) { (void)sample_rate; return ESP_ERR_NOT_SUPPORTED; }
bool      app_wake_available(void) { return false; }
bool      app_wake_feed(const int16_t *pcm, int samples) { (void)pcm; (void)samples; return false; }
int       app_wake_fetch_cmd(void) { return -1; }
void      app_wake_set_command_mode(bool on) { (void)on; }

#endif
