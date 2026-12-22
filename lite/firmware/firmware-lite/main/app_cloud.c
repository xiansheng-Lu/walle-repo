#include "app_cloud.h"
#include "app_config.h"
#include "app_codec.h"
#include "lc_frame.h"
#include "lc_proto.h"

#include "esp_log.h"
#include "esp_websocket_client.h"
#include <string.h>

static const char *TAG = "cloud";
static esp_websocket_client_handle_t s_cli;
static cloud_ev_cb_t s_cb;
static volatile bool s_connected;

/* 未接 Opus 编解码时，音频直通（服务端可配 format=pcm） */
static void on_text(const char *data, int len)
{
    lc_msg_t m;
    if (!lc_proto_parse(data, (size_t)len, &m)) {
        ESP_LOGW(TAG, "bad json (%d B)", len);
        return;
    }
    ESP_LOGI(TAG, "rx %s", m.type_str);

    switch (m.type) {
    case LC_MSG_STT:   ESP_LOGI(TAG, "stt: %s", m.text);        if (s_cb) s_cb(LC_EV_STT); break;
    case LC_MSG_LLM:   ESP_LOGI(TAG, "llm: %s", m.emotion);     if (s_cb) s_cb(LC_EV_LLM); break;
    case LC_MSG_TTS:
        if (s_cb) s_cb(strcmp(m.state, "start") == 0 ? LC_EV_TTS_START : LC_EV_TTS_END);
        break;
    case LC_MSG_ABORT: if (s_cb) s_cb(LC_EV_KEY_SHORT); break;
    case LC_MSG_HELLO: ESP_LOGI(TAG, "session %s", m.session); break;
    default: break;
    }
}

static void ws_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    esp_websocket_event_data_t *e = (esp_websocket_event_data_t *)data;
    (void)arg; (void)base;

    switch (id) {
    case WEBSOCKET_EVENT_CONNECTED:
        s_connected = true;
        ESP_LOGI(TAG, "ws connected");
        break;
    case WEBSOCKET_EVENT_DISCONNECTED:
        s_connected = false;
        ESP_LOGW(TAG, "ws disconnected");
        if (s_cb) s_cb(LC_EV_NET_LOST);
        break;
    case WEBSOCKET_EVENT_DATA:
        if (e->op_code == 0x1) {                       /* text */
            on_text((const char *)e->data_ptr, e->data_len);
        } else if (e->op_code == 0x2) {                /* binary audio */
            if (e->data_len >= LC_FRAME_HDR_LEN) {
                lc_frame_hdr_t h;
                if (lc_frame_decode((const uint8_t *)e->data_ptr, &h) == 0) {
                    /* TODO(M1): Opus 解码 → 写 s_pcm_ring；当前直接丢弃并计数 */
                    ESP_LOGD(TAG, "audio frame len=%u seq=%u", (unsigned)h.payload_len, (unsigned)h.seq);
                }
            }
        }
        break;
    default:
        break;
    }
}

esp_err_t cloud_start(const char *url, cloud_ev_cb_t cb)
{
    s_cb = cb;
    esp_websocket_client_config_t cfg = {
        .uri = url,
        .reconnect_timeout_ms = 3000,
        .network_timeout_ms = 8000,
    };
    s_cli = esp_websocket_client_init(&cfg);
    if (!s_cli) return ESP_FAIL;
    esp_websocket_register_events(s_cli, WEBSOCKET_EVENT_DATA, ws_event, NULL);
    return esp_websocket_client_start(s_cli);
}

bool cloud_connected(void) { return s_connected; }

esp_err_t cloud_send_json(const char *json)
{
    if (!s_cli || !s_connected) return ESP_ERR_INVALID_STATE;
    return esp_websocket_client_send_text(s_cli, json, (int)strlen(json), pdMS_TO_TICKS(1000));
}

esp_err_t cloud_send_pcm(const int16_t *pcm, int samples)
{
    uint8_t buf[LC_FRAME_HDR_LEN + APP_FRAME_SAMPLES * 2];
    lc_frame_hdr_t h = { .version = LC_FRAME_VERSION, .type = LC_FRAME_AUDIO };

    if (!s_cli || !s_connected) return ESP_ERR_INVALID_STATE;

    int n = app_codec_encode(pcm, samples, buf + LC_FRAME_HDR_LEN,
                             (int)sizeof(buf) - LC_FRAME_HDR_LEN);
    if (n < 0) return ESP_FAIL;

    h.payload_len = (uint32_t)n;
    lc_frame_encode(buf, &h);
    return esp_websocket_client_send_bin(s_cli, (const char *)buf,
                                         LC_FRAME_HDR_LEN + n, pdMS_TO_TICKS(500));
}

void cloud_abort(void)
{
    char j[64];
    lc_proto_build_abort(j, sizeof(j), NULL);
    cloud_send_json(j);
}
