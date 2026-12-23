/* Lite 固件 v0.1：10 个 FreeRTOS 任务 + 状态机骨架
 * 任务划分与 firmware-design-lite-v1.0.md §2 一致 */
#include "app_cloud.h"
#include "app_codec.h"
#include "app_wake.h"
#include "app_config.h"
#include "app_console.h"
#include "app_main.h"
#include "bsp.h"
#include "lc_cmd.h"
#include "lc_edge.h"
#include "lc_power.h"
#include "lc_proto.h"
#include "lc_sr.h"
#include "lc_state.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "app";
static app_ctx_t s_ctx;
static uint8_t   s_batt_pct = 100;

/* ---------------- 工具 ---------------- */
void app_post(lc_event_t ev, int arg)
{
    app_msg_t m = { .ev = ev, .arg = arg };
    if (s_ctx.evq) xQueueSend(s_ctx.evq, &m, 0);
}

void app_post_cmd(lc_cmd_id_t id)
{
    if (s_ctx.cmdq) xQueueSend(s_ctx.cmdq, &id, 0);
}

static void on_cloud_ev(lc_event_t ev) { app_post(ev, 0); }

static void sm_action_cb(lc_action_t a, void *user)
{
    (void)user;
    switch (a) {
    case LC_ACT_HEAD_UP:    bsp_servo_set(0, 20); break;
    case LC_ACT_HEAD_MID:   bsp_servo_set(0, 0);  break;
    case LC_ACT_EYE_BREATH: /* 由 led 任务做呼吸 */ break;
    case LC_ACT_EYE_FLASH3: bsp_eye_set(255); break;
    case LC_ACT_EYE_OFF:    bsp_eye_set(0); break;
    case LC_ACT_STOP_ALL:   bsp_motor_set(0, 0); bsp_servo_center(); bsp_amp_enable(false); break;
    case LC_ACT_MIC_ON:     break;                 /* 麦克风常开，靠半双工门控 */
    case LC_ACT_MIC_OFF:    break;
    case LC_ACT_PLACEHOLDER: bsp_amp_enable(true);  /* TODO: 播 150ms "嗯？" */ break;
    case LC_ACT_LED_LOCAL:  bsp_led_set(0, 0, 64); break;
    case LC_ACT_LED_FAULT:  bsp_led_set(64, 0, 0); break;
    case LC_ACT_FAIL_BEEP:  bsp_led_set(0, 0, 0); break;
    default: break;
    }
}

static void sm_enter_cb(lc_state_t from, lc_state_t to, void *user)
{
    (void)user;
    ESP_LOGI(TAG, "%s -> %s", lc_state_name(from), lc_state_name(to));
    if (to == LC_LISTEN) {
        s_ctx.mn_window = true;
        s_ctx.mn_window_t0 = bsp_ms();
        char j[160];
        lc_proto_build_listen(j, sizeof(j), "detect", "auto", "你好小智");
        cloud_send_json(j);
    }
    if (to == LC_IDLE || to == LC_LOCAL) {
        s_ctx.mn_window = false;          /* 窗口只在唤醒后开 */
        app_wake_set_command_mode(false);
    }
}

/* ---------------- T7 防跌（最高优先级） ---------------- */
static void t_ir(void *arg)
{
    (void)arg;
    bool brake, back;
    for (;;) {
        bool changed = lc_edge_step(&s_ctx.edge, bsp_ms(),
                                    bsp_ir_left_void(), bsp_ir_right_void(),
                                    &brake, &back);
        if (brake) {
            bsp_motor_brake();
            app_post(LC_EV_EDGE, 0);
            ESP_LOGW(TAG, "EDGE brake");
        } else if (back) {
            bsp_motor_set(-400, -400);          /* 40mm/s 后退 */
        } else if (changed) {
            bsp_motor_set(0, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(LC_IR_SAMPLE_MS));
    }
}

/* ---------------- T5 状态机 ---------------- */
static void t_state(void *arg)
{
    (void)arg;
    app_msg_t m;
    for (;;) {
        if (xQueueReceive(s_ctx.evq, &m, pdMS_TO_TICKS(50)) == pdTRUE) {
            lc_sm_event(&s_ctx.sm, m.ev, bsp_ms());
        }
        lc_sm_tick(&s_ctx.sm, bsp_ms());

        /* 3s 窗口到期就关掉 MultiNet，避免常开误识别 */
        if (s_ctx.mn_window && !lc_sr_window_open(bsp_ms(), s_ctx.mn_window_t0, LC_SR_WIN_MS)) {
            s_ctx.mn_window = false;
            app_wake_set_command_mode(false);
        }
    }
}

/* ---------------- T6 运动执行（指令步骤序列） ---------------- */
typedef struct { const lc_cmd_def_t *def; int idx; uint32_t t0; } seq_t;
static seq_t s_seq;

static void t_motion(void *arg)
{
    (void)arg;
    lc_cmd_id_t id;
    for (;;) {
        if (s_seq.def == NULL && xQueueReceive(s_ctx.cmdq, &id, pdMS_TO_TICKS(20)) == pdTRUE) {
            lc_reject_t r = lc_cmd_check(id, &s_ctx.sm);
            if (r != LC_REJECT_OK) {
                s_ctx.sm.n_reject++;
                ESP_LOGW(TAG, "cmd %s reject=%d", lc_cmd_name(id), r);
            } else {
                s_seq.def = lc_cmd_def(id);
                s_seq.idx = 0;
                s_seq.t0 = bsp_ms();
                ESP_LOGI(TAG, "cmd %s start", lc_cmd_name(id));
            }
        }
        if (s_seq.def) {
            const lc_step_desc_t *st = &s_seq.def->steps[s_seq.idx];
            if (st->step == LC_STEP_NONE) { s_seq.def = NULL; continue; }
            if (bsp_ms() - s_seq.t0 >= st->dur_ms) {
                switch (st->step) {
                case LC_STEP_FORWARD:
                    if (lc_edge_forward_blocked(&s_ctx.edge)) bsp_motor_set(0, 0);
                    else bsp_motor_set(300, 300);
                    break;
                case LC_STEP_SPIN:    bsp_motor_set(300, -300); break;
                case LC_STEP_BACK:    bsp_motor_set(-300, -300); break;
                case LC_STEP_STOP:    bsp_motor_set(0, 0); break;
                case LC_STEP_HEAD_UP:   bsp_servo_set(0, st->arg ? st->arg : 20); break;
                case LC_STEP_HEAD_DOWN: bsp_servo_set(0, st->arg); break;
                case LC_STEP_HEAD_MID:  bsp_servo_set(0, 0); break;
                case LC_STEP_EYE_MAX:   bsp_eye_set(255); break;
                case LC_STEP_EYE_BREATH:bsp_eye_set(80); break;
                case LC_STEP_EYE_OFF:   bsp_eye_set(0); break;
                default: break;
                }
                s_seq.idx++;
                s_seq.t0 = bsp_ms();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ---------------- T1 采集 ---------------- */
static void t_audio_in(void *arg)
{
    (void)arg;
    static int16_t pcm[APP_FRAME_SAMPLES];
    for (;;) {
        int n = bsp_mic_read(pcm, APP_FRAME_SAMPLES);
        if (n <= 0) continue;

        uint32_t now = bsp_ms();

        /* 唤醒词命中 → 进 WAKING，并打开 3s 本地指令窗口 */
        if (app_wake_feed(pcm, n)) {
            app_post(LC_EV_WAKE, 0);
            s_ctx.mn_window = true;
            s_ctx.mn_window_t0 = now;
            app_wake_set_command_mode(true);
            continue;
        }

        /* 8 条本地指令：串口/按键之外的语音入口 */
        int idx = app_wake_fetch_cmd();
        if (idx >= 0) {
            uint32_t win = s_ctx.mn_window ? LC_SR_WIN_MS : 0;
            if (lc_sr_window_open(now, s_ctx.mn_window_t0, win) && !lc_sr_locked(&s_ctx.sr, now)) {
                int id = lc_sr_map(idx);
                if (id >= 0) {
                    ESP_LOGI(TAG, "local cmd idx=%d -> %s", idx, lc_cmd_name((lc_cmd_id_t)id));
                    app_post_cmd((lc_cmd_id_t)id);
                }
            } else if (lc_sr_note_misfire(&s_ctx.sr, now)) {
                ESP_LOGW(TAG, "误唤醒过多，冷却 %u 分钟", LC_SR_LOCKOUT_MS / 60000u);
                app_wake_set_command_mode(false);
            }
        }

        /* 半双工：播放时不上行 */
        if (s_ctx.sm.state == LC_LISTEN && lc_sm_mic_allowed(&s_ctx.sm)) {
            cloud_send_pcm(pcm, n);
        }
    }
}

/* ---------------- T2 播放 ---------------- */
static void t_audio_out(void *arg)
{
    (void)arg;
    static int16_t pcm[APP_FRAME_SAMPLES * 4];
    for (;;) {
        /* TODO(M1): 从下行环形缓冲取一段 → app_codec_decode → bsp_spk_write */
        (void)pcm;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ---------------- T3 云链路监护 ---------------- */
static void t_cloud(void *arg)
{
    (void)arg;
    static bool was_up;
    for (;;) {
        bool up = cloud_connected();
        if (up != was_up) {
            was_up = up;
            app_post(up ? LC_EV_NET_OK : LC_EV_NET_LOST, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ---------------- T4 舵机平滑（占位） ---------------- */
static void t_servo(void *arg)
{
    (void)arg;
    for (;;) vTaskDelay(pdMS_TO_TICKS(100));
}

/* ---------------- T10 电源监护 ---------------- */
static void t_monitor(void *arg)
{
    (void)arg;
    uint32_t acc = 0;
    int cnt = 0;
    for (;;) {
        uint32_t mv = bsp_vbat_mv();
        acc += mv; cnt++;
        if (cnt >= 5) {
            uint8_t raw = lc_power_pct(acc / (uint32_t)cnt);
            acc = 0; cnt = 0;
            if (lc_power_apply(&s_batt_pct, raw, LC_BATT_HYST_PCT)) {
                s_ctx.sm.batt_pct = s_batt_pct;
                ESP_LOGI(TAG, "batt %u%%", (unsigned)s_batt_pct);
                if (s_batt_pct < LC_BATT_CRIT_PCT) app_post(LC_EV_LOWBATT, 0);
            }
            s_ctx.sm.charging = bsp_charging();
            if (bsp_overcurrent()) app_post(LC_EV_OVERCURRENT, 0);
            if (bsp_5v_mv() < 4600) app_post(LC_EV_5VSAG, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ---------------- T9 灯效 ---------------- */
static void t_led(void *arg)
{
    (void)arg;
    uint8_t lv = 0;
    int dir = 1;
    for (;;) {
        if (s_ctx.sm.state == LC_IDLE || s_ctx.sm.state == LC_FOLLOW) {
            lv = (uint8_t)(lv + dir * 6);
            if (lv > 200) dir = -1;
            if (lv < 40)  dir = 1;
            bsp_eye_set(lv);
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ---------------- 启动 ---------------- */
void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    bsp_init();
    bsp_audio_init();

    s_ctx.evq = xQueueCreate(32, sizeof(app_msg_t));
    s_ctx.cmdq = xQueueCreate(8, sizeof(lc_cmd_id_t));
    lc_sm_init(&s_ctx.sm, bsp_ms());
    lc_edge_init(&s_ctx.edge);
    lc_sr_init(&s_ctx.sr);
    app_codec_init(APP_MIC_RATE, APP_FRAME_MS);
    if (app_wake_init(APP_MIC_RATE) != ESP_OK) {
        ESP_LOGW(TAG, "唤醒词未启用（CONFIG_LITE_ENABLE_SR=0 或模型缺失），靠按键/云端触发");
    }
    s_ctx.sm.on_action = sm_action_cb;
    s_ctx.sm.on_enter = sm_enter_cb;
    s_ctx.sm.table_ok = true;                 /* M1 改为 IR 自检结果 */
    s_ctx.sm.batt_pct = 100;

    cloud_start(APP_WS_URL_DEFAULT, on_cloud_ev);

    xTaskCreatePinnedToCore(t_ir,       "ir",       3072, NULL, 21, NULL, 0);
    xTaskCreatePinnedToCore(t_audio_in, "ain",      4096, NULL,  9, NULL, 1);
    xTaskCreatePinnedToCore(t_audio_out,"aout",     4096, NULL,  9, NULL, 1);
    xTaskCreatePinnedToCore(t_state,    "state",    4096, NULL,  8, NULL, 0);
    xTaskCreatePinnedToCore(t_motion,   "motion",   3072, NULL,  7, NULL, 0);
    xTaskCreatePinnedToCore(t_cloud,    "cloud",    3072, NULL,  6, NULL, 0);
    xTaskCreatePinnedToCore(t_servo,    "servo",    2048, NULL,  5, NULL, 0);
    xTaskCreatePinnedToCore(t_monitor,  "mon",      3072, NULL,  4, NULL, 0);
    xTaskCreatePinnedToCore(app_console_task, "con",3072, &s_ctx, 3, NULL, 0);
    xTaskCreatePinnedToCore(t_led,      "led",      2048, NULL,  2, NULL, 0);

    ESP_LOGI(TAG, "lite v0.2 boot, 10 tasks");
}
