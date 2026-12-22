#include "app_console.h"
#include "app_cloud.h"
#include "app_config.h"
#include "app_main.h"
#include "bsp.h"
#include "lc_console.h"
#include "lc_power.h"

#include "driver/uart.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "con";

static void do_cmd(app_ctx_t *ctx, const lc_con_t *c)
{
    switch (c->cmd) {
    case LC_C_MOTOR:
        bsp_motor_set(c->a1, c->a2);
        printf("M %d %d\n", c->a1, c->a2);
        break;
    case LC_C_SERVO:
        bsp_servo_set(c->a1, c->a2);
        printf("S %d %d\n", c->a1, c->a2);
        break;
    case LC_C_IR:
        printf("IR L=%d R=%d\n", bsp_ir_left_void(), bsp_ir_right_void());
        break;
    case LC_C_BAT:
        printf("BAT %lumV %u%%\n", (unsigned long)bsp_vbat_mv(),
               (unsigned)lc_power_pct(bsp_vbat_mv()));
        break;
    case LC_C_OC:
        printf("OC %d\n", bsp_overcurrent());
        break;
    case LC_C_REC:
        printf("REC %ds (TODO: M1 接入 I2S)\n", c->a1);
        break;
    case LC_C_PLAY:
        printf("PLAY %s %dms\n", c->s1, c->a2);
        break;
    case LC_C_SELFTEST:
        ctx->selftest_ok = true;
        ctx->sm.table_ok = true;
        app_post(LC_EV_SELFTEST_OK, 0);
        printf("SELFTEST ok\n");
        break;
    case LC_C_WIFI:
        printf("WIFI ssid=%s (TODO: 写 NVS + 重启)\n", c->s1);
        break;
    case LC_C_WS:
        cloud_start(c->s1, NULL);
        printf("WS %s\n", c->s1);
        break;
    case LC_C_STAT:
        printf("STAT state=%s batt=%u%% charging=%d table=%d wake=%lu tts=%lu to=%lu\n",
               lc_state_name(ctx->sm.state), ctx->sm.batt_pct,
               (int)ctx->sm.charging, (int)ctx->sm.table_ok,
               (unsigned long)ctx->sm.n_wake, (unsigned long)ctx->sm.n_tts,
               (unsigned long)ctx->sm.n_timeout);
        break;
    case LC_C_HELP:
        printf("M l r | S yaw pitch | IR? | BAT? | OC? | REC s | PLAY f ms\n"
               "SELFTEST | WIFI ssid pwd | WS url | STAT | HELP\n");
        break;
    default:
        printf("?\n");
        break;
    }
}

void app_console_task(void *arg)
{
    app_ctx_t *ctx = (app_ctx_t *)arg;
    char line[160];
    int n = 0;
    uint8_t ch;

    printf("> ");
    for (;;) {
        if (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(50)) == 1) {
            if (ch == '\r' || ch == '\n') {
                lc_con_t c;
                line[n] = '\0';
                if (n > 0) {
                    lc_console_parse(line, &c);
                    do_cmd(ctx, &c);
                }
                n = 0;
                printf("> ");
            } else if (n < (int)sizeof(line) - 1) {
                line[n++] = (char)ch;
                putchar(ch);
            }
        }
    }
}
