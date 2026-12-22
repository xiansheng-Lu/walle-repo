#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "lc_edge.h"
#include "lc_sr.h"
#include "lc_state.h"

/* 事件队列消息：只带事件码，附带一个整型参数（如指令 id） */
typedef struct {
    lc_event_t ev;
    int        arg;
} app_msg_t;

typedef struct {
    lc_sm_t          sm;
    lc_edge_t        edge;
    lc_sr_t          sr;
    QueueHandle_t    evq;
    QueueHandle_t    cmdq;
    volatile bool    selftest_ok;
    volatile bool    mn_window;     /* MultiNet 识别窗口（唤醒后 3s） */
    volatile uint32_t mn_window_t0;
} app_ctx_t;

void app_post(lc_event_t ev, int arg);
void app_post_cmd(lc_cmd_id_t id);

#endif
