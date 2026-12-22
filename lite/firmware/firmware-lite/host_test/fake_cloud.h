#ifndef HOST_FAKE_CLOUD_H
#define HOST_FAKE_CLOUD_H

#include "lc_proto.h"
#include "lc_state.h"

/* 内存版"云 + 链路"：设备→云 记 JSON/二进制计数，云→设备 投递 JSON */
#define FC_MAX 8

typedef struct {
    /* 设备 → 云 */
    char    d2s[FC_MAX][512];
    int     n_d2s;
    int     n_audio_frames;

    /* 云 → 设备 */
    char    s2d[FC_MAX][512];
    int     n_s2d;
    int     i_s2d;

    /* 最后一帧上行的原始字节（16B 头 + 负载），供测试解码校验 */
    unsigned char last_frame[64];
    int           last_frame_len;
} fc_t;

void fc_reset(fc_t *fc);

/* 设备侧发 JSON */
void fc_dev_send_json(fc_t *fc, const char *json);
/* 设备侧发一帧音频（按 16B 头 + 负载编码） */
void fc_dev_send_audio(fc_t *fc, const uint8_t *payload, int len);

/* 云侧下发 */
void fc_srv_json(fc_t *fc, const char *json);

/* 设备收包：解析一条，映射成事件并投给状态机；无包返回 LC_EV_NONE */
lc_event_t fc_poll(fc_t *fc, lc_sm_t *sm, uint32_t now_ms);

#endif
