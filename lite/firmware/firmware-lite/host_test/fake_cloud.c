#include "fake_cloud.h"
#include "lc_frame.h"
#include <stdio.h>
#include <string.h>

void fc_reset(fc_t *fc)
{
    memset(fc, 0, sizeof(*fc));
}

void fc_dev_send_json(fc_t *fc, const char *json)
{
    if (fc->n_d2s < FC_MAX) {
        snprintf(fc->d2s[fc->n_d2s], sizeof(fc->d2s[0]), "%s", json);
        fc->n_d2s++;
    }
}

void fc_dev_send_audio(fc_t *fc, const uint8_t *payload, int len)
{
    lc_frame_hdr_t h;
    int n = 0;

    memset(&h, 0, sizeof(h));
    h.version = LC_FRAME_VERSION;
    h.type = LC_FRAME_AUDIO;
    h.payload_len = (uint32_t)len;
    h.timestamp = 0;
    h.seq = (uint32_t)fc->n_audio_frames;

    n = lc_frame_encode(fc->last_frame, &h);
    if (n != LC_FRAME_HDR_LEN) return;
    if (len > 0 && payload && len <= (int)sizeof(fc->last_frame) - LC_FRAME_HDR_LEN) {
        memcpy(fc->last_frame + LC_FRAME_HDR_LEN, payload, (size_t)len);
        n += len;
    }
    fc->last_frame_len = n;
    fc->n_audio_frames++;
}

void fc_srv_json(fc_t *fc, const char *json)
{
    if (fc->n_s2d < FC_MAX) {
        snprintf(fc->s2d[fc->n_s2d], sizeof(fc->s2d[0]), "%s", json);
        fc->n_s2d++;
    }
}

lc_event_t fc_poll(fc_t *fc, lc_sm_t *sm, uint32_t now_ms)
{
    lc_msg_t msg;
    lc_event_t ev = LC_EV_NONE;

    if (fc->i_s2d >= fc->n_s2d) return LC_EV_NONE;

    if (!lc_proto_parse(fc->s2d[fc->i_s2d], strlen(fc->s2d[fc->i_s2d]), &msg)) {
        fc->i_s2d++;
        return LC_EV_NONE;
    }
    fc->i_s2d++;

    switch (msg.type) {
    case LC_MSG_HELLO:
        /* 只记录握手成功（session 由云链路层保存） */
        break;
    case LC_MSG_STT:
        snprintf(sm->last_stt, sizeof(sm->last_stt), "%s", msg.text);
        ev = LC_EV_STT;
        break;
    case LC_MSG_LLM:
        snprintf(sm->emotion, sizeof(sm->emotion), "%s", msg.emotion);
        ev = LC_EV_LLM;
        break;
    case LC_MSG_TTS:
        ev = (strcmp(msg.state, "stop") == 0 || strcmp(msg.state, "end") == 0)
             ? LC_EV_TTS_END : LC_EV_TTS_START;
        break;
    case LC_MSG_ABORT:
        ev = LC_EV_KEY_SHORT;
        break;
    default:
        break;
    }

    if (ev != LC_EV_NONE) lc_sm_event(sm, ev, now_ms);
    return ev;
}
