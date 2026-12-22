#ifndef LC_PROTO_H
#define LC_PROTO_H

#include <stdbool.h>
#include <stddef.h>

typedef enum {
    LC_MSG_UNKNOWN = 0,
    LC_MSG_HELLO,
    LC_MSG_LISTEN,
    LC_MSG_STT,
    LC_MSG_LLM,
    LC_MSG_TTS,
    LC_MSG_ABORT,
    LC_MSG_IOT,
    LC_MSG_MAX
} lc_msg_type_t;

typedef struct {
    lc_msg_type_t type;
    char type_str[16];
    char text[192];
    char emotion[24];
    char state[16];
    char mode[16];
    char session[48];
    int  sample_rate;
    int  frame_duration;
    int  channels;
} lc_msg_t;

/* 解析服务端 JSON（type/stt/llm/tts/hello/listen/abort/iot 子集） */
bool lc_proto_parse(const char *buf, size_t len, lc_msg_t *out);

int  lc_proto_build_hello(char *out, size_t cap, int sample_rate, int channels, int frame_ms);
int  lc_proto_build_listen(char *out, size_t cap, const char *state, const char *mode, const char *wake);
int  lc_proto_build_abort(char *out, size_t cap, const char *session);

const char *lc_msg_type_name(lc_msg_type_t t);

#endif
