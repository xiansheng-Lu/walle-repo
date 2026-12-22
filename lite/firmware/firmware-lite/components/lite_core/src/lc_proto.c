#include "lc_proto.h"
#include <stdio.h>
#include <string.h>

static const char *T_NAME[LC_MSG_MAX] = {
    "unknown", "hello", "listen", "stt", "llm", "tts", "abort", "iot"
};

const char *lc_msg_type_name(lc_msg_type_t t)
{
    return (t < LC_MSG_MAX) ? T_NAME[t] : "?";
}

/* 找 "key" 后的值起点（跳过空白与冒号） */
static const char *find_val(const char *s, const char *key)
{
    char pat[32];
    const char *p = s;
    if (strlen(key) + 3 > sizeof(pat)) return NULL;
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    while ((p = strstr(p, pat)) != NULL) {
        const char *q = p + strlen(pat);
        while (*q == ' ' || *q == '\t' || *q == '\r' || *q == '\n') q++;
        if (*q == ':') {
            q++;
            while (*q == ' ' || *q == '\t' || *q == '\r' || *q == '\n') q++;
            return q;
        }
        p += strlen(pat);
    }
    return NULL;
}

static bool parse_str(const char *s, const char *key, char *out, size_t cap)
{
    const char *p = find_val(s, key);
    size_t i = 0;
    if (!p || *p != '"' || cap == 0) return false;
    p++;
    while (*p && *p != '"') {
        char c = *p++;
        if (c == '\\' && *p) {
            char e = *p++;
            switch (e) {
            case 'n': c = '\n'; break;
            case 't': c = '\t'; break;
            case 'r': c = '\r'; break;
            case '"': c = '"';  break;
            case '\\': c = '\\'; break;
            case '/': c = '/';  break;
            case 'u': {                        /* 只保留原文，转码交给上层 */
                int k;
                if (i + 2 < cap) { out[i++] = '\\'; out[i++] = 'u'; }
                for (k = 0; k < 4 && p[k]; k++) {
                    if (i + 1 < cap) out[i++] = p[k];
                }
                p += k;
                continue;
            }
            default: c = e; break;
            }
        }
        if (i + 1 < cap) out[i++] = c;
    }
    out[i] = '\0';
    return true;
}

static bool parse_int(const char *s, const char *key, int *out)
{
    const char *p = find_val(s, key);
    int v = 0;
    bool neg = false, any = false;
    if (!p) return false;
    if (*p == '-') { neg = true; p++; }
    while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; any = true; }
    if (!any) return false;
    *out = neg ? -v : v;
    return true;
}

bool lc_proto_parse(const char *buf, size_t len, lc_msg_t *out)
{
    char tmp[1024];
    size_t n;

    if (!buf || !out) return false;
    memset(out, 0, sizeof(*out));

    n = (len < sizeof(tmp) - 1) ? len : sizeof(tmp) - 1;
    memcpy(tmp, buf, n);
    tmp[n] = '\0';

    if (!parse_str(tmp, "type", out->type_str, sizeof(out->type_str))) return false;

    if      (!strcmp(out->type_str, "hello"))  out->type = LC_MSG_HELLO;
    else if (!strcmp(out->type_str, "listen")) out->type = LC_MSG_LISTEN;
    else if (!strcmp(out->type_str, "stt"))    out->type = LC_MSG_STT;
    else if (!strcmp(out->type_str, "llm"))    out->type = LC_MSG_LLM;
    else if (!strcmp(out->type_str, "tts"))    out->type = LC_MSG_TTS;
    else if (!strcmp(out->type_str, "abort"))  out->type = LC_MSG_ABORT;
    else if (!strcmp(out->type_str, "iot"))    out->type = LC_MSG_IOT;
    else                                       out->type = LC_MSG_UNKNOWN;

    parse_str(tmp, "text",    out->text,    sizeof(out->text));
    parse_str(tmp, "emotion", out->emotion, sizeof(out->emotion));
    parse_str(tmp, "state",   out->state,   sizeof(out->state));
    parse_str(tmp, "mode",    out->mode,    sizeof(out->mode));
    parse_str(tmp, "session_id", out->session, sizeof(out->session));
    parse_int(tmp, "sample_rate",    &out->sample_rate);
    parse_int(tmp, "frame_duration", &out->frame_duration);
    parse_int(tmp, "channels",       &out->channels);

    return true;
}

int lc_proto_build_hello(char *out, size_t cap, int sample_rate, int channels, int frame_ms)
{
    return snprintf(out, cap,
        "{\"type\":\"hello\",\"version\":1,\"transport\":\"websocket\","
        "\"audio_params\":{\"format\":\"opus\",\"sample_rate\":%d,"
        "\"channels\":%d,\"frame_duration\":%d}}",
        sample_rate, channels, frame_ms);
}

int lc_proto_build_listen(char *out, size_t cap, const char *state,
                          const char *mode, const char *wake)
{
    if (wake && wake[0])
        return snprintf(out, cap,
            "{\"type\":\"listen\",\"state\":\"%s\",\"mode\":\"%s\",\"detect\":\"%s\"}",
            state, mode, wake);
    return snprintf(out, cap,
        "{\"type\":\"listen\",\"state\":\"%s\",\"mode\":\"%s\"}", state, mode);
}

int lc_proto_build_abort(char *out, size_t cap, const char *session)
{
    if (session && session[0])
        return snprintf(out, cap, "{\"type\":\"abort\",\"session_id\":\"%s\"}", session);
    return snprintf(out, cap, "{\"type\":\"abort\"}");
}
