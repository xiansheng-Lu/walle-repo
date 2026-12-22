#include "lc_console.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int ci_eq(const char *a, const char *b)
{
    while (*a && *b) {
        int ca = tolower((unsigned char)*a);
        int cb = tolower((unsigned char)*b);
        if (ca != cb) return 0;
        a++; b++;
    }
    return *a == '\0' && *b == '\0';
}

static const char *C_NAME[] = {
    "none", "M", "S", "IR?", "BAT?", "OC?", "REC", "PLAY",
    "SELFTEST", "WIFI", "WS", "STAT", "HELP", "UNKNOWN"
};

const char *lc_console_name(lc_con_cmd_t c)
{
    return (c <= LC_C_UNKNOWN) ? C_NAME[c] : "?";
}

/* 取下一个 token，返回剩余指针 */
static char *next_tok(char **p)
{
    char *s = *p, *t;
    while (*s == ' ' || *s == '\t') s++;
    if (!*s) { *p = s; return NULL; }
    t = s;
    while (*t && *t != ' ' && *t != '\t') t++;
    if (*t) { *t = '\0'; t++; }
    *p = t;
    return s;
}

lc_con_cmd_t lc_console_parse(const char *line, lc_con_t *out)
{
    char buf[192];
    char *p, *tok;
    size_t n;

    if (!line || !out) return LC_C_NONE;
    memset(out, 0, sizeof(*out));
    out->cmd = LC_C_UNKNOWN;

    n = strlen(line);
    if (n == 0) return LC_C_NONE;
    if (n >= sizeof(buf)) return LC_C_UNKNOWN;
    memcpy(buf, line, n + 1);

    /* 去尾换行 */
    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) buf[--n] = '\0';
    p = buf;

    tok = next_tok(&p);
    if (!tok) return LC_C_NONE;

    if (ci_eq(tok, "M")) {
        char *a = next_tok(&p), *b = next_tok(&p);
        if (!a || !b) { out->cmd = LC_C_UNKNOWN; return out->cmd; }
        out->cmd = LC_C_MOTOR;
        out->a1 = atoi(a); out->a2 = atoi(b);
    } else if (ci_eq(tok, "S")) {
        char *a = next_tok(&p), *b = next_tok(&p);
        if (!a || !b) { out->cmd = LC_C_UNKNOWN; return out->cmd; }
        out->cmd = LC_C_SERVO;
        out->a1 = atoi(a); out->a2 = atoi(b);
    } else if (ci_eq(tok, "IR?")) {
        out->cmd = LC_C_IR;
    } else if (ci_eq(tok, "BAT?")) {
        out->cmd = LC_C_BAT;
    } else if (ci_eq(tok, "OC?")) {
        out->cmd = LC_C_OC;
    } else if (ci_eq(tok, "REC")) {
        char *a = next_tok(&p);
        out->cmd = LC_C_REC;
        out->a1 = a ? atoi(a) : 0;
    } else if (ci_eq(tok, "PLAY")) {
        char *a = next_tok(&p), *b = next_tok(&p);
        out->cmd = LC_C_PLAY;
        if (a) snprintf(out->s1, sizeof(out->s1), "%s", a);
        out->a2 = b ? atoi(b) : 0;
    } else if (ci_eq(tok, "SELFTEST")) {
        out->cmd = LC_C_SELFTEST;
    } else if (ci_eq(tok, "WIFI")) {
        char *a = next_tok(&p), *b = next_tok(&p);
        out->cmd = LC_C_WIFI;
        if (a) snprintf(out->s1, sizeof(out->s1), "%s", a);
        if (b) snprintf(out->s2, sizeof(out->s2), "%s", b);
    } else if (ci_eq(tok, "WS")) {
        char *a = next_tok(&p);
        out->cmd = LC_C_WS;
        if (a) snprintf(out->s1, sizeof(out->s1), "%s", a);
    } else if (ci_eq(tok, "STAT")) {
        out->cmd = LC_C_STAT;
    } else if (ci_eq(tok, "HELP")) {
        out->cmd = LC_C_HELP;
    }
    return out->cmd;
}
