#ifndef LC_CONSOLE_H
#define LC_CONSOLE_H

#include <stdbool.h>

typedef enum {
    LC_C_NONE = 0,
    LC_C_MOTOR,      /* M <l> <r> */
    LC_C_SERVO,      /* S <yaw> <pitch> */
    LC_C_IR,         /* IR? */
    LC_C_BAT,        /* BAT? */
    LC_C_OC,         /* OC? */
    LC_C_REC,        /* REC <s> */
    LC_C_PLAY,       /* PLAY <f> <ms> */
    LC_C_SELFTEST,   /* SELFTEST */
    LC_C_WIFI,       /* WIFI <ssid> <pwd> */
    LC_C_WS,         /* WS <url> */
    LC_C_STAT,       /* STAT */
    LC_C_HELP,
    LC_C_UNKNOWN
} lc_con_cmd_t;

typedef struct {
    lc_con_cmd_t cmd;
    int  a1, a2;
    char s1[96];
    char s2[64];
} lc_con_t;

lc_con_cmd_t lc_console_parse(const char *line, lc_con_t *out);
const char  *lc_console_name(lc_con_cmd_t c);

#endif
