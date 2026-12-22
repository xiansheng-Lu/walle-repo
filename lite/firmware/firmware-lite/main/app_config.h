/* 应用层配置：引脚/音频参数来自 bsp_config.h，这里只放 app 自己的东西 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "bsp_config.h"
#include "lc_config.h"

/* 默认服务端（可用 WS 命令覆盖，存 NVS） */
#define APP_WS_URL_DEFAULT  "ws://192.168.1.9:8000/xiaozhi/v1/"

#endif
