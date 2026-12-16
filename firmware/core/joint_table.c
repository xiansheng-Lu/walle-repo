/**
 * @file joint_table.c
 * @brief I1 关节表默认值（对应 contracts/joint_table_v1.json）。
 *        标定值运行时由 NVS 覆盖，不改这里。
 */
#include "walle_cfg.h"

const joint_cfg_t WALLE_JOINTS[WALLE_NJ] = {
    /* name          min   max   home  vmax  acc     ch dir us_min us_max db */
    { "neck_yaw",    -770,  770,    0, 1200, 400.0f, 0,  1, 700, 2300, 3 },
    { "neck_pitch",  -170,  270,    0,  900, 300.0f, 1,  1, 780, 2220, 3 },
    { "eye_l",       -130,  130,    0, 3000,1200.0f, 2,  1,1100, 1900, 2 },
    { "eye_r",       -130,  130,    0, 3000,1200.0f, 3, -1,1100, 1900, 2 },
    { "shoulder_l",    20,  880,   20, 1500, 500.0f, 4,  1, 600, 2400, 3 },
    { "shoulder_r",    20,  880,   20, 1500, 500.0f, 5, -1, 600, 2400, 3 },
    { "grip_l",        10,  190,  190,  400, 150.0f, 6,  1, 900, 2100, 2 },
    { "grip_r",        10,  190,  190,  400, 150.0f, 7, -1, 900, 2100, 2 },
};
