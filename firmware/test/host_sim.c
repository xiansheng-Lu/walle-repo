/**
 * @file host_sim.c
 * @brief 把真实的固件 core 跑在主机上，通过 stdio 收发 UART 帧。
 *
 * 与 tools/fake_mcu 的差别：fake_mcu 是 Python 重写的模型，
 * 这个是**同一份 C 代码**（真机上只换 port 层），因此算法侧可以用它做
 * "协议一致性 + 行为一致性"的双重验证。
 *
 *   ./host_sim.out [--edge 320] [--soc 96] [--estop]
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/select.h>
#include <math.h>

#include "../core/robot.h"

static robot_t g_r;
static float   g_edge_a = 320.0f, g_edge_b = 320.0f;
static uint8_t g_soc = 96;
static uint8_t g_estop = 0;

static void fill_sensors(uint32_t t) {
    sensors_t s;
    memset(&s, 0, sizeof(s));
    uint16_t f = (g_edge_a > (float)EDGE_LOOKAHEAD_MM) ? 66u : 700u;
    uint16_t b = (g_edge_b > (float)EDGE_LOOKAHEAD_MM) ? 66u : 700u;
    s.tof[0] = f; s.tof[1] = f; s.tof[2] = b;
    for (int i = 0; i < WALLE_NIR; i++) s.ir[i] = 1;
    if (g_edge_a <= 8.0f) { s.ir[0] = 0; s.ir[1] = 0; s.ir[4] = 0; }
    if (g_edge_b <= 8.0f) { s.ir[2] = 0; s.ir[3] = 0; }
    s.acc[2] = 1000;
    s.vbat_mv = (uint16_t)(3300 + g_soc * 9);
    s.soc = g_soc;
    s.ibat_ma = 300;
    s.estop_no = g_estop;
    robot_sensors(&g_r, &s, t);
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--edge") && i + 1 < argc) g_edge_a = g_edge_b = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--soc") && i + 1 < argc) g_soc = (uint8_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--estop")) g_estop = 1;
    }
    robot_init(&g_r, 0);
    fprintf(stderr, "[walle-sim] v%s edge=%.0fmm soc=%u%%\n",
            WALLE_VERSION, g_edge_a, g_soc);

    uint32_t t = 0;
    uint8_t ibuf[512], obuf[1024];
    for (;;) {
        fd_set rf;
        FD_ZERO(&rf); FD_SET(0, &rf);
        struct timeval tv = { 0, 5000 };          /* 5ms */
        int rv = select(1, &rf, NULL, NULL, &tv);
        if (rv > 0) {
            ssize_t n = read(0, ibuf, sizeof(ibuf));
            if (n > 0) robot_rx(&g_r, ibuf, (size_t)n, t);
            else if (n == 0) break;               /* EOF */
        }

        t += 5;
        fill_sensors(t);
        robot_tick(&g_r, t);
        g_edge_a = 320.0f - g_r.mo.x_mm;
        g_edge_b = 320.0f + g_r.mo.x_mm;

        size_t n;
        while ((n = robot_tx_pop(&g_r, obuf, sizeof(obuf))) > 0) {
            if (write(1, obuf, n) != (ssize_t)n) return 1;
        }
        fflush(stdout);
    }
    return 0;
}
