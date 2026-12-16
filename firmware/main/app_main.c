/**
 * @file app_main.c
 * @brief 单任务 5ms 控制循环：收帧 → 采传感器 → 状态机 → 执行器 → 回帧。
 *
 * 为什么单任务：防跌落判定与电机输出必须在同一时间基准上，一个循环里做完
 * 最不容易出现"判定用了旧数据、输出用了新数据"的竞态。5ms @240MHz 余量充足
 * （实测 WCET 约 1.1ms，见 electronics-design.md §3.2）。
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"

#include "hal.h"
#include "../core/robot.h"

static const char *TAG = "walle";
static robot_t s_robot;

/* 舵机死区：与上次相同的脉宽不重复下发（省保持电流、消啸叫） */
static uint16_t s_last_us[WALLE_NJ];

static void actuate(const hal_t *hal, const robot_t *r) {
    for (int i = 0; i < WALLE_NJ; i++) {
        int32_t pos = motion_pos01(&r->mo, i);
        uint16_t us = hal_pos01_to_us(i, pos);
        uint16_t db = WALLE_JOINTS[i].deadband_us;
        uint16_t diff = (uint16_t)(us > s_last_us[i] ? us - s_last_us[i] : s_last_us[i] - us);
        if (diff >= db || s_last_us[i] == 0) {
            hal->servo_pulse_us(i, us);
            s_last_us[i] = us;
        }
    }

    if (r->mo.braking) {
        hal->motor_brake(0);
        hal->motor_brake(1);
    } else {
        hal->motor_set(0, r->mo.m[0].v);
        hal->motor_set(1, r->mo.m[1].v);
    }

    hal->exec_enable(r->exec_on ? 1 : 0);
    hal->led_set(r->led_mode, r->led_rgb[0], r->led_rgb[1], r->led_rgb[2], r->led_bri);
}

static void control_task(void *arg) {
    (void)arg;
    const hal_t *hal = hal_get();
    uint8_t rx[512], tx[1024];
    TickType_t last = xTaskGetTickCount();
    uint32_t last_log = 0;
    sensors_t sen;

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SAFETY_PERIOD_MS));
        uint32_t t = hal->now_ms();

        /* 1) 收：一次把 FIFO 抽干，避免 3Mbps 下积压 */
        for (int k = 0; k < 4; k++) {
            int n = hal->uart_read(rx, sizeof(rx));
            if (n <= 0) break;
            robot_rx(&s_robot, rx, (size_t)n, t);
        }

        /* 2) 采 */
        hal->read_sensors(&sen);
        robot_sensors(&s_robot, &sen, t);

        /* 3) 判 + 算 */
        robot_tick(&s_robot, t);

        /* 4) 出 */
        actuate(hal, &s_robot);

        /* 5) 回帧 */
        size_t n;
        while ((n = robot_tx_pop(&s_robot, tx, sizeof(tx))) > 0) {
            hal->uart_write(tx, n);
        }

        /* 6) r_ref 学习完成 → 落 NVS（I1 v1.2） */
        if (s_robot.ref_dirty && hal->ref_save) {
            s_robot.ref_dirty = 0;
            if (hal->ref_save(s_robot.sf.tof_ref) == 0)
                ESP_LOGI(TAG, "r_ref 已存 NVS：%u/%u/%u mm",
                         s_robot.sf.tof_ref[0], s_robot.sf.tof_ref[1], s_robot.sf.tof_ref[2]);
        }

        if ((t - last_log) > 5000) {
            last_log = t;
            ESP_LOGI(TAG, "st=%d arm=%d soc=%u x=%.1fmm tof=%u/%u/%u ref=%u/%u ir=%u%u%u%u%u burst=%u",
                     s_robot.sf.state, s_robot.sf.armed, s_robot.sen.soc,
                     (double)s_robot.mo.x_mm, s_robot.sen.tof[0], s_robot.sen.tof[1],
                     s_robot.sen.tof[2], s_robot.sf.tof_ref[0], s_robot.sf.tof_ref[1],
                     s_robot.sen.ir[0], s_robot.sen.ir[1], s_robot.sen.ir[2],
                     s_robot.sen.ir[3], s_robot.sen.ir[4], s_robot.fwd_burst);
        }
    }
}

void app_main(void) {
    const hal_t *hal = hal_get();
    ESP_ERROR_CHECK(hal->init() == 0 ? ESP_OK : ESP_FAIL);

    robot_init(&s_robot, hal->now_ms());
    /* NVS 里有 r_ref 就直接用，没有则上电 5 点中位数学习（I1 v1.2） */
    uint16_t ref[3];
    if (hal->ref_load && hal->ref_load(ref) == 0) {
        robot_set_ref(&s_robot, ref);
        ESP_LOGI(TAG, "r_ref 来自 NVS：%u/%u/%u mm", ref[0], ref[1], ref[2]);
    }
    ESP_LOGI(TAG, "walle firmware v%s, proto v%d", WALLE_VERSION, WALLE_PROTO_VER);

    xTaskCreatePinnedToCore(control_task, "walle_ctl", 8192, NULL, 20, NULL, 1);
}
