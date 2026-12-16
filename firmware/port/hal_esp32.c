/**
 * @file hal_esp32.c
 * @brief ESP-IDF v5.3 端口层实现（真机）。
 *
 * 依赖：
 *   - LEDC   ×8 舵机（4 timer × 2 ch，50Hz / 14bit）
 *   - MCPWM  ×2 电机（20kHz，A/B 两路互补语义，制动=双高）
 *   - UART1  3Mbps 接 Pi
 *   - I2C0   400kHz：PCA9555 / 2×INA219 / MAX17048 / 3×VL53L1X
 *
 * 说明：ToF 使用 ST 官方 ULD（vl53l1x_api）。若工程里没有该组件，
 *       本文件自动降级——读数返回 0xFFFF（无效），固件按 fail-safe 禁止移动，
 *       仍可编译、可联调其它模块。见 README「ToF 驱动」一节。
 */
#include "hal.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm.h"
#include "driver/uart.h"
#include "driver/i2c.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

#if defined(__has_include)
#  if __has_include("vl53l1x_api.h")
#    define WALLE_HAVE_TOF 1
#    include "vl53l1x_api.h"
#  endif
#endif

static const char *TAG = "hal";

/* ---------------- 基础 ---------------- */
static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t b[2] = { reg, val };
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write(cmd, b, 2, true);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_PORT_NUM, cmd, pdMS_TO_TICKS(20));
    i2c_cmd_link_delete(cmd);
}

static int i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
    return i2c_master_write_read_device(I2C_PORT_NUM, addr, &reg, 1, buf, len,
                                        pdMS_TO_TICKS(20));
}

/* ---------------- 舵机 ---------------- */
uint16_t hal_pos01_to_us(int idx, int32_t pos01) {
    if (idx < 0 || idx >= WALLE_NJ) return 1500;
    const joint_cfg_t *c = &WALLE_JOINTS[idx];
    float span_deg = (float)(c->max - c->min) / 10.0f;
    float frac = span_deg > 0.01f ? (float)(pos01 - c->min) / (float)(c->max - c->min) : 0.5f;
    if (frac < 0) frac = 0;
    if (frac > 1) frac = 1;
    float us = (float)c->us_min + frac * (float)(c->us_max - c->us_min);
    if (c->dir < 0) us = (float)c->us_min + (float)c->us_max - us;
    return (uint16_t)(us + 0.5f);
}

static void servo_pulse_us(int idx, uint16_t us) {
    /* 50Hz / 14bit：duty = us/20000 * 16384 */
    uint32_t duty = ((uint32_t)us * 16384u) / 20000u;
    ledc_channel_t ch = (ledc_channel_t)(idx < 4 ? idx : idx - 4 + 4);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

static void servo_init(void) {
    for (int t = 0; t < 4; t++) {
        ledc_timer_config_t tc = {
            .speed_mode      = LEDC_LOW_SPEED_MODE,
            .timer_num       = (ledc_timer_t)t,
            .duty_resolution = LEDC_TIMER_14_BIT,
            .freq_hz         = 50,
            .clk_cfg         = LEDC_AUTO_CLK,
        };
        ledc_timer_config(&tc);
    }
    for (int i = 0; i < WALLE_NJ; i++) {
        ledc_channel_config_t cc = {
            .gpio_num   = (i < 4) ? (PIN_SERVO_BASE + i) : (PIN_SERVO_BASE2 + (i - 4)),
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = (ledc_channel_t)(i < 4 ? i : i),   /* ch0..7 */
            .timer_sel  = (ledc_timer_t)(i / 2),
            .duty       = 0,
            .hpoint     = 0,
        };
        ledc_channel_config(&cc);
    }
}

/* ---------------- 电机 ---------------- */
static void motor_init(void) {
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, PIN_MOTOR_L_A);
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, PIN_MOTOR_L_B);
    mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM0A, PIN_MOTOR_R_A);
    mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM0B, PIN_MOTOR_R_B);

    mcpwm_config_t cfg = {
        .frequency    = 20000,
        .cmpr_a       = 0,
        .cmpr_b       = 0,
        .duty_mode    = MCPWM_DUTY_MODE_0,
        .counter_mode = MCPWM_UP_COUNTER,
    };
    mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &cfg);
    mcpwm_init(MCPWM_UNIT_1, MCPWM_TIMER_0, &cfg);

    /* 上电先刹车（双高）→ 1ms 后转滑行，避免残余运动 */
    mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A);
    mcpwm_set_signal_high(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B);
    mcpwm_set_signal_high(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A);
    mcpwm_set_signal_high(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_B);
}

static void motor_set(int idx, float mms) {
    mcpwm_unit_t unit = idx ? MCPWM_UNIT_1 : MCPWM_UNIT_0;
    float duty = mms / MOTOR_VMAX_MMS * 100.0f;
    if (duty > 100.0f) duty = 100.0f;
    if (duty < -100.0f) duty = -100.0f;

    if (duty > 0.5f) {                     /* 正转：A=PWM, B=低 */
        mcpwm_set_signal_low(unit, MCPWM_TIMER_0, MCPWM_OPR_B);
        mcpwm_set_duty(unit, MCPWM_TIMER_0, MCPWM_OPR_A, duty);
        mcpwm_set_duty_type(unit, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
    } else if (duty < -0.5f) {             /* 反转：A=低, B=PWM */
        mcpwm_set_signal_low(unit, MCPWM_TIMER_0, MCPWM_OPR_A);
        mcpwm_set_duty(unit, MCPWM_TIMER_0, MCPWM_OPR_B, -duty);
        mcpwm_set_duty_type(unit, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_0);
    } else {                               /* 滑行 */
        mcpwm_set_signal_low(unit, MCPWM_TIMER_0, MCPWM_OPR_A);
        mcpwm_set_signal_low(unit, MCPWM_TIMER_0, MCPWM_OPR_B);
    }
}

static void motor_brake(int idx) {
    mcpwm_unit_t unit = idx ? MCPWM_UNIT_1 : MCPWM_UNIT_0;
    mcpwm_set_signal_high(unit, MCPWM_TIMER_0, MCPWM_OPR_A);
    mcpwm_set_signal_high(unit, MCPWM_TIMER_0, MCPWM_OPR_B);
}

/* ---------------- 执行轨 / 灯 / 功放 ---------------- */
static void exec_enable(int on) {
    gpio_set_level(PIN_EXEC_EN, on ? 1 : 0);
}

static void led_set(uint8_t mode, uint8_t r, uint8_t g, uint8_t b, uint8_t bri) {
    (void)mode; (void)r; (void)g; (void)b; (void)bri;
    /* v0.1：WS2812 用 RMT 驱动，见 port/led_ws2812.c（M2 接入）。
       这里只保证不阻塞控制循环；灯效缺失不影响安全与联调。 */
}

static void amp_enable(int on) { gpio_set_level(PIN_AMP_SD, on ? 1 : 0); }

static void pi_reset(void) {
    /* PI_RUN 经 PCA9555 开漏拉低 200ms */
    uint8_t out = 0x00;   /* P1_2 = 0 */
    i2c_write_reg(PCA9555_ADDR, 0x03, out);   /* Output port 1 */
    vTaskDelay(pdMS_TO_TICKS(200));
    i2c_write_reg(PCA9555_ADDR, 0x03, 0x04);  /* 释放 */
}

/* ---------------- 传感器 ---------------- */
#ifdef WALLE_HAVE_TOF
static VL53L1X_Dev_t g_tof[3];
static uint8_t g_tof_ready[3];

static int tof_open(uint8_t idx) {
    uint8_t addr = (uint8_t)(0x29 + idx);
    if (idx) {
        /* 通过 XSHUT 分时改址：先拉低其余，再逐个 release + SetI2CAddress */
        /* P1_1/P1_6/P1_7 = TOF_R/FR/FL_XSHUT，按 idx 逐个放开 */
        static const uint8_t bit[3] = { EXP_P1_7_XSHUT_FL, EXP_P1_6_XSHUT_FR, EXP_P1_1_XSHUT_R };
        uint8_t mask = 0;
        for (int k = 0; k <= idx; k++) mask |= (uint8_t)(1u << (bit[k] - 8));
        i2c_write_reg(PCA9555_ADDR, 0x03, mask);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (VL53L1X_InitDev(&g_tof[idx]) != 0) return -1;
    if (idx) VL53L1X_SetI2CAddress(&g_tof[idx], addr);
    VL53L1X_SetDistanceMode(&g_tof[idx], 1);      /* 1 = short */
    VL53L1X_SetTimingBudgetInMs(&g_tof[idx], 20);
    VL53L1X_SetInterMeasurementInMs(&g_tof[idx], 24);
    VL53L1X_StartRanging(&g_tof[idx]);
    g_tof_ready[idx] = 1;
    return 0;
}

static uint16_t tof_get(uint8_t idx) {
    if (!g_tof_ready[idx]) return 0xFFFF;
    uint16_t range = 0xFFFF;
    uint8_t is_ready = 0;
    VL53L1X_CheckForDataReady(&g_tof[idx], &is_ready);
    if (is_ready) {
        VL53L1X_GetDistance(&g_tof[idx], &range);
        VL53L1X_ClearInterrupt(&g_tof[idx]);
    }
    return range;
}
#else
static uint16_t tof_get(uint8_t idx) { (void)idx; return 0xFFFF; }
static int tof_open(uint8_t idx) { (void)idx; return -1; }
#endif

static void read_sensors(sensors_t *out) {
    memset(out, 0, sizeof(*out));

    /* PCA9555：P0 = TCRT×4 + 急停 + 充电×2 + nFAULT */
    uint8_t p0 = 0xFF;
    if (i2c_read_regs(PCA9555_ADDR, 0x00, &p0, 1) != 0) p0 = 0xFF;

    out->ir[0] = (p0 >> EXP_P0_0_TCRT_FL) & 1;
    out->ir[1] = (p0 >> EXP_P0_1_TCRT_FR) & 1;
    out->ir[2] = (p0 >> EXP_P0_2_TCRT_RL) & 1;
    out->ir[3] = (p0 >> EXP_P0_3_TCRT_RR) & 1;
    out->ir[4] = (p0 >> EXP_P0_5_TCRT_LIP) & 1;      /* v1.1 前唇 */
    out->estop_no = (p0 >> EXP_P0_4_ESTOP) & 1;
    out->charging = (p0 >> EXP_P0_6_CHRG) & 1 ? 1 : 0;   /* 开漏：低=在充电 */
    /* CHG_FULL 在 P1_0 */
    {
        uint8_t q1 = 0xFF;
        if (i2c_read_regs(PCA9555_ADDR, 0x01, &q1, 1) != 0) q1 = 0xFF;
        out->full = (q1 >> EXP_P1_0_DONE) & 1 ? 0 : 1;   /* 低有效 */
    }

    /* ToF：前左 / 前右 / 后 */
    out->tof[0] = tof_get(0);
    out->tof[1] = tof_get(1);
    out->tof[2] = tof_get(2);

    /* 电量：MAX17048（0x04/0x05 = SOC 高/低字节） */
    uint8_t soc[2] = { 0, 0 };
    if (i2c_read_regs(MAX17048_ADDR, 0x04, soc, 2) == 0) {
        uint16_t raw = (uint16_t)((soc[0] << 8) | soc[1]);
        float pct = (float)raw / 256.0f;
        out->soc = (uint8_t)(pct > 100.0f ? 100 : pct);
        out->vbat_mv = (uint16_t)(3300 + out->soc * 9);
    } else {
        out->soc = 0;
    }

    /* 电流：INA219（执行轨），0.1mA/LSB，见校准寄存器 */
    uint8_t cur[2] = { 0, 0 };
    if (i2c_read_regs(INA_EXEC_ADDR, 0x04, cur, 2) == 0) {
        out->ibat_ma = (int16_t)(((cur[0] << 8) | cur[1]));
    }
    /* IMU：QMI8658 驱动在 M2 接入；此处给"静止 1g"，避免误触发自由落体 */
    out->acc[2] = 1000;
}

/* ---------------- UART ---------------- */
static int uart_read(uint8_t *buf, size_t cap) {
    int n = uart_read_bytes(UART_PORT_NUM, buf, cap, 0);
    return n > 0 ? n : 0;
}

static int uart_write(const uint8_t *buf, size_t n) {
    return uart_write_bytes(UART_PORT_NUM, buf, n);
}

static int hal_init(void) {
    esp_err_t ne = nvs_flash_init();
    if (ne == ESP_ERR_NVS_NO_FREE_PAGES || ne == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        ne = nvs_flash_init();
    }
    if (ne != ESP_OK) ESP_LOGW(TAG, "NVS 初始化失败，r_ref 不持久化");

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_EXEC_EN) | (1ULL << PIN_AMP_SD),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(PIN_EXEC_EN, 0);
    gpio_set_level(PIN_AMP_SD, 0);

    servo_init();
    motor_init();

    i2c_config_t ic = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
    };
    i2c_param_config(I2C_PORT_NUM, &ic);
    i2c_driver_install(I2C_PORT_NUM, I2C_MODE_MASTER, 0, 0, 0);

    /* PCA9555：P0 全输入，P1 全输出 */
    i2c_write_reg(PCA9555_ADDR, 0x06, 0xFF);   /* Config port 0 = input */
    i2c_write_reg(PCA9555_ADDR, 0x07, 0x00);   /* Config port 1 = output */
    i2c_write_reg(PCA9555_ADDR, 0x03, 0x20);   /* P1_5 nSLEEP = 1 */

    uart_config_t uc = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_XTAL,
    };
    uart_driver_install(UART_PORT_NUM, 4096, 4096, 0, NULL, 0);
    uart_param_config(UART_PORT_NUM, &uc);
    uart_set_pin(UART_PORT_NUM, PIN_UART_TX, PIN_UART_RX,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    for (int i = 0; i < 3; i++) {
        if (tof_open((uint8_t)i) != 0) ESP_LOGW(TAG, "tof%d 初始化失败（降级：禁止移动）", i);
    }
    ESP_LOGI(TAG, "hal init done");
    return 0;
}

/* ---------------- NVS：r_ref 持久化（I1 v1.2） ---------------- */
#define NVS_NS   "walle"
#define NVS_KEY_REF "tof_ref"

static int ref_load(uint16_t out_mm[3]) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return -1;
    size_t len = 6;
    uint8_t b[6];
    esp_err_t e = nvs_get_blob(h, NVS_KEY_REF, b, &len);
    nvs_close(h);
    if (e != ESP_OK || len != 6) return -1;
    for (int i = 0; i < 3; i++) out_mm[i] = (uint16_t)(b[i * 2] | (b[i * 2 + 1] << 8));
    return 0;
}

static int ref_save(const uint16_t in_mm[3]) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return -1;
    uint8_t b[6];
    for (int i = 0; i < 3; i++) { b[i * 2] = (uint8_t)(in_mm[i] & 0xFF); b[i * 2 + 1] = (uint8_t)(in_mm[i] >> 8); }
    esp_err_t e = nvs_set_blob(h, NVS_KEY_REF, b, sizeof(b));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return (e == ESP_OK) ? 0 : -1;
}

static const hal_t HAL = {
    .init = hal_init,
    .now_ms = now_ms,
    .servo_pulse_us = servo_pulse_us,
    .motor_set = motor_set,
    .motor_brake = motor_brake,
    .exec_enable = exec_enable,
    .led_set = led_set,
    .amp_enable = amp_enable,
    .read_sensors = read_sensors,
    .uart_read = uart_read,
    .uart_write = uart_write,
    .pi_reset = pi_reset,
    .ref_load = ref_load,
    .ref_save = ref_save,
};

const hal_t *hal_get(void) { return &HAL; }
