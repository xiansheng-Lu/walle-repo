#include "bsp.h"
#include "bsp_config.h"
#include "lc_power.h"
#include "lc_config.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_prelude.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "bsp";
static adc_oneshot_unit_handle_t s_adc;
static mcpwm_cmpr_handle_t s_cmp[2];

/* ---------------- 初始化 ---------------- */
static void motor_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_MOT_L_IN1) | (1ULL << PIN_MOT_L_IN2) |
                        (1ULL << PIN_MOT_R_IN1) | (1ULL << PIN_MOT_R_IN2),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    /* 20kHz PWM：MCPWM 两路，IN1/IN2 各一根，占空比决定方向与速度 */
    mcpwm_timer_handle_t tmr[2];
    for (int i = 0; i < 2; i++) {
        mcpwm_timer_config_t tc = {
            .group_id = 0, .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
            .resolution_hz = 1000000, .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
            .period_ticks = 50,               /* 1MHz / 20kHz */
        };
        ESP_ERROR_CHECK(mcpwm_new_timer(&tc, &tmr[i]));

        mcpwm_operator_config_t oc = { .group_id = 0 };
        mcpwm_oper_handle_t oper;
        ESP_ERROR_CHECK(mcpwm_new_operator(&oc, &oper));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, tmr[i]));

        mcpwm_comparator_config_t cc = { .flags.update_cmp_on_tez = true };
        ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &cc, &s_cmp[i]));

        mcpwm_generator_config_t gc = { .gen_gpio_num = (i == 0) ? PIN_MOT_L_IN1 : PIN_MOT_R_IN1 };
        mcpwm_gen_handle_t gen;
        ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gc, &gen));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen,
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen,
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmp[i], MCPWM_GEN_ACTION_LOW)));
        ESP_ERROR_CHECK(mcpwm_timer_start_stop(tmr[i], MCPWM_TIMER_START_NO_STOP));
    }
    /* IN2 用普通 GPIO：正转 IN2=0；反转 IN2=1（方向脚由 motor_set 处理） */
}

static void servo_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_14_BIT, .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {
            .gpio_num = (i == 0) ? PIN_SERVO_YAW : PIN_SERVO_PITCH,
            .speed_mode = LEDC_LOW_SPEED_MODE, .channel = (ledc_channel_t)i,
            .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }
    bsp_servo_center();
}

static void pwm_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_1,
        .duty_resolution = LEDC_TIMER_8_BIT, .freq_hz = 20000, .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = {
        .gpio_num = PIN_EYE_PWM, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_2, .timer_sel = LEDC_TIMER_1, .duty = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&c));

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_RGB_R) | (1ULL << PIN_RGB_G) | (1ULL << PIN_RGB_B),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    bsp_led_set(0, 0, 0);
}

static void input_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_IR_L) | (1ULL << PIN_IR_R) | (1ULL << PIN_MOT_OC),
        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    gpio_config_t chrg = {
        .pin_bit_mask = (1ULL << PIN_CHRG_STAT),
        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&chrg));

    gpio_config_t amp = {
        .pin_bit_mask = (1ULL << PIN_AMP_SD),
        .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&amp));
    gpio_set_level(PIN_AMP_SD, 0);      /* 上电静音 */
}

static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t u = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&u, &s_adc));
    adc_oneshot_chan_cfg_t c = {
        .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_CHANNEL_0, &c));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_CHANNEL_1, &c));
}

esp_err_t bsp_init(void)
{
    motor_init();
    servo_init();
    pwm_init();
    input_init();
    adc_init();
    ESP_LOGI(TAG, "bsp init done (%s)", "lite v0.2");
    return ESP_OK;
}

uint32_t bsp_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* ---------------- 电机 ---------------- */
void bsp_motor_set(int l, int r)
{
    int dl = (l >= 0) ? l : -l;
    int dr = (r >= 0) ? r : -r;
    if (dl > 1000) dl = 1000;
    if (dr > 1000) dr = 1000;

    gpio_set_level(PIN_MOT_L_IN2, (l < 0) ? 1 : 0);
    gpio_set_level(PIN_MOT_R_IN2, (r < 0) ? 1 : 0);
    mcpwm_comparator_set_compare_value(s_cmp[0], (uint32_t)(dl * 50 / 1000));
    mcpwm_comparator_set_compare_value(s_cmp[1], (uint32_t)(dr * 50 / 1000));
}

void bsp_motor_brake(void)
{
    /* 短路制动：IN1=IN2=1 */
    mcpwm_comparator_set_compare_value(s_cmp[0], 50);
    mcpwm_comparator_set_compare_value(s_cmp[1], 50);
    gpio_set_level(PIN_MOT_L_IN2, 1);
    gpio_set_level(PIN_MOT_R_IN2, 1);
}

/* ---------------- 舵机 ---------------- */
static uint32_t deg_to_duty(int deg, int min_deg, int max_deg)
{
    /* 500~2500us @50Hz, 14bit(=16384 对应 20ms) */
    if (deg < min_deg) deg = min_deg;
    if (deg > max_deg) deg = max_deg;
    int us = 1500 + (deg * 2000) / (max_deg - min_deg);
    return (uint32_t)((us * 16384) / 20000);
}

void bsp_servo_set(int yaw_deg, int pitch_deg)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, deg_to_duty(yaw_deg, -70, 70));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, deg_to_duty(pitch_deg, -15, 25));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

void bsp_servo_center(void) { bsp_servo_set(0, 0); }

/* ---------------- 灯 ---------------- */
void bsp_eye_set(uint8_t level)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, level);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
}

void bsp_led_set(uint8_t r, uint8_t g, uint8_t b)
{
    /* 共阳，低电平亮 */
    gpio_set_level(PIN_RGB_R, r ? 0 : 1);
    gpio_set_level(PIN_RGB_G, g ? 0 : 1);
    gpio_set_level(PIN_RGB_B, b ? 0 : 1);
}

/* ---------------- 输入 ---------------- */
bool bsp_ir_left_void(void)  { return gpio_get_level(PIN_IR_L) == 0; }
bool bsp_ir_right_void(void) { return gpio_get_level(PIN_IR_R) == 0; }
bool bsp_charging(void)      { return gpio_get_level(PIN_CHRG_STAT) == 0; }
bool bsp_overcurrent(void)   { return gpio_get_level(PIN_MOT_OC) == 0; }

uint32_t bsp_vbat_mv(void)
{
    int raw = 0;
    if (adc_oneshot_read(s_adc, ADC_CHANNEL_0, &raw) != ESP_OK) return 0;
    return lc_power_mv((uint16_t)raw, 12, LC_ADC_VREF_MV, LC_VDIV_TOP_K, LC_VDIV_BOT_K);
}

uint32_t bsp_5v_mv(void)
{
    int raw = 0;
    if (adc_oneshot_read(s_adc, ADC_CHANNEL_1, &raw) != ESP_OK) return 0;
    /* 100k/33k，输入 1.25V 满量程 */
    uint32_t v = lc_power_mv((uint16_t)raw, 12, LC_ADC_VREF_MV, 100, 33);
    return v;
}
