#include "bsp.h"
#include "bsp_config.h"
#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_log.h"

static const char *TAG = "bsp_audio";
static i2s_chan_handle_t s_rx, s_tx;

esp_err_t bsp_audio_init(void)
{
    /* ---- 麦克风 I2S0 RX ---- */
    i2s_chan_config_t rxc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    rxc.dma_desc_num = 6;
    rxc.dma_frame_num = 240;
    ESP_ERROR_CHECK(i2s_new_channel(&rxc, NULL, &s_rx));

    i2s_std_config_t rxs = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(APP_MIC_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = PIN_MIC_BCLK, .ws = PIN_MIC_WS,
            .dout = I2S_GPIO_UNUSED, .din = PIN_MIC_DIN,
            .invert_flags = { false, false, false },
        },
    };
    rxs.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;   /* INMP441 L/R 接 GND */
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx, &rxs));
    ESP_ERROR_CHECK(i2s_channel_enable(s_rx));

    /* ---- 功放 I2S1 TX ---- */
    i2s_chan_config_t txc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    txc.dma_desc_num = 6;
    txc.dma_frame_num = 240;
    ESP_ERROR_CHECK(i2s_new_channel(&txc, &s_tx, NULL));

    i2s_std_config_t txs = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(APP_SPK_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = PIN_SPK_BCLK, .ws = PIN_SPK_WS,
            .dout = PIN_SPK_DOUT, .din = I2S_GPIO_UNUSED,
            .invert_flags = { false, false, false },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &txs));
    ESP_ERROR_CHECK(i2s_channel_enable(s_tx));

    ESP_LOGI(TAG, "audio %d/%d Hz, %dms frame", APP_MIC_RATE, APP_SPK_RATE, APP_FRAME_MS);
    return ESP_OK;
}

int bsp_mic_read(int16_t *buf, int max_samples)
{
    static int32_t tmp[512];
    size_t got = 0;
    int n;

    if (max_samples > (int)(sizeof(tmp) / sizeof(tmp[0]))) max_samples = (int)(sizeof(tmp) / sizeof(tmp[0]));
    if (i2s_channel_read(s_rx, tmp, (size_t)max_samples * sizeof(int32_t), &got, pdMS_TO_TICKS(200)) != ESP_OK)
        return 0;

    n = (int)(got / sizeof(int32_t));
    /* INMP441 是 24bit 左对齐在 32bit 里，取高 16bit */
    for (int i = 0; i < n; i++) buf[i] = (int16_t)(tmp[i] >> 14);
    return n;
}

int bsp_spk_write(const int16_t *buf, int samples)
{
    size_t written = 0;
    if (i2s_channel_write(s_tx, buf, (size_t)samples * sizeof(int16_t), &written,
                          pdMS_TO_TICKS(200)) != ESP_OK)
        return 0;
    return (int)(written / sizeof(int16_t));
}

void bsp_amp_enable(bool on)
{
    gpio_set_level(PIN_AMP_SD, on ? 1 : 0);
}
