idf_component_register(
    SRCS "bsp_io.c" "bsp_audio.c"
    INCLUDE_DIRS "include"
    REQUIRES lite_core esp_driver_gpio esp_driver_ledc esp_driver_mcpwm
             esp_driver_i2s esp_adc esp_timer
)
