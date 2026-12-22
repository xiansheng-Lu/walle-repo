idf_component_register(
    SRCS "app_main.c" "app_cloud.c" "app_console.c"
    INCLUDE_DIRS "."
    REQUIRES lite_core bsp esp_websocket_client esp_driver_uart nvs_flash
)
