idf_component_register(
    SRCS
        "espidf-esp32c3-bt-wifi.c"
        "bt.c"
        "serial_echo.c"
        "led_strip_encoder.c"
        "ws2812_status.c"
    INCLUDE_DIRS "."
    REQUIRES bt nvs_flash esp_driver_rmt esp_driver_gpio esp_driver_uart
)
