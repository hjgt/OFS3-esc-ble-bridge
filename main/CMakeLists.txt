idf_component_register(
    SRCS "bridge.c" "esc_protocol.c"
    INCLUDE_DIRS "."
    REQUIRES bt esp_driver_uart esp_timer nvs_flash
)
