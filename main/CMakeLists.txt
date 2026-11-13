idf_component_register(
    SRCS "bridge.c" "read_request.c"
    INCLUDE_DIRS "."
    REQUIRES bt esp_driver_uart esp_timer nvs_flash
)
