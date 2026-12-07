idf_component_register(SRCS "main.c" "cc1101.c"
                       INCLUDE_DIRS "."
                       REQUIRES bt nvs_flash esp_driver_gpio esp_driver_spi
                                esp_timer esp_event)