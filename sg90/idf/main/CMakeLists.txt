idf_component_register(SRCS "main.c" "cc1101.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_wifi esp_http_server esp_netif esp_event
                                nvs_flash esp_driver_ledc esp_driver_gpio esp_driver_spi
                                lwip esp_timer dns_server)
