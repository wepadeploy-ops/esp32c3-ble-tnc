idf_component_register(SRCS "main.c" "modem.c" "ble_kiss.c" "web.c"
                       INCLUDE_DIRS "."
                       EMBED_TXTFILES "dashboard.html"
                       PRIV_REQUIRES bt nvs_flash esp_adc esp_driver_gpio esp_driver_sdm esp_driver_gptimer
                                     esp_driver_usb_serial_jtag esp_timer vfs esp_wifi esp_netif esp_event esp_http_server)
