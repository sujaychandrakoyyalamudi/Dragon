idf_component_register(
    SRCS main.c ble.c console.c console_usb.c fc_uart.c lidar_uart.c sensors.c store.c wifi.c
    INCLUDE_DIRS "."
    PRIV_REQUIRES dragon_link_core vl53l7cx bt nvs_flash console esp_timer esp_wifi esp_netif
                  esp_event esp_driver_gpio esp_driver_i2c esp_driver_uart
                  esp_driver_usb_serial_jtag bootloader_support esp_app_format)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wextra -Wshadow)
