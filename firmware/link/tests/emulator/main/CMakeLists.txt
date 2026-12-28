# The firmware's own files, except ble.c, wifi.c and console_usb.c: the emulator has
# neither a radio nor USB.
set(app ../../../esp/main)
idf_component_register(
    SRCS ${app}/main.c ${app}/console.c ${app}/fc_uart.c ${app}/lidar_uart.c ${app}/sensors.c
         ${app}/store.c stand_ins.c
    INCLUDE_DIRS ${app}
    PRIV_REQUIRES dragon_link_core vl53l7cx nvs_flash console esp_timer esp_driver_gpio
                  esp_driver_i2c esp_driver_uart bootloader_support esp_app_format)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wextra -Wshadow)
