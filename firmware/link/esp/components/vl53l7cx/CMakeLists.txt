idf_component_register(
    SRCS "dl_sensor.c" "platform.c" "st/vl53l7cx_api.c"
    INCLUDE_DIRS "." "st"
    REQUIRES dragon_link_core)
