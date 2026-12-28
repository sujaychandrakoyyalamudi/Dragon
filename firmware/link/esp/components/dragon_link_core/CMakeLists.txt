# The portable part, the same files that the tests on the PC use.
set(core ../../../core)
idf_component_register(
    SRCS ${core}/dl_cli.c ${core}/dl_config.c ${core}/dl_lidar.c ${core}/dl_link.c ${core}/dl_mavlink.c
         ${core}/dl_msg_table.c ${core}/dl_power.c ${core}/dl_queue.c ${core}/dl_ranging.c
         ${core}/dl_tof.c
    INCLUDE_DIRS ${core} ../../../include)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wextra -Wshadow -Wdouble-promotion)
