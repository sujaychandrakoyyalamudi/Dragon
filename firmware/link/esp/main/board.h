/* Which pin does what (docs/dragon-link.md, section 1). -1 = not fitted. */
#ifndef BOARD_H
#define BOARD_H

#include "sdkconfig.h"
#include "dragon_link_protocol.h"

#if CONFIG_DRAGON_LINK_V1

#define BOARD_ID DL_BOARD_DRAGON_LINK_V1
#define BOARD_NAME "Dragon Link v1"
#define PIN_FC_TX 17
#define PIN_FC_RX 18
#define PIN_I2C_SDA 8
#define PIN_I2C_SCL 9
#define PIN_MUX_RESET 10    /* low = reset */
#define PIN_SERVO_FAULT 11  /* low = the servo's 5 V switch limits the current */
#define PIN_SENSOR_POWER 12 /* high = the sensors' 3.3 V on */
#define PIN_SENSOR_FAULT 13 /* low = the sensors' 3.3 V switch limits the current */
#define PIN_LIDAR_POWER 14  /* high = the LiDAR's 5 V on */
#define PIN_LIDAR_RX 15
#define PIN_LIDAR_PWM 16
#define PIN_LED_RED 5 /* all LEDs: low = on */
#define PIN_LED_GREEN 6
#define PIN_LED_BLUE 7

#elif CONFIG_XIAO_ESP32S3

#define BOARD_ID DL_BOARD_XIAO_ESP32S3
#define BOARD_NAME "XIAO ESP32-S3"
#define PIN_FC_TX 43 /* D6 */
#define PIN_FC_RX 44 /* D7 */
#define PIN_I2C_SDA 5   /* D4 */
#define PIN_I2C_SCL 6   /* D5 */
#define PIN_MUX_RESET 4 /* D3 */
#define PIN_SERVO_FAULT (-1)
#define PIN_SENSOR_POWER (-1)
#define PIN_SENSOR_FAULT (-1)
#define PIN_LIDAR_POWER (-1)
#define PIN_LIDAR_RX 2  /* D1 */
#define PIN_LIDAR_PWM 1 /* D0 */
#define PIN_LED_SINGLE 21

#else
#error "Choose a board: idf.py menuconfig, Dragon Link, Board"
#endif

#define PIN_BUTTON 0 /* low = pressed; pressed during a reset it starts the flash loader */

#endif /* BOARD_H */
