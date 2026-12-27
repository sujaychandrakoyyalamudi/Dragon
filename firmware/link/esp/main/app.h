/*
 * The hardware side of Dragon Link. Everything that decides something is in the
 * portable core (../../core), which is tested on a PC; the files here connect it
 * to the chip:
 *
 *   main.c        start-up, the 10 ms housekeeping loop, button, LED, flash jobs
 *   ble.c         Bluetooth: the phone
 *   fc_uart.c     serial port to the flight controller
 *   lidar_uart.c  serial port from the LiDAR and its 5 V switch
 *   sensors.c     the time-of-flight sensors behind the I2C multiplexer
 *   store.c       settings and keys in flash
 *   console.c     text commands, on USB (console_usb.c)
 *   wifi.c        optional link for a laptop
 */
#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "esp_console.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board.h"
#include "dl_link.h"

extern dl_link_t bridge;

/* Milliseconds since the start of the board. */
uint32_t now_ms(void);

/* Tasks, higher numbers go first. Core 0 belongs to Bluetooth (up to 23) and
 * Wi-Fi, core 1 to the data path. */
enum {
    PRIO_FC_RX = 14,
    PRIO_FC_TX = 13,
    PRIO_HOUSEKEEPING = 12,
    PRIO_BLE_TX = 11,
    PRIO_LIDAR_RX = 10,
    PRIO_SENSOR_READ = 8,
    PRIO_WIFI = 5,
    PRIO_SENSOR_START = 3,
    PRIO_JOBS = 2,
    PRIO_CONSOLE = 2
};
/* Creates a task on core 1; restarts the board if there is no memory for it. */
TaskHandle_t start_task(TaskFunction_t function, const char *name, uint32_t stack, int priority);
/* How much of each stack has never been used, and the free memory. */
void tasks_print(FILE *out);

/* fc_uart.c */
void fc_uart_start(void);
void fc_uart_kick(void); /* there may be something new for the flight controller */
void fc_uart_print(FILE *out);

/* lidar_uart.c */
void lidar_uart_start(void);
void lidar_uart_set(dl_lidar_port_t want); /* every time round the housekeeping loop */
void lidar_uart_print(FILE *out);

/* sensors.c */
void sensors_start(void);
/* Every time round the housekeeping loop: settings, restart orders, power. Fills in
 * the sensors' part of *state. */
void sensors_tick(const dl_config_t *config, uint8_t restart, bool armed, uint32_t now,
                  dl_board_state_t *state);
void sensors_print(FILE *out);

/* store.c */
void store_init(void); /* before Bluetooth and Wi-Fi start */
bool store_load_config(dl_config_t *config);
bool store_save_config(const dl_config_t *config);
uint32_t store_passkey(void);          /* six digits, made up at the first start */
const char *store_wifi_password(void); /* likewise */
/* The number of the Bluetooth service table that bonded phones know. */
uint8_t store_gatt_number(void);
void store_set_gatt_number(uint8_t number);

/* ble.c */
void ble_start(void);
/* Every time round the housekeeping loop: closes the pairing window when its time is
 * over and fills in Bluetooth's part of *state. */
void ble_get_state(dl_board_state_t *state);
/* These two return false, and do nothing, while the motors are armed. */
bool ble_open_pairing(void); /* for two minutes, or until a phone has paired */
bool ble_clear_bonds(void);  /* forgets all phones */
void ble_close_pairing(void);
void ble_name(char *out, size_t size); /* Dragon-S-1A2B, also the Wi-Fi network's name */
void ble_print(FILE *out);

/* wifi.c: these two wait, so only the jobs task calls them */
void wifi_start(void);
void wifi_stop(void);
bool wifi_running(void);
void wifi_print(FILE *out);

/* console.c */
void console_start(void);
/* console_usb.c */
esp_console_repl_t *console_port(const esp_console_repl_config_t *config);

#endif /* APP_H */
