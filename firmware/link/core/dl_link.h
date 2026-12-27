/*
 * The complete bridge, minus the hardware.
 *
 *            bytes from UART ─► dl_link_from_fc()      dl_link_to_phone() ─► notifications
 *            frames for UART ◄─ dl_link_to_fc()        dl_link_from_phone() ◄─ writes
 *            sensor grids ────► dl_link_grid()         dl_link_config_write() ◄─ CONFIG
 *            bytes from LiDAR ► dl_link_from_lidar()
 *            clock ───────────► dl_link_poll()
 *
 * The firmware calls these functions from its tasks, the PC tests and the flight
 * simulator tests call the same functions from Python. No function blocks,
 * allocates memory, or loops for longer than its input. Several tasks may call
 * in at the same time if lock hooks are given; no function holds two locks.
 */
#ifndef DL_LINK_H
#define DL_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dl_config.h"
#include "dl_lidar.h"
#include "dl_mavlink.h"
#include "dl_power.h"
#include "dl_queue.h"
#include "dl_ranging.h"
#include "dragon_link_protocol.h"

#define DL_FW_MAJOR 0
#define DL_FW_MINOR 1
#define DL_FW_PATCH 0

/* Timing, in milliseconds. */
#define DL_POLL_MS 10u           /* dl_link_poll() must be called at least this often */
#define DL_HEARTBEAT_MS 1000u    /* bridge heartbeat to the flight controller */
#define DL_FC_SILENT_MS 2000u    /* no frame for this long: flight controller is "silent" */
#define DL_STATUS_MS 500u        /* STATUS notification */
#define DL_HOLD_MS 4u            /* wait this long to fill a notification with more frames */
#define DL_OBSTACLE_MS 30u       /* one set of obstacle messages this often, or less often ... */
#define DL_OBSTACLE_BYTES_PER_MS 23u /* ... if it is long: at most half of the serial line */
#define DL_GRID_MAX_AGE_MS 250u  /* older grids are not used for obstacles */
#define DL_SENSOR_DEAD_MS 500u   /* a sensor silent for longer counts as failed */
#define DL_SENSOR_START_MS 30000u /* time sensors get to start before the red LED complains */
#define DL_LAPTOP_ID_MS 5000u    /* STATUS mentions a laptop with the wrong id for so long */
#define DL_LAPTOP_WINDOW_MS 250u /* in this time a laptop may send ... */
#define DL_LAPTOP_BURST 16u      /* ... so many frames ... */
#define DL_LAPTOP_FRAME_MAX 60u  /* ... no longer than a signed COMMAND_INT: 8 % of the line */
#define DL_UART_GAP_MS 30u       /* pause that ends an unfinished frame from the UART ... */
#define DL_BLE_GAP_MS 500u       /* ... and from Bluetooth, where a retry can take long */

/* ---- locking ------------------------------------------------------------- */

enum { DL_LOCK_DOWN = 0, DL_LOCK_UP = 1, DL_LOCK_RANGING = 2, DL_LOCK_COUNT = 3 };

typedef struct dl_lock {
    void (*take)(void *ctx, int which);
    void (*give)(void *ctx, int which);
    void *ctx;
} dl_lock_t;

/* ---- what the hardware side tells the bridge ------------------------------ */

typedef struct dl_identity {
    uint8_t board; /* DL_BOARD_ */
    bool wifi_supported;
    bool lidar_always_on; /* no switch for the LiDAR's 5 V */
    uint8_t device_id[2];
    char build[16];
} dl_identity_t;

typedef struct dl_board_state {
    bool pairing_open;
    bool sensor_power;
    bool sensor_rail_fault;
    bool servo_rail_fault; /* now, or at any time since the last call */
    bool wifi_on;
    uint8_t ble_phy;
    uint16_t ble_payload;
    uint16_t ble_interval;
} dl_board_state_t;

/* ---- what the bridge asks the hardware side to do ------------------------- */

typedef struct dl_todo {
    bool save_config;        /* store dl_link_get_config() in flash */
    bool wifi_change;        /* switch Wi-Fi to wifi_on */
    bool wifi_on;
    uint8_t restart_sensors; /* bit set: run the start-up procedure again */
} dl_todo_t;

/* What the LiDAR's 5 V switch and serial port should do. */
typedef struct dl_lidar_port {
    bool power;
    uint32_t baud; /* after a change, forget what was received before */
} dl_lidar_port_t;

/* Characteristics that can notify. */
typedef enum dl_chr {
    DL_CHR_NONE = 0,
    DL_CHR_NUS_TX = 1,
    DL_CHR_STATUS = 2,
    DL_CHR_RANGES = 4,
    DL_CHR_SCAN = 8
} dl_chr_t;

/* Receives every valid frame from the flight controller (Wi-Fi monitor link).
 * Called with a lock held: copy the data and return. */
typedef void (*dl_tap_fn)(void *ctx, const uint8_t *frame, uint16_t len);

#define DL_PHONE_FIFO 4096u   /* about 90 ms of UART time */
#define DL_OWN_FIFO 1024u     /* bridge heartbeat, status text, monitor laptop */
#define DL_OBSTACLE_FIFO 2560u /* one complete set: at most 58 x 42 bytes */

typedef struct dl_link {
    dl_identity_t identity;
    dl_lock_t lock;

    /* --- DL_LOCK_DOWN: flight controller to phone --- */
    dl_parser_t fc_parser;
    dl_downq_t downq;
    dl_tap_fn tap;
    void *tap_ctx;
    bool fc_seen;
    bool fc_armed;
    uint8_t fc_sysid; /* 0 until the first heartbeat */
    uint32_t fc_last_ms;
    uint8_t subscribed;    /* DL_CHR_ bits; 0 = no authorised phone */
    uint8_t ranges_turn;   /* sensor to look at first for the next RANGES */
    uint32_t status_sent_ms;
    dl_board_state_t board;
    dl_servo_watch_t servo;

    /* --- DL_LOCK_UP: phone and bridge to flight controller --- */
    dl_parser_t phone_parser;
    dl_fifo_t phone_fifo;
    dl_fifo_t own_fifo;
    dl_fifo_t obstacle_fifo;
    uint8_t phone_buf[DL_PHONE_FIFO];
    uint8_t own_buf[DL_OWN_FIFO];
    uint8_t obstacle_buf[DL_OBSTACLE_FIFO];
    bool phone_went_last;
    bool phone_seen;
    uint32_t phone_last_ms;
    dl_mav_ident_t ident;
    uint32_t to_fc_frames;
    uint32_t to_fc_lost;
    uint32_t obstacle_sets;
    uint32_t obstacle_frames;
    uint32_t obstacle_unsent; /* obstacle frames overtaken by the next set */
    uint32_t monitor_window_ms;
    uint8_t monitor_in_window;
    uint32_t monitor_passed;
    uint32_t monitor_dropped;    /* laptop frames not passed on, for whatever reason */
    bool monitor_as_phone;       /* a laptop used the phone's system id ... */
    uint32_t monitor_as_phone_ms; /* ... last at this time */

    /* --- DL_LOCK_RANGING: sensors and settings --- */
    dl_config_t config;
    bool config_unsaved;
    bool save_after_learn;
    dl_todo_t todo;
    dl_ranging_t ranging;
    dl_scene_t scene;
    uint16_t cycle; /* counts periods of the ranging rate; the sensors run on their own clocks */
    uint16_t cycle_ms;
    uint32_t cycle_last_ms;
    uint32_t sensors_since_ms; /* when sensors were last (re)started */
    bool prx_held;
    bool ranges_new[DL_SENSOR_COUNT]; /* the grid has not been sent to the phone */
    dl_lidar_t lidar;
    dl_lidar_supply_t supply;
    uint8_t lidar_type; /* the type its data rate belongs to */
    bool scan_new;      /* the last turn has not been sent to the phone */
    uint8_t last_cmd_seq;
    uint8_t last_cmd_result;

    /* --- only used by dl_link_poll() --- */
    uint32_t heartbeat_ms;
    uint32_t cycle_due_ms;
    uint32_t obstacle_due_ms;
} dl_link_t;

/* `lock` may be NULL if only one thread uses the bridge. */
void dl_link_init(dl_link_t *l, const dl_config_t *config, const dl_identity_t *identity,
                  const dl_lock_t *lock, uint32_t now_ms);
size_t dl_link_size(void);

/* Periodic work: heartbeat, obstacle messages, timeouts. */
void dl_link_poll(dl_link_t *l, uint32_t now_ms);

/* ---- flight controller side ----------------------------------------------- */

void dl_link_from_fc(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms);

/* Next frame to put on the UART, whole, or 0 if there is none. Phone frames and
 * bridge frames take turns, so neither can hold up the other by more than one
 * frame. `max` must be at least DL_MAV_MAX_FRAME. */
size_t dl_link_to_fc(dl_link_t *l, uint8_t *out, size_t max);

/* A line for the flight controller's log. */
void dl_link_log_to_fc(dl_link_t *l, uint8_t severity, const char *text);

/* ---- phone side ------------------------------------------------------------ */

/* Which characteristics the phone listens to; pass 0 when it is gone or not
 * (yet) authorised. Going to 0 forgets everything queued and half-received. */
void dl_link_phone(dl_link_t *l, uint8_t subscribed);
void dl_link_from_phone(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms);

/* Decides what to notify next: STATUS when due, then MAVLink, then the LiDAR's
 * picture, then grids. Of pictures and grids only the newest is kept, so when
 * the radio is slow the phone gets fewer of them, grids first, never old ones.
 * Returns DL_CHR_NONE if nothing should be sent now. `out` must hold
 * payload_max bytes. Call only when the Bluetooth stack can take a packet. */
dl_chr_t dl_link_to_phone(dl_link_t *l, uint32_t now_ms, uint8_t *out, size_t payload_max,
                          size_t *len);

/* Runs a CONFIG write; returns DL_RESULT_. */
uint8_t dl_link_config_write(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms);
void dl_link_get_status(dl_link_t *l, dl_status_t *out, uint32_t now_ms);
void dl_link_get_info(dl_link_t *l, dl_info_t *out);

/* ---- sensors ---------------------------------------------------------------- */

/* One sensor's readings as ST's driver returns them. */
void dl_link_grid(dl_link_t *l, uint8_t sensor, const int16_t mm[DL_ZONE_COUNT],
                  const uint8_t status[DL_ZONE_COUNT], const uint8_t targets[DL_ZONE_COUNT],
                  uint32_t now_ms);
void dl_link_sensor_lost(dl_link_t *l, uint8_t sensor);
/* Bytes from the LiDAR's serial port. Ignored unless a LiDAR is configured. */
void dl_link_from_lidar(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms);
/* Look at this after every dl_link_poll(): the bridge decides when the LiDAR is
 * switched on or off and at which data rate to listen (dl_power.h). */
dl_lidar_port_t dl_link_lidar_port(dl_link_t *l);
void dl_link_get_scene(dl_link_t *l, dl_scene_t *out);
/* The latest filtered grid of a sensor; false if there is none. */
bool dl_link_get_ranges(dl_link_t *l, uint8_t sensor, dl_ranges_t *out);

/* ---- hardware side ----------------------------------------------------------- */

/* At least every DL_POLL_MS. */
void dl_link_set_board(dl_link_t *l, const dl_board_state_t *state, uint32_t now_ms);
/* Hands over and clears what the bridge wants done. */
dl_todo_t dl_link_take_todo(dl_link_t *l);
void dl_link_get_config(dl_link_t *l, dl_config_t *out);
/* After todo.save_config: these settings are in flash now. */
void dl_link_config_saved(dl_link_t *l, const dl_config_t *saved);
bool dl_link_fc_armed(dl_link_t *l);

/* ---- optional laptop monitor (Wi-Fi) ------------------------------------------ */

void dl_link_set_tap(dl_link_t *l, dl_tap_fn tap, void *ctx);
/* One datagram from the laptop. ArduPilot obeys every system id, so the bridge
 * passes on only this and drops the rest:
 *   - heartbeats and requests to read parameters;
 *   - the flight modes LAND and BRAKE;
 *   - requests for telemetry, but only until a phone has connected: both share
 *     one serial port, so the laptop would change the phone's message rates.
 * Nothing at all passes with the phone's system id, or a laptop could hide a
 * dead phone from the flight controller's failsafe. DL_LAPTOP_BURST bounds the
 * rate, so that a laptop cannot crowd out the obstacle frames either. */
void dl_link_from_monitor(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms);

typedef struct dl_monitor {
    uint32_t passed;
    uint32_t dropped;
    bool as_phone; /* a laptop uses the phone's system id: it must be set to 254 */
} dl_monitor_t;
dl_monitor_t dl_link_monitor(dl_link_t *l, uint32_t now_ms);

/* ---- status LED ----------------------------------------------------------------- */

enum { DL_LED_RED = 1, DL_LED_GREEN = 2, DL_LED_BLUE = 4 };

/* Colour of the RGB LED at a moment. */
uint8_t dl_led_rgb(uint16_t flags, uint8_t fault_code, uint32_t now_ms);
/* The same information as blink codes for a board with a single LED. */
bool dl_led_single(uint16_t flags, uint8_t fault_code, uint32_t now_ms);

#endif /* DL_LINK_H */
