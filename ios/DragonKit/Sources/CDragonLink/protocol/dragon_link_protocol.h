/*
 * Dragon Link phone protocol: every number and byte layout that the firmware
 * and the iPhone app have to agree on.
 *
 * This header is compiled by the firmware (C99) and, unchanged, by the iOS app
 * through a C module. It contains declarations only: no functions, no ESP-IDF
 * includes, no compiler attributes.
 *
 * Rules for the structs below
 *   - Little-endian, exactly as they lie in memory on the ESP32-S3 and on every
 *     iPhone. Each field sits at its natural alignment, so there is no padding
 *     and "packed" and "unpacked" are the same layout. The size checks after
 *     each struct fail the build if that ever stops being true.
 *   - Within one protocol version, new fields may only be appended to
 *     dl_status_t and dl_info_t. A reader must accept a longer value and ignore
 *     the tail. Anything else needs a new DL_PROTOCOL_VERSION.
 *
 * Directions: body frame "FRD" means x forward, y right, z down, measured from
 * the centre of gravity. Angles are in hundredths of a degree (cdeg).
 */
#ifndef DRAGON_LINK_PROTOCOL_H
#define DRAGON_LINK_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define DL_PROTOCOL_VERSION 1

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "dragon_link_protocol.h assumes a little-endian machine"
#endif
#endif

#if defined(__cplusplus)
#define DL_STATIC_ASSERT(cond, name) static_assert(cond, #name)
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#define DL_STATIC_ASSERT(cond, name) _Static_assert(cond, #name)
#else
#define DL_STATIC_ASSERT(cond, name) typedef char dl_static_assert_##name[(cond) ? 1 : -1]
#endif

/* ------------------------------------------------------------------------- */
/* Bluetooth LE                                                              */
/* ------------------------------------------------------------------------- */

/* Nordic UART service: the MAVLink 2 byte stream. */
#define DL_UUID_NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define DL_UUID_NUS_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E" /* phone -> drone */
#define DL_UUID_NUS_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" /* drone -> phone */

/* Dragon Link service. */
#define DL_UUID_SERVICE "D7A60001-5C0F-4E3B-9A51-D2A6000C0DE5"
#define DL_UUID_STATUS  "D7A60002-5C0F-4E3B-9A51-D2A6000C0DE5" /* read, notify 2 Hz */
#define DL_UUID_RANGES  "D7A60003-5C0F-4E3B-9A51-D2A6000C0DE5" /* notify            */
#define DL_UUID_CONFIG  "D7A60004-5C0F-4E3B-9A51-D2A6000C0DE5" /* write w. response */
#define DL_UUID_INFO    "D7A60005-5C0F-4E3B-9A51-D2A6000C0DE5" /* read              */

/* The same UUIDs as byte lists, least significant byte first, for Bluetooth
 * stacks that want them that way. n is the last byte of the first group (1..5).
 * A unit test checks that they match the strings above. */
#define DL_UUID_NUS_BYTES(n) \
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, (n), 0x00, 0x40, 0x6E
#define DL_UUID_LINK_BYTES(n) \
    0xE5, 0x0D, 0x0C, 0x00, 0xA6, 0xD2, 0x51, 0x9A, 0x3B, 0x4E, 0x0F, 0x5C, (n), 0x00, 0xA6, 0xD7

/* ------------------------------------------------------------------------- */
/* MAVLink identities                                                        */
/* ------------------------------------------------------------------------- */

/* The flight controller's ground-station failsafe listens for heartbeats from
 * DL_SYSID_PHONE only. The bridge must never create a frame with that id. */
enum {
    DL_SYSID_PHONE = 255,
    DL_COMPID_PHONE = 190,
    DL_SYSID_MONITOR = 254, /* laptop on the optional Wi-Fi link */
    DL_COMPID_MONITOR = 190,
    DL_SYSID_FC_DEFAULT = 1, /* the bridge uses the system id it hears from the FC */
    DL_COMPID_FC = 1,
    DL_COMPID_LINK = 196 /* MAV_COMP_ID_OBSTACLE_AVOIDANCE */
};

/* ------------------------------------------------------------------------- */
/* Sensors and zones                                                         */
/* ------------------------------------------------------------------------- */

enum {
    DL_SENSOR_COUNT = 8, /* one per I2C mux channel; the drones use 0..6 */
    DL_ZONE_ROWS = 8,
    DL_ZONE_COLS = 8,
    DL_ZONE_COUNT = 64,
    DL_ZONE_PITCH_CDEG = 750 /* each zone covers 7.5 x 7.5 degrees, 60 in total */
};

/*
 * Zone numbering: zone = row * 8 + column. Looking OUT along the sensor's
 * line of sight, with the sensor upright, row 0 is the top row and column 0 the
 * left column. (ST's datasheet shows the module from the front: zone 0 sees the
 * top right-hand side of the scene there, which is the same thing.) "Upright"
 * means: facing the module, receiver window on the left, emitter on the right.
 *
 * From a grid to points in the body frame, for a zone that is not a DL_MM_ code:
 *     az = (column - 3.5) * 7.5 deg        positive to the right
 *     el = (3.5 - row) * 7.5 deg           positive up
 *     d  = mm / 1000                       distance along the line of sight,
 *                                          not along the slanted ray
 *     s  = (d, d * tan(az), -d * tan(el))  in the sensor's own FRD frame
 *     p  = position + Rz(yaw) * Ry(pitch) * Rx(roll) * s
 * If DL_MOUNT_MIRROR is set, use 7 - column instead of column. The function
 * dl_zone_ray() in core/dl_ranging.c is the reference implementation.
 */

/* Special values in dl_ranges_t.mm. Real distances are always below 0xFF00. */
enum {
    DL_MM_NO_TARGET = 0xFFFF, /* the zone looked and saw nothing in range */
    DL_MM_INVALID = 0xFFFE,   /* the reading was not trustworthy: unknown  */
    DL_MM_MASKED = 0xFFFD     /* the zone is masked (sees the drone itself) */
};

enum {
    DL_MOUNT_ENABLED = 0x01, /* a sensor is fitted here */
    DL_MOUNT_FACES = 0x02,   /* its points go to the flight controller as obstacles */
    DL_MOUNT_UP = 0x04,      /* it measures the free height above the drone */
    DL_MOUNT_MIRROR = 0x08   /* swap left and right columns */
};

/* Where a sensor sits, where it looks and which of its zones to ignore. */
typedef struct dl_sensor_mount {
    int16_t x_mm; /* forward  */
    int16_t y_mm; /* right    */
    int16_t z_mm; /* down     */
    int16_t yaw_cdeg;   /* 0 = nose, 9000 = right, clockwise from above, -18000..18000 */
    int16_t pitch_cdeg; /* 0 = horizontal, 9000 = straight up, -9000..9000 */
    int16_t roll_cdeg;  /* turn about the line of sight, clockwise looking out */
    uint8_t flags;      /* DL_MOUNT_ */
    uint8_t reserved;
    uint8_t mask[DL_ZONE_ROWS]; /* mask[row], bit (1 << column) set = ignore the zone */
} dl_sensor_mount_t;
DL_STATIC_ASSERT(sizeof(dl_sensor_mount_t) == 22, dl_sensor_mount_size);

/* ------------------------------------------------------------------------- */
/* RANGES: one notification per sensor per ranging cycle                     */
/* ------------------------------------------------------------------------- */

typedef struct dl_ranges {
    uint8_t sensor; /* 0..7 = mux channel */
    uint8_t reserved;
    uint16_t cycle;   /* counts ranging cycles, same value for all sensors of a cycle */
    uint32_t time_ms; /* board uptime when this grid was read from the sensor */
    uint16_t mm[DL_ZONE_COUNT]; /* distance or DL_MM_ code, zone order as above */
} dl_ranges_t;
DL_STATIC_ASSERT(sizeof(dl_ranges_t) == 136, dl_ranges_size);

/* ------------------------------------------------------------------------- */
/* STATUS: read, and notified twice a second                                 */
/* ------------------------------------------------------------------------- */

enum {
    DL_FLAG_FC_HEARD = 0x0001,      /* valid frame from the flight controller < 2 s ago */
    DL_FLAG_FC_ARMED = 0x0002,      /* flight controller reports armed */
    DL_FLAG_PHONE_READY = 0x0004,   /* encrypted, bonded, subscribed */
    DL_FLAG_PAIRING_OPEN = 0x0008,  /* a new phone may bond now */
    DL_FLAG_RANGING_ON = 0x0010,
    DL_FLAG_SENSOR_POWER = 0x0020,  /* 3.3 V sensor switch is on */
    DL_FLAG_SENSOR_FAULT = 0x0040,  /* 3.3 V sensor switch reports a short/overload */
    DL_FLAG_SERVO_FAULT = 0x0080,   /* 5 V servo switch reports a short/overload */
    DL_FLAG_WIFI_ON = 0x0100,
    DL_FLAG_CONFIG_UNSAVED = 0x0200, /* settings differ from what is stored in flash */
    DL_FLAG_PRX_HELD = 0x0400       /* disarmed and a fitted sensor is not working: obstacle
                                       messages are held back so that arming is refused */
};

/* Mask learning, see DL_OP_LEARN_MASKS. */
enum {
    DL_LEARN_IDLE = 0,
    DL_LEARN_RUNNING = 1,
    DL_LEARN_DONE = 2,          /* new masks are active */
    DL_LEARN_NOT_CLEAR = 3,     /* refused: something large is close to a sensor */
    DL_LEARN_NO_DATA = 4,       /* refused: a fitted sensor gave too few readings */
    DL_LEARN_CANCELLED = 5
};

typedef struct dl_status {
    uint8_t version;        /* DL_PROTOCOL_VERSION */
    uint8_t fault_code;     /* what the red LED blinks: 0 = nothing, 1..7 = sensor on mux
                               channel 0..6, 8 = 5 V servo rail, 9 = 3.3 V sensor rail,
                               10 = sensor on spare channel 7 */
    uint16_t flags;         /* DL_FLAG_ */
    uint32_t uptime_ms;
    uint8_t sensors_fitted; /* bit n = sensor n is enabled in the layout */
    uint8_t sensors_ok;     /* bit n = sensor n delivered a grid in the last 500 ms */
    uint8_t fc_sysid;       /* system id heard from the flight controller, 0 = none yet */
    uint8_t ranging_hz;     /* configured cycle rate */
    uint16_t fc_age_ms;     /* since the last valid frame from the FC, 65535 = longer/never */
    uint16_t phone_age_ms;  /* since the last valid frame from the phone, same */
    uint16_t nearest_mm;    /* nearest obstacle point of the last cycle, 65535 = none */
    uint16_t nearest_deg;   /* its bearing, 0..359 clockwise from the nose */
    uint16_t up_mm;         /* free height above the drone, 65535 = nothing in range */
    uint16_t cycle_ms;      /* measured time between the last two ranging cycles */
    uint32_t to_phone_frames;   /* frames handed to Bluetooth */
    uint32_t to_fc_frames;      /* phone frames put on the UART */
    uint32_t obstacle_frames;   /* obstacle frames put on the UART */
    uint32_t telemetry_skipped; /* telemetry frames replaced by a newer one or dropped */
    uint32_t important_lost;    /* frames that must not be dropped but were (queue full) */
    uint32_t to_fc_lost;        /* phone frames lost because the UART queue was full */
    uint32_t fc_rx_errors;      /* damaged frames and junk runs received from the FC */
    uint32_t phone_rx_errors;   /* same, from the phone */
    uint16_t ble_payload;       /* bytes that fit in one notification now */
    uint16_t ble_interval;      /* connection interval in units of 1.25 ms */
    uint8_t ble_phy;            /* 1 = 1M, 2 = 2M, 0 = not connected */
    uint8_t queue_percent;      /* how full the queue to the phone is */
    uint8_t last_cmd_seq;       /* seq of the last CONFIG command ... */
    uint8_t last_cmd_result;    /* ... and its DL_RESULT_ */
    uint8_t learn_state;        /* DL_LEARN_ */
    uint8_t learn_percent;
    uint16_t reserved;
} dl_status_t;
DL_STATIC_ASSERT(sizeof(dl_status_t) == 68, dl_status_size);

/* ------------------------------------------------------------------------- */
/* INFO: read once after connecting                                          */
/* ------------------------------------------------------------------------- */

enum {
    DL_BOARD_UNKNOWN = 0,
    DL_BOARD_DRAGON_LINK_V1 = 1,
    DL_BOARD_XIAO_ESP32S3 = 2,
    DL_BOARD_HOST = 255 /* the PC build used by the tests */
};

enum {
    DL_AIRFRAME_S = 'S',
    DL_AIRFRAME_L = 'L'
};

enum {
    DL_INFO_WIFI = 0x01,          /* this build contains the Wi-Fi monitor link */
    DL_INFO_LAYOUT_CUSTOM = 0x02, /* the layout was changed from the built-in one */
    DL_INFO_LAYOUT_PROVISIONAL = 0x04 /* built-in sensor positions are not from final CAD */
};

typedef struct dl_info {
    uint8_t version; /* DL_PROTOCOL_VERSION */
    uint8_t board;   /* DL_BOARD_ */
    uint8_t airframe; /* DL_AIRFRAME_ */
    uint8_t flags;   /* DL_INFO_ */
    uint8_t fw_major;
    uint8_t fw_minor;
    uint8_t fw_patch;
    uint8_t ranging_hz;
    uint16_t range_min_mm; /* shorter readings are ignored */
    uint16_t range_max_mm; /* longer readings are ignored */
    uint8_t device_id[2];  /* the xxxx in the Bluetooth name, most significant first */
    uint8_t reserved[2];
    char build[16];        /* build description, zero-terminated */
    dl_sensor_mount_t sensors[DL_SENSOR_COUNT];
} dl_info_t;
DL_STATIC_ASSERT(sizeof(dl_info_t) == 208, dl_info_size);

/* ------------------------------------------------------------------------- */
/* CONFIG: write with response                                               */
/* ------------------------------------------------------------------------- */

/* The value written is the 4-byte header plus exactly `length` payload bytes.
 * The write response already tells success or failure (ATT error 0x80 + result);
 * STATUS repeats it as last_cmd_seq / last_cmd_result. */
enum {
    DL_OP_NOP = 0,             /* no payload: checks that the link works */
    DL_OP_SAVE = 1,            /* no payload: store the current settings in flash */
    DL_OP_RANGING = 2,         /* dl_op_ranging_t */
    DL_OP_AIRFRAME = 3,        /* dl_op_airframe_t: load that built-in layout, clear masks */
    DL_OP_MOUNT = 4,           /* dl_op_mount_t: one sensor's place and direction */
    DL_OP_MASK = 5,            /* dl_op_mask_t: one sensor's zone mask */
    DL_OP_LEARN_MASKS = 6,     /* dl_op_learn_t */
    DL_OP_RESTART_SENSORS = 7, /* dl_op_sensors_t: power-up procedure again */
    DL_OP_WIFI = 8             /* dl_op_wifi_t: never saved, always off after power-up */
};

enum {
    DL_CMD_SAVE = 0x01 /* also store all settings in flash if the command succeeds */
};

enum {
    DL_RESULT_OK = 0,
    DL_RESULT_BAD_LENGTH = 1,
    DL_RESULT_UNKNOWN_OP = 2,
    DL_RESULT_BAD_VALUE = 3,
    DL_RESULT_ARMED = 4,       /* refused: not while the motors are armed */
    DL_RESULT_UNSUPPORTED = 5, /* this build or board cannot do it */
    DL_RESULT_FAILED = 6
};

typedef struct dl_op_ranging {
    uint8_t enable;        /* 0 = off, 1 = on */
    uint8_t rate_hz;       /* 1..15, 0 = keep */
    uint16_t range_min_mm; /* 0 = keep */
    uint16_t range_max_mm; /* 0 = keep */
} dl_op_ranging_t;
DL_STATIC_ASSERT(sizeof(dl_op_ranging_t) == 6, dl_op_ranging_size);

typedef struct dl_op_airframe {
    uint8_t airframe; /* DL_AIRFRAME_ */
} dl_op_airframe_t;
DL_STATIC_ASSERT(sizeof(dl_op_airframe_t) == 1, dl_op_airframe_size);

typedef struct dl_op_mount {
    uint8_t sensor;
    uint8_t flags; /* DL_MOUNT_ */
    int16_t x_mm, y_mm, z_mm;
    int16_t yaw_cdeg, pitch_cdeg, roll_cdeg;
} dl_op_mount_t;
DL_STATIC_ASSERT(sizeof(dl_op_mount_t) == 14, dl_op_mount_size);

typedef struct dl_op_mask {
    uint8_t sensor;
    uint8_t reserved;
    uint8_t mask[DL_ZONE_ROWS]; /* as in dl_sensor_mount_t */
} dl_op_mask_t;
DL_STATIC_ASSERT(sizeof(dl_op_mask_t) == 10, dl_op_mask_size);

/* Finds the zones that see the drone itself. The drone must hang or stand with
 * at least one metre of free space around it (narrow stand, not on the floor). */
typedef struct dl_op_learn {
    uint8_t start;    /* 1 = start, 0 = cancel */
    uint8_t seconds;  /* 1..60, 0 = 10 s */
    uint16_t near_mm; /* readings closer than this are taken as the drone, 0 = 400 */
} dl_op_learn_t;
DL_STATIC_ASSERT(sizeof(dl_op_learn_t) == 4, dl_op_learn_size);

typedef struct dl_op_sensors {
    uint8_t sensors; /* bit n = sensor n */
} dl_op_sensors_t;
DL_STATIC_ASSERT(sizeof(dl_op_sensors_t) == 1, dl_op_sensors_size);

typedef struct dl_op_wifi {
    uint8_t enable;
} dl_op_wifi_t;
DL_STATIC_ASSERT(sizeof(dl_op_wifi_t) == 1, dl_op_wifi_size);

typedef struct dl_config_cmd {
    uint8_t opcode; /* DL_OP_ */
    uint8_t seq;    /* any number; repeated in STATUS */
    uint8_t flags;  /* DL_CMD_ */
    uint8_t length; /* payload bytes that follow */
    union {
        dl_op_ranging_t ranging;
        dl_op_airframe_t airframe;
        dl_op_mount_t mount;
        dl_op_mask_t mask;
        dl_op_learn_t learn;
        dl_op_sensors_t restart;
        dl_op_wifi_t wifi;
    } payload;
} dl_config_cmd_t;
DL_STATIC_ASSERT(sizeof(dl_config_cmd_t) == 18, dl_config_cmd_size);
DL_STATIC_ASSERT(offsetof(dl_config_cmd_t, payload) == 4, dl_config_cmd_header);

/* ATT error code returned for a refused CONFIG write: this base + DL_RESULT_. */
enum { DL_ATT_ERROR_BASE = 0x80 };

#endif /* DRAGON_LINK_PROTOCOL_H */
