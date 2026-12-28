/*
 * The board's 5 V: the servo's overload signal and the LiDAR's switch.
 *
 * One 3 A converter feeds the cradle servo, the LiDAR and, through the 3.3 V
 * converter, everything else. A stalled servo and a LiDAR that is spinning up
 * can together ask for more than that. The servo takes its orders from the
 * flight controller, so this board cannot end a stall. What it can do:
 *   - tell the phone about every overload of the servo's switch, however short,
 *     so that the app can move the cradle back;
 *   - start the LiDAR at a good moment: not while the servo makes its power-up
 *     move, and neither during nor right after such an overload;
 *   - give up on a LiDAR that stays silent instead of starting it for ever.
 *
 * Nothing here touches hardware. The clock is passed in.
 */
#ifndef DL_POWER_H
#define DL_POWER_H

#include <stdbool.h>
#include <stdint.h>

#include "dragon_link_protocol.h"

/* All times in milliseconds. */
#define DL_SERVO_LATCH_MS 2000u /* an overload stays visible this long after it ended */

#define DL_LIDAR_BOOT_MS 2000u  /* first start, counted from the start of the board */
/* Time from switching on to the first packets. The maker's manuals: the LiDAR
 * sends nothing before its speed is stable, which takes up to 3 s, and the
 * maker's own software waits 3.5 s. With DL_LIDAR_AUTO the data rate has to be
 * found on top of that. */
#define DL_LIDAR_START_MS 5000u
#define DL_LIDAR_SILENT_MS 2000u  /* a running LiDAR that says nothing for so long has failed */
#define DL_LIDAR_REST_MS 5000u    /* off for this long before another try */
#define DL_LIDAR_RETRIES 3u       /* tries after the first one */
#define DL_LIDAR_PROVEN_MS 60000u /* a minute without trouble gives the tries back */
#define DL_LIDAR_LISTEN_MS 500u   /* DL_LIDAR_AUTO: time per data rate */
#define DL_LIDAR_HEARD 10u        /* this many good packets are no coincidence */

/* ---- the servo's switch ----------------------------------------------------- */

typedef struct dl_servo_watch {
    bool low;         /* the fault signal at the last look */
    bool fault;       /* now, or less than DL_SERVO_LATCH_MS ago */
    uint16_t count;   /* overloads since power-up; stops at 65535 */
    uint32_t last_ms; /* the last time the signal was low */
} dl_servo_watch_t;

/* low: the switch signals an overload now, or did at any time since the last
 * call. Returns true when a new fault begins. */
bool dl_servo_watch(dl_servo_watch_t *w, bool low, uint32_t now_ms);

/* ---- the LiDAR's switch and serial port --------------------------------------- */

typedef struct dl_lidar_supply {
    bool always_on;  /* the board has no switch: it can only listen */
    bool on;         /* what the 5 V switch should do */
    bool running;    /* good packets since it was switched on */
    bool failed;     /* out of tries: off until the settings are written again */
    bool rest;       /* it was on before, so the pause is DL_LIDAR_REST_MS */
    uint8_t type;    /* what is configured, DL_LIDAR_ */
    uint8_t listen;  /* DL_LIDAR_STL27L or DL_LIDAR_LD19: whose data rate to use */
    uint8_t retries; /* used so far */
    uint32_t packets;    /* good ones at the last look */
    uint32_t since_ms;   /* switched on or off */
    uint32_t running_ms; /* since when it is running */
    uint32_t heard_ms;   /* last sign of life */
    uint32_t tuned_ms;   /* since when it listens at this data rate */
} dl_lidar_supply_t;

/* now_ms: the start of the board. */
void dl_lidar_supply_init(dl_lidar_supply_t *s, bool always_on, uint32_t now_ms);

/* The settings were written: start it again, with all tries. */
void dl_lidar_supply_again(dl_lidar_supply_t *s, uint32_t now_ms);

/* Call every few milliseconds, then set the switch to s->on. type: the LiDAR that
 * should be running, DL_LIDAR_NONE = none. packets: good packets since this
 * function last returned true. Returns true if the serial port has to start
 * afresh, at the data rate of s->listen. */
bool dl_lidar_supply(dl_lidar_supply_t *s, uint8_t type, uint32_t packets, bool servo_fault,
                     uint32_t now_ms);

#endif /* DL_POWER_H */
