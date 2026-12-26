/*
 * Scanning LiDAR (LDROBOT STL-27L, LD19 and relatives): from the bytes it sends
 * to one clean 360-degree picture per turn.
 *
 * Packet format, checksum, angles and the numbers behind the noise filter come
 * from the maker:
 *   - "STL-27L Development Manual" and "STL-27L Datasheet V0.3"
 *   - "LD19 Development Manual v2.5"
 *   - github.com/ldrobotSensorTeam/ldlidar_stl_sdk, commit 09d1003:
 *     ldlidar_driver/src/dataprocess/lipkg.cpp, ldlidar_driver/src/filter/tofbf.cpp
 * The filter itself is a different one, see dl_lidar.c.
 *
 * Nothing here blocks or allocates memory; the work per received byte is bounded.
 */
#ifndef DL_LIDAR_H
#define DL_LIDAR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dl_ranging.h"
#include "dragon_link_protocol.h"

#define DL_LIDAR_PACKET 47u     /* bytes in a packet */
#define DL_LIDAR_POINTS 12u     /* points in a packet */
#define DL_LIDAR_CELLS 720u     /* the picture's resolution: half a degree */
#define DL_LIDAR_SURE 16u       /* a group of this many points is a surface, not noise */
#define DL_LIDAR_BAUD_FAST 921600u /* STL-27L */
#define DL_LIDAR_BAUD_SLOW 230400u /* LD19, LD06, STL-19P */

/* One complete turn. */
typedef struct dl_lidar_turn {
    /* Horizontal distance from the centre of the drone, 0 = no valid return.
     * Cell n covers n/2 to (n+1)/2 degrees clockwise from the nose. */
    uint16_t mm[DL_LIDAR_CELLS];
    uint16_t sequence;     /* counts turns, 0 = none yet */
    uint32_t time_ms;      /* when it ended */
    uint16_t duration_ms;
    uint16_t used;         /* returns kept */
    uint16_t noise;        /* returns dropped by the filter */
    uint16_t missing_cdeg; /* angle not covered because packets were lost */
} dl_lidar_turn_t;

typedef struct dl_lidar_point {
    uint16_t at; /* cdeg from the tail in the direction of rotation */
    uint16_t mm;
} dl_lidar_point_t;

typedef struct dl_lidar {
    dl_lidar_setup_t setup; /* with all built-in values filled in */
    uint16_t shift;         /* cdeg from the LiDAR's own angle to dl_lidar_point_t.at */

    /* packets */
    uint8_t buf[DL_LIDAR_PACKET];
    uint8_t len;
    bool in_sync;
    uint32_t packets;
    uint32_t errors;  /* damaged packets and runs of junk */
    uint16_t speed;   /* degrees per second */

    /* where the beam is */
    bool started;     /* `last_at` is valid */
    uint16_t last_at;
    uint16_t max_gap; /* two and a half points */

    /* the open group */
    uint8_t group_state;
    uint8_t group_len;
    uint32_t group_light; /* sum of intensities */
    dl_lidar_point_t group[DL_LIDAR_SURE];
    dl_lidar_point_t group_last;

    /* the turn being measured */
    bool whole;       /* it began at the tail */
    bool tail_passed; /* it is over, but the open group still belongs to it */
    uint16_t cell[DL_LIDAR_CELLS];
    uint16_t used;
    uint16_t noise;
    uint16_t missing;
    uint16_t missing_next;
    uint32_t begin_ms;

    dl_lidar_turn_t turn; /* the last complete turn */
    uint32_t good_ms;     /* when the last turn without large holes ended */
    bool good;

    /* where groups were: this turn and the two before, in cells of one degree */
    uint16_t seen[3][360];
    uint8_t seen_now;
} dl_lidar_t;

/* Replaces zeros in the filter fields by the built-in values for this type.
 * min_mm is the built-in value for the drone. */
void dl_lidar_fill_defaults(dl_lidar_setup_t *s, uint8_t type, uint16_t min_mm);

/* Forgets everything but the error counter. `setup` must have its built-in
 * values filled in. */
void dl_lidar_init(dl_lidar_t *l, const dl_lidar_setup_t *setup);

/* Feed bytes in any portions. Returns true if a turn was completed; it is then
 * in l->turn. */
bool dl_lidar_feed(dl_lidar_t *l, const uint8_t *data, size_t len, uint32_t now_ms);

/* True if a turn without large holes ended within max_age_ms. */
bool dl_lidar_alive(const dl_lidar_t *l, uint32_t now_ms, uint32_t max_age_ms);

/* Turns per second x 100, as the LiDAR reports it. */
uint16_t dl_lidar_turns(const dl_lidar_t *l);

/* The farthest a return can be from the centre of the drone, in metres. */
float dl_lidar_reach(const dl_lidar_t *l);

/* Nearest return in one of ArduPilot's 45-degree sectors (0 = nose, clockwise),
 * as a point at the height of the scan plane. Returns its distance, 0 = none. */
float dl_lidar_nearest(const dl_lidar_t *l, uint8_t sector, dl_vec3_t *point);

/* The last turn as a SCAN notification with bins of 2 or 3 degrees. Returns its
 * length in bytes. */
size_t dl_lidar_scan(const dl_lidar_t *l, uint8_t bin_deg, dl_scan_t *out);

/* Checksum over a packet without its last byte: CRC-8, polynomial 0x4D, start 0. */
uint8_t dl_lidar_crc(const uint8_t *data, size_t len);

#endif /* DL_LIDAR_H */
