/*
 * From 8x8 distance grids to obstacles: zone geometry, filtering, reduction to
 * the few points ArduPilot can use, and learning which zones see the drone.
 *
 * All positions are metres in the body frame: x forward, y right, z down.
 */
#ifndef DL_RANGING_H
#define DL_RANGING_H

#include <stdbool.h>
#include <stdint.h>

#include "dragon_link_protocol.h"

/* ArduPilot's proximity boundary: 8 sectors of 45 degrees around the vehicle
 * (sector 0 is centred on the nose, clockwise) and 5 layers of 30 degrees from
 * straight down (0) over horizontal (2) to straight up (4). */
#define DL_SECTORS 8
#define DL_LAYERS 5
#define DL_MIDDLE_LAYER 2
#define DL_FACES (DL_SECTORS * DL_LAYERS)
#define DL_SAME_M 0.02f

/* Target status codes of ST's driver that are accepted by default:
 *   5 = valid, 6 = valid but first range (no wrap-around check),
 *   9 = valid with a large pulse (often two merged targets).
 * ST gives 5 full and 6 and 9 half confidence, all others less. */
#define DL_STATUS_NO_TARGET 255u
#define DL_STATUS_OK_DEFAULT ((1u << 5) | (1u << 6) | (1u << 9))

typedef struct dl_vec3 {
    float x, y, z;
} dl_vec3_t;

/* One sensor's latest readings, already filtered. */
typedef struct dl_grid {
    uint16_t mm[DL_ZONE_COUNT]; /* distance or DL_MM_ code */
    uint32_t time_ms;
    bool valid;  /* at least one grid has arrived since the last restart */
} dl_grid_t;

typedef struct dl_learn {
    uint8_t state; /* DL_LEARN_ */
    uint16_t near_mm;
    uint32_t start_ms;
    uint32_t duration_ms;
    uint16_t frames[DL_SENSOR_COUNT];
    uint16_t hits[DL_SENSOR_COUNT][DL_ZONE_COUNT];
} dl_learn_t;

typedef struct dl_ranging {
    dl_sensor_mount_t mount[DL_SENSOR_COUNT];
    uint16_t min_mm;
    uint16_t max_mm;
    uint32_t status_ok; /* bit n set = target status n is accepted (n < 32) */
    dl_vec3_t ray[DL_SENSOR_COUNT][DL_ZONE_COUNT]; /* body-frame offset per metre of distance */
    float reach_m; /* farthest point any reading can produce, from the centre of the drone */
    dl_grid_t grid[DL_SENSOR_COUNT];
    dl_learn_t learn;
} dl_ranging_t;

/* What the newest grids show. Distances of 0 mean that nothing is there. */
typedef struct dl_scene {
    dl_vec3_t face[DL_LAYERS][DL_SECTORS]; /* nearest point in each face ... */
    float face_m[DL_LAYERS][DL_SECTORS];   /* ... and its distance */
    uint8_t faces;                         /* how many faces have a point */
    /* Nearest point of the middle layer that is not below the drone's centre, set
     * only where the nearest one of all is below and nearer by DL_SAME_M or more.
     * That one can be the ground, which ArduPilot throws away in low flight, and with
     * it the only news of a wall behind. If the two are about equally far, the one
     * that is not below takes the place in `face` and this is not needed. */
    dl_vec3_t level[DL_SECTORS];
    float level_m[DL_SECTORS];
    /* Nearest return of the scanning LiDAR in each sector (filled in by dl_link). */
    dl_vec3_t lidar[DL_SECTORS];
    float lidar_m[DL_SECTORS];
    float up_m;        /* free height above the centre of the drone, 0 = nothing seen */
    float nearest_m;   /* nearest of all obstacle points, 0 = none */
    float nearest_deg; /* its bearing, 0..360 clockwise from the nose */
} dl_scene_t;

/* Loads the mounting table and range limits; forgets all readings. */
void dl_ranging_init(dl_ranging_t *r, const dl_sensor_mount_t mount[DL_SENSOR_COUNT],
                     uint16_t min_mm, uint16_t max_mm);

/* Body-frame offset of the measured point per metre of reported distance:
 * point = position + distance * ray. */
dl_vec3_t dl_zone_ray(const dl_sensor_mount_t *mount, uint8_t zone);

bool dl_mask_get(const dl_sensor_mount_t *mount, uint8_t zone);

/* The face ArduPilot will put this point in, and its distance. */
float dl_face_of(dl_vec3_t p, uint8_t *layer, uint8_t *sector);

/* Stores one sensor's readings as ST's driver returns them (64 zones, one target
 * per zone), turned upright if its board hangs upside down. Also feeds a running
 * mask learning. */
void dl_ranging_grid(dl_ranging_t *r, uint8_t sensor, const int16_t mm[DL_ZONE_COUNT],
                     const uint8_t status[DL_ZONE_COUNT], const uint8_t targets[DL_ZONE_COUNT],
                     uint32_t now_ms);

/* Forget a sensor's readings (it was restarted or switched off). */
void dl_ranging_forget(dl_ranging_t *r, uint8_t sensor);

/* Sensors enabled in the layout / heard from within max_age_ms, as bit sets. */
uint8_t dl_ranging_fitted(const dl_ranging_t *r);
uint8_t dl_ranging_alive(const dl_ranging_t *r, uint32_t now_ms, uint32_t max_age_ms);

/* Combines the latest grids (not older than max_age_ms) of all sensors. With
 * `standing` set, points below the centre of the drone are left out: a drone on
 * its legs sees the ground around it only centimetres away, and ArduPilot would
 * refuse to arm because of it. */
void dl_ranging_reduce(const dl_ranging_t *r, uint32_t now_ms, uint32_t max_age_ms, bool standing,
                       dl_scene_t *out);

/* Updates nearest_m and nearest_deg with one more point. */
void dl_scene_nearest(dl_scene_t *scene, dl_vec3_t p, float dist);

/* Mask learning: collects readings for a while, then masks every zone that saw
 * something nearer than near_mm in at least a fifth of them. */
void dl_learn_start(dl_ranging_t *r, uint32_t now_ms, uint8_t seconds, uint16_t near_mm);
void dl_learn_cancel(dl_ranging_t *r);
/* Call regularly. Returns true once, when new masks have just been put into
 * r->mount. If the surroundings were not clear or data was missing, masks stay
 * as they were and learn.state says why. */
bool dl_learn_poll(dl_ranging_t *r, uint32_t now_ms, uint8_t rate_hz);
uint8_t dl_learn_percent(const dl_ranging_t *r, uint32_t now_ms);

#endif /* DL_RANGING_H */
