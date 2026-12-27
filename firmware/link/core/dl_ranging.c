#include "dl_ranging.h"

#include <math.h>
#include <string.h>

#define DEG_PER_RAD 57.295779513f
#define HALF_PI 1.5707963268f

static float cdeg_to_rad(int16_t cdeg)
{
    return (float)cdeg * (0.01f / DEG_PER_RAD);
}

/* ---- geometry ------------------------------------------------------------ */

/* Zone direction in the sensor's own frame: x along the line of sight, y right,
 * z down. The sensor reports the distance along x, whatever the zone's angle. */
static dl_vec3_t zone_in_sensor_frame(const dl_sensor_mount_t *m, uint8_t zone)
{
    const int row = zone / DL_ZONE_COLS;
    int col = zone % DL_ZONE_COLS;
    if (m->flags & DL_MOUNT_MIRROR) {
        col = DL_ZONE_COLS - 1 - col;
    }
    const float pitch_rad = (float)DL_ZONE_PITCH_CDEG * (0.01f / DEG_PER_RAD);
    const dl_vec3_t s = {1.0f, tanf(((float)col - 3.5f) * pitch_rad),
                         -tanf((3.5f - (float)row) * pitch_rad)};
    return s;
}

typedef struct rotation {
    float cr, sr, cp, sp, cy, sy;
} rotation_t;

static rotation_t mount_rotation(const dl_sensor_mount_t *m)
{
    const float roll = cdeg_to_rad(m->roll_cdeg);
    const float pitch = cdeg_to_rad(m->pitch_cdeg);
    const float yaw = cdeg_to_rad(m->yaw_cdeg);
    const rotation_t q = {cosf(roll), sinf(roll), cosf(pitch), sinf(pitch), cosf(yaw), sinf(yaw)};
    return q;
}

/* Rx(roll), then Ry(pitch), then Rz(yaw) */
static dl_vec3_t rotate(const rotation_t *q, dl_vec3_t s)
{
    const dl_vec3_t a = {s.x, q->cr * s.y - q->sr * s.z, q->sr * s.y + q->cr * s.z};
    const dl_vec3_t b = {q->cp * a.x + q->sp * a.z, a.y, -q->sp * a.x + q->cp * a.z};
    const dl_vec3_t c = {q->cy * b.x - q->sy * b.y, q->sy * b.x + q->cy * b.y, b.z};
    return c;
}

dl_vec3_t dl_zone_ray(const dl_sensor_mount_t *m, uint8_t zone)
{
    const rotation_t q = mount_rotation(m);
    return rotate(&q, zone_in_sensor_frame(m, zone));
}

bool dl_mask_get(const dl_sensor_mount_t *m, uint8_t zone)
{
    const uint32_t row = m->mask[zone / DL_ZONE_COLS];
    return (row & (1u << (zone % DL_ZONE_COLS))) != 0;
}

static float wrap_360(float deg)
{
    deg = fmodf(deg, 360.0f);
    return deg < 0.0f ? deg + 360.0f : deg;
}

static float bearing_deg(dl_vec3_t p)
{
    return wrap_360(atan2f(p.y, p.x) * DEG_PER_RAD);
}

/* Same arithmetic as ArduPilot 4.7: AP_Proximity_MAV::handle_obstacle_distance_3d_msg()
 * and AP_Proximity_Boundary_3D::get_face(). */
float dl_face_of(dl_vec3_t p, uint8_t *layer, uint8_t *sector)
{
    const float up = -p.z;
    const float level = sqrtf(p.x * p.x + p.y * p.y);
    const float yaw = bearing_deg(p);
    float pitch = (HALF_PI - atan2f(level, up)) * DEG_PER_RAD; /* -90 = down, +90 = up */
    pitch = fminf(fmaxf(pitch, -75.0f), 74.9f);

    *sector = (uint8_t)(wrap_360(yaw + 22.5f) / 45.0f);
    if (*sector >= DL_SECTORS) {
        *sector = 0; /* rounding just below 360 */
    }
    *layer = (uint8_t)((pitch + 75.0f) / 30.0f);
    return sqrtf(p.x * p.x + p.y * p.y + p.z * p.z);
}

void dl_ranging_init(dl_ranging_t *r, const dl_sensor_mount_t mount[DL_SENSOR_COUNT],
                     uint16_t min_mm, uint16_t max_mm)
{
    memset(r, 0, sizeof(*r));
    memcpy(r->mount, mount, sizeof(r->mount));
    r->min_mm = min_mm;
    r->max_mm = max_mm;
    r->status_ok = DL_STATUS_OK_DEFAULT;

    const float max_m = (float)max_mm * 0.001f;
    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        const dl_sensor_mount_t *m = &r->mount[s];
        const float away = sqrtf((float)m->x_mm * (float)m->x_mm + (float)m->y_mm * (float)m->y_mm +
                                 (float)m->z_mm * (float)m->z_mm) * 0.001f;
        const rotation_t q = mount_rotation(m);
        for (uint8_t z = 0; z < DL_ZONE_COUNT; z++) {
            const dl_vec3_t ray = rotate(&q, zone_in_sensor_frame(m, z));
            r->ray[s][z] = ray;
            const float reach =
                away + max_m * sqrtf(ray.x * ray.x + ray.y * ray.y + ray.z * ray.z);
            if ((m->flags & DL_MOUNT_ENABLED) && reach > r->reach_m) {
                r->reach_m = reach;
            }
        }
    }
    if (r->reach_m < max_m) {
        r->reach_m = max_m; /* no sensor enabled */
    }
}

/* ---- readings ------------------------------------------------------------ */

static bool trusted(const dl_ranging_t *r, uint8_t status)
{
    return status < 32u && ((r->status_ok >> status) & 1u) != 0;
}

void dl_ranging_grid(dl_ranging_t *r, uint8_t sensor, const int16_t mm[DL_ZONE_COUNT],
                     const uint8_t status[DL_ZONE_COUNT], const uint8_t targets[DL_ZONE_COUNT],
                     uint32_t now_ms)
{
    if (sensor >= DL_SENSOR_COUNT || !(r->mount[sensor].flags & DL_MOUNT_ENABLED)) {
        return;
    }
    dl_grid_t *g = &r->grid[sensor];
    const bool learning = r->learn.state == DL_LEARN_RUNNING;
    const bool turned = (r->mount[sensor].flags & DL_MOUNT_TURNED) != 0;

    for (uint8_t z = 0; z < DL_ZONE_COUNT; z++) {
        /* z counts from the top left corner; a sensor that hangs upside down
         * has its last zone there */
        const uint8_t in = turned ? (uint8_t)(DL_ZONE_COUNT - 1 - z) : z;
        uint16_t v;
        if (targets[in] == 0 || status[in] == DL_STATUS_NO_TARGET) {
            v = DL_MM_NO_TARGET;
        } else if (!trusted(r, status[in]) || mm[in] <= 0) {
            v = DL_MM_INVALID;
        } else {
            v = (uint16_t)mm[in];
            /* Learning looks at everything the sensor sees, also at zones that
             * are masked now or nearer than the lower limit. */
            if (learning && v < r->learn.near_mm && r->learn.hits[sensor][z] < UINT16_MAX) {
                r->learn.hits[sensor][z]++;
            }
            if (v < r->min_mm) {
                v = DL_MM_INVALID;
            } else if (v > r->max_mm) {
                v = DL_MM_NO_TARGET;
            }
        }
        g->mm[z] = dl_mask_get(&r->mount[sensor], z) ? (uint16_t)DL_MM_MASKED : v;
    }
    if (learning && r->learn.frames[sensor] < UINT16_MAX) {
        r->learn.frames[sensor]++;
    }
    g->time_ms = now_ms;
    g->valid = true;
}

void dl_ranging_forget(dl_ranging_t *r, uint8_t sensor)
{
    if (sensor < DL_SENSOR_COUNT) {
        r->grid[sensor].valid = false;
    }
}

uint8_t dl_ranging_fitted(const dl_ranging_t *r)
{
    uint8_t bits = 0;
    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        if (r->mount[s].flags & DL_MOUNT_ENABLED) {
            bits |= (uint8_t)(1u << s);
        }
    }
    return bits;
}

uint8_t dl_ranging_alive(const dl_ranging_t *r, uint32_t now_ms, uint32_t max_age_ms)
{
    uint8_t bits = 0;
    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        const dl_grid_t *g = &r->grid[s];
        if ((r->mount[s].flags & DL_MOUNT_ENABLED) && g->valid &&
            (uint32_t)(now_ms - g->time_ms) <= max_age_ms) {
            bits |= (uint8_t)(1u << s);
        }
    }
    return bits;
}

/* ---- reduction ----------------------------------------------------------- */

void dl_ranging_reduce(const dl_ranging_t *r, uint32_t now_ms, uint32_t max_age_ms, bool standing,
                       dl_scene_t *out)
{
    memset(out, 0, sizeof(*out));
    const uint8_t alive = dl_ranging_alive(r, now_ms, max_age_ms);

    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        if (!(alive & (1u << s))) {
            continue;
        }
        const dl_sensor_mount_t *m = &r->mount[s];
        const dl_grid_t *g = &r->grid[s];
        for (uint8_t z = 0; z < DL_ZONE_COUNT; z++) {
            if (g->mm[z] >= DL_MM_MASKED) {
                continue; /* one of the DL_MM_ codes */
            }
            const float d = (float)g->mm[z] * 0.001f;
            const dl_vec3_t p = {
                (float)m->x_mm * 0.001f + d * r->ray[s][z].x,
                (float)m->y_mm * 0.001f + d * r->ray[s][z].y,
                (float)m->z_mm * 0.001f + d * r->ray[s][z].z,
            };
            if ((m->flags & DL_MOUNT_UP) && p.z < 0.0f && (out->up_m == 0.0f || -p.z < out->up_m)) {
                out->up_m = -p.z;
            }
            if (!(m->flags & DL_MOUNT_FACES) || (standing && p.z > 0.0f)) {
                continue;
            }
            uint8_t layer = 0;
            uint8_t sector = 0;
            const float dist = dl_face_of(p, &layer, &sector);
            if (dist <= 0.0f) {
                continue;
            }
            float *best = &out->face_m[layer][sector];
            if (*best == 0.0f) {
                out->faces++;
            }
            if (*best == 0.0f || dist < *best) {
                *best = dist;
                out->face[layer][sector] = p;
            }
            if (layer == DL_MIDDLE_LAYER && p.z <= 0.0f &&
                (out->level_m[sector] == 0.0f || dist < out->level_m[sector])) {
                out->level_m[sector] = dist;
                out->level[sector] = p;
            }
            dl_scene_nearest(out, p, dist);
        }
    }
    for (uint8_t sector = 0; sector < DL_SECTORS; sector++) {
        dl_vec3_t *nearest = &out->face[DL_MIDDLE_LAYER][sector];
        float *nearest_m = &out->face_m[DL_MIDDLE_LAYER][sector];
        if (out->level_m[sector] > 0.0f && out->level_m[sector] < *nearest_m + DL_SAME_M) {
            *nearest = out->level[sector];
            *nearest_m = out->level_m[sector];
        }
        if (nearest->z <= 0.0f) {
            out->level_m[sector] = 0.0f; /* it is the same point */
        }
    }
}

void dl_scene_nearest(dl_scene_t *scene, dl_vec3_t p, float dist)
{
    if (scene->nearest_m == 0.0f || dist < scene->nearest_m) {
        scene->nearest_m = dist;
        scene->nearest_deg = bearing_deg(p);
    }
}

/* ---- mask learning ------------------------------------------------------- */

#define LEARN_DEFAULT_S 10u
#define LEARN_MAX_S 60u
#define LEARN_DEFAULT_NEAR_MM 400u
#define LEARN_MAX_MASKED 40u /* of 64 zones; more means something is in the way */

void dl_learn_start(dl_ranging_t *r, uint32_t now_ms, uint8_t seconds, uint16_t near_mm)
{
    if (seconds == 0) {
        seconds = LEARN_DEFAULT_S;
    }
    if (seconds > LEARN_MAX_S) {
        seconds = LEARN_MAX_S;
    }
    memset(&r->learn, 0, sizeof(r->learn));
    r->learn.state = DL_LEARN_RUNNING;
    r->learn.near_mm = near_mm == 0 ? LEARN_DEFAULT_NEAR_MM : near_mm;
    r->learn.start_ms = now_ms;
    r->learn.duration_ms = (uint32_t)seconds * 1000u;
}

void dl_learn_cancel(dl_ranging_t *r)
{
    if (r->learn.state == DL_LEARN_RUNNING) {
        r->learn.state = DL_LEARN_CANCELLED;
    }
}

uint8_t dl_learn_percent(const dl_ranging_t *r, uint32_t now_ms)
{
    if (r->learn.state != DL_LEARN_RUNNING) {
        return r->learn.state == DL_LEARN_DONE ? 100 : 0;
    }
    const uint32_t t = (uint32_t)(now_ms - r->learn.start_ms);
    const uint32_t percent = t >= r->learn.duration_ms ? 100u : t * 100u / r->learn.duration_ms;
    return (uint8_t)percent;
}

bool dl_learn_poll(dl_ranging_t *r, uint32_t now_ms, uint8_t rate_hz)
{
    dl_learn_t *l = &r->learn;
    if (l->state != DL_LEARN_RUNNING || (uint32_t)(now_ms - l->start_ms) < l->duration_ms) {
        return false;
    }
    /* at least half of the readings that should have come */
    const uint32_t enough = (l->duration_ms * rate_hz) / 2000u;
    uint8_t mask[DL_SENSOR_COUNT][DL_ZONE_ROWS];
    memset(mask, 0, sizeof(mask));

    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        if (!(r->mount[s].flags & DL_MOUNT_ENABLED)) {
            continue;
        }
        if (l->frames[s] == 0 || l->frames[s] < enough) {
            l->state = DL_LEARN_NO_DATA;
            return false;
        }
        uint8_t masked = 0;
        for (uint8_t z = 0; z < DL_ZONE_COUNT; z++) {
            if ((uint32_t)l->hits[s][z] * 5u >= l->frames[s]) {
                mask[s][z / DL_ZONE_COLS] |= (uint8_t)(1u << (z % DL_ZONE_COLS));
                masked++;
            }
        }
        if (masked > LEARN_MAX_MASKED) {
            l->state = DL_LEARN_NOT_CLEAR;
            return false;
        }
    }
    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        if (r->mount[s].flags & DL_MOUNT_ENABLED) {
            memcpy(r->mount[s].mask, mask[s], sizeof(mask[s]));
        }
    }
    l->state = DL_LEARN_DONE;
    return true;
}
