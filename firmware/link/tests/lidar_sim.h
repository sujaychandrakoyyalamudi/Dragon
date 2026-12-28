/* A make-believe LDROBOT LiDAR for the tests: looks at a flat world of walls and
 * posts and speaks the documented packet format. Written independently of
 * core/dl_lidar.c: double precision, checksum bit by bit. */
#ifndef DL_LIDAR_SIM_H
#define DL_LIDAR_SIM_H

#include <math.h>
#include <stdbool.h>

#include "test.h"

#define SIM_PI 3.14159265358979323846

typedef struct sim_thing {
    double x0, y0, x1, y1; /* wall from 0 to 1, metres in the body frame (x forward, y right) */
    double r;              /* > 0: a post with this radius around x0, y0 */
    uint8_t light;         /* intensity of its returns */
} sim_thing_t;

typedef struct sim_lidar {
    /* the device */
    double points_per_s;
    double turns_per_s;
    double range_m;
    double sigma_m; /* noise of the distance */
    /* how it is mounted */
    double x_m, y_m, yaw_deg;
    bool inverted;
    /* light that is not there */
    double ghosts;               /* share of rays that report a false return */
    double ghost_min_m, ghost_max_m;
    unsigned ghost_light_max;    /* intensities 1 .. this */
    /* state */
    double angle; /* the LiDAR's own angle of the next point, degrees */
    double time_ms;
    unsigned long ghosts_made;
} sim_lidar_t;

static inline double sim_uniform(void)
{
    return (double)(rnd() >> 8) / 16777216.0;
}

static inline double sim_gauss(void)
{
    double sum = -6.0;
    for (int i = 0; i < 12; i++) {
        sum += sim_uniform();
    }
    return sum;
}

static inline sim_lidar_t sim_stl27l(void)
{
    const sim_lidar_t s = {.points_per_s = 21600, .turns_per_s = 10, .range_m = 25, .sigma_m = 0.015};
    return s;
}

static inline sim_lidar_t sim_ld19(void)
{
    const sim_lidar_t s = {.points_per_s = 4500, .turns_per_s = 10, .range_m = 12, .sigma_m = 0.010};
    return s;
}

/* Bearing of the beam in the body frame, degrees clockwise from the nose. */
static inline double sim_bearing(const sim_lidar_t *s, double angle)
{
    return s->yaw_deg + (s->inverted ? -angle : angle);
}

static inline double sim_ray(const sim_lidar_t *s, const sim_thing_t *things, int n, double bearing,
                             uint8_t *light)
{
    const double dx = cos(bearing * SIM_PI / 180), dy = sin(bearing * SIM_PI / 180);
    double best = 1e9;
    for (int i = 0; i < n; i++) {
        const sim_thing_t *t = &things[i];
        double d = 1e9;
        if (t->r > 0) {
            const double cx = t->x0 - s->x_m, cy = t->y0 - s->y_m;
            const double along = cx * dx + cy * dy;
            const double off2 = cx * cx + cy * cy - along * along;
            if (along > 0 && off2 <= t->r * t->r) {
                d = along - sqrt(t->r * t->r - off2);
            }
        } else {
            const double ex = t->x1 - t->x0, ey = t->y1 - t->y0;
            const double det = ex * dy - ey * dx;
            if (fabs(det) > 1e-12) {
                const double ax = t->x0 - s->x_m, ay = t->y0 - s->y_m;
                const double along = (ay * ex - ax * ey) / det;
                const double u = (ay * dx - ax * dy) / det;
                if (along > 0 && u >= 0 && u <= 1) {
                    d = along;
                }
            }
        }
        if (d < best) {
            best = d;
            *light = t->light;
        }
    }
    return best;
}

static inline uint8_t sim_crc(const uint8_t *p, int n)
{
    uint8_t crc = 0;
    for (int i = 0; i < n; i++) {
        for (int bit = 7; bit >= 0; bit--) {
            const bool top = ((crc >> 7) ^ (p[i] >> bit)) & 1;
            crc = (uint8_t)((crc << 1) ^ (top ? 0x4D : 0));
        }
    }
    return crc;
}

static inline void sim_put16(uint8_t *p, unsigned v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

/* Measures twelve points and writes them as one packet of 47 bytes. */
static inline void sim_packet(sim_lidar_t *s, const sim_thing_t *things, int n, uint8_t out[47])
{
    const double step = 360.0 * s->turns_per_s / s->points_per_s;
    out[0] = 0x54;
    out[1] = 0x2C;
    sim_put16(out + 2, (unsigned)lround(360.0 * s->turns_per_s));
    sim_put16(out + 4, (unsigned)lround(s->angle * 100) % 36000u);
    for (int i = 0; i < 12; i++) {
        uint8_t light = 0;
        double d = sim_ray(s, things, n, sim_bearing(s, s->angle + i * step), &light);
        d = d > s->range_m ? 0 : d + s->sigma_m * sim_gauss();
        if (s->ghosts > 0 && sim_uniform() < s->ghosts) {
            const double ghost = s->ghost_min_m + (s->ghost_max_m - s->ghost_min_m) * sim_uniform();
            if (d == 0 || ghost < d) { /* the LiDAR reports the nearer one */
                d = ghost;
                light = (uint8_t)(1 + rnd_below(s->ghost_light_max));
                s->ghosts_made++;
            }
        }
        const long mm = lround(d * 1000);
        sim_put16(out + 6 + 3 * i, mm <= 0 ? 0u : (unsigned)mm);
        out[8 + 3 * i] = mm <= 0 ? 0 : light;
    }
    sim_put16(out + 42, (unsigned)lround((s->angle + 11 * step) * 100) % 36000u);
    s->time_ms += 12 * 1000.0 / s->points_per_s;
    sim_put16(out + 44, (unsigned)s->time_ms % 30000u);
    out[46] = sim_crc(out, 46);
    s->angle = fmod(s->angle + 12 * step, 360.0);
}

#endif /* DL_LIDAR_SIM_H */
