/* Both drones as they are built: does an obstacle come out where it is?
 *
 * The CAD's table stands here a second time, in the CAD's own words: where the face of
 * each sensor is, which way it looks, which way the edge with its cable socket points.
 * From that and from the makers' drawings this test works out what every sensor would
 * deliver, zone by zone and point by point, without any of the firmware's angles or
 * formulas. The readings go through the whole bridge, and what reaches the flight
 * controller and the phone has to fit the scene. */
#include <math.h>

#include "dl_link.h"
#include "lidar_sim.h"

#define RAD (SIM_PI / 180.0)

typedef struct vec {
    double x, y, z;
} vec_t;

typedef struct pod {
    vec_t at, look, socket;
} pod_t;

typedef struct drone {
    uint8_t airframe;
    pod_t pod[7];
    vec_t scanner; /* middle of its base */
    vec_t cable;   /* direction of its cable side */
} drone_t;

/* hardware/cad/README.md, section 2(d): metres; x forward, y right, z down */
#define UP {0, 0, -1}
#define DOWN {0, 0, 1}
#define NOSE {1, 0, 0}
#define RIGHT {0, 1, 0}
#define S60 0.8660254037844386
static const drone_t drones[2] = {
    {DL_AIRFRAME_S,
     {{{0.0771, 0, -0.0030}, {1, 0, 0}, UP},
      {{0.0823, 0.1030, -0.0160}, {0.5, S60, 0}, DOWN},
      {{-0.0823, 0.1030, -0.0160}, {-0.5, S60, 0}, DOWN},
      {{-0.1341, 0, -0.0328}, {-1, 0, 0}, UP},
      {{-0.0823, -0.1030, -0.0160}, {-0.5, -S60, 0}, DOWN},
      {{0.0823, -0.1030, -0.0160}, {0.5, -S60, 0}, DOWN},
      {{-0.1288, -0.0204, -0.0656}, UP, NOSE}},
     {0.0295, 0, -0.0614},
     RIGHT},
    {DL_AIRFRAME_L,
     {{{0.1371, 0, -0.0095}, {1, 0, 0}, UP},
      {{0.1175, 0.1260, 0.0225}, {0.5, S60, 0}, UP},
      {{-0.1175, 0.1260, 0.0225}, {-0.5, S60, 0}, UP},
      {{-0.1611, 0, -0.0388}, {-1, 0, 0}, UP},
      {{-0.1175, -0.1260, 0.0225}, {-0.5, -S60, 0}, UP},
      {{0.1175, -0.1260, 0.0225}, {0.5, -S60, 0}, UP},
      {{-0.1559, -0.0214, -0.0866}, UP, NOSE}},
     {0.0110, 0, -0.0834},
     NOSE}};

/* The scanner's housing, STL-27L datasheet V0.3, pages 6 to 8. */
#define BEAM_ABOVE_BASE 0.0270   /* 34.80 - 7.80 mm */
#define AXIS_TOWARDS_CABLE 0.0039 /* from the middle of the base with its ears */

/* What there is to see: a flat wall, floor or ceiling n.p = d, or a ball. */
typedef struct scene {
    vec_t n;
    double d; /* 0 = no wall */
    vec_t ball;
    double r; /* 0 = no ball */
} scene_t;

static dl_link_t L;

static double dot(vec_t a, vec_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static vec_t add(vec_t a, double k, vec_t b)
{
    return (vec_t){a.x + k * b.x, a.y + k * b.y, a.z + k * b.z};
}

static vec_t cross(vec_t a, vec_t b)
{
    return (vec_t){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static double length(vec_t a)
{
    return sqrt(dot(a, a));
}

/* ---- the sensors ---- */

/* ST's datasheet and the pod's board: looking out with the socket up, zone 0 is at the top
 * left, 7 at the top right, 63 at the bottom right, 7.5 degrees from one to the next. The
 * reading is the distance along the line of sight, not along the slanted ray. */
static double reading(const pod_t *p, int zone, const scene_t *s)
{
    const vec_t right = cross(p->look, p->socket);
    const vec_t ray = add(add(p->look, tan((zone % 8 - 3.5) * 7.5 * RAD), right),
                          tan((3.5 - zone / 8) * 7.5 * RAD), p->socket);
    double best = 1e9;
    if (s->d > 0 && dot(s->n, ray) > 1e-9) {
        best = (s->d - dot(s->n, p->at)) / dot(s->n, ray);
    }
    if (s->r > 0) {
        const vec_t to = add(s->ball, -1, p->at);
        const double a = dot(ray, ray), b = dot(ray, to), c = dot(to, to) - s->r * s->r;
        if (b > 0 && c > 0 && b * b > a * c && (b - sqrt(b * b - a * c)) / a < best) {
            best = (b - sqrt(b * b - a * c)) / a;
        }
    }
    return best;
}

static int look(const drone_t *d, const scene_t *s, uint32_t now)
{
    int hits = 0;
    for (uint8_t i = 0; i < 7; i++) {
        int16_t mm[64] = {0};
        uint8_t status[64];
        uint8_t targets[64] = {0};
        memset(status, 255, sizeof(status));
        for (int zone = 0; zone < 64; zone++) {
            const double m = reading(&d->pod[i], zone, s);
            if (m > 0.1 && m < 3.5) {
                mm[zone] = (int16_t)lround(m * 1000);
                status[zone] = 5;
                targets[zone] = 1;
                hits++;
            }
        }
        dl_link_grid(&L, i, mm, status, targets, now);
    }
    return hits;
}

/* The zero of the scanner is a quarter turn counter-clockwise from its cable side, seen
 * from above (the triangle on its cap). */
static sim_lidar_t scanner_of(const drone_t *d)
{
    sim_lidar_t dev = sim_stl27l();
    dev.sigma_m = 0;
    dev.x_m = d->scanner.x + AXIS_TOWARDS_CABLE * d->cable.x;
    dev.y_m = d->scanner.y + AXIS_TOWARDS_CABLE * d->cable.y;
    dev.yaw_deg = atan2(-d->cable.x, d->cable.y) / RAD;
    return dev;
}

/* ---- the flight controller ---- */

static vec_t point[64]; /* obstacles of the last set */
static unsigned points;
static double free_above; /* 0 = no message */

static double f32(const uint8_t *p)
{
    float v;
    memcpy(&v, p, 4);
    return (double)v;
}

static void on_frame(void *ctx, const dl_frame_t *f)
{
    (void)ctx;
    uint8_t p[64] = {0};
    memcpy(p, f->payload, f->payload_len < sizeof(p) ? f->payload_len : sizeof(p));
    if (f->msgid == DL_MSGID_OBSTACLE_DISTANCE_3D) {
        const vec_t v = {f32(p + 4), f32(p + 8), f32(p + 12)};
        if (length(v) <= f32(p + 20) && points < 64) { /* beyond the stated range it is no obstacle */
            point[points++] = v;
        }
    } else if (f->msgid == DL_MSGID_DISTANCE_SENSOR) {
        CHECK(p[12] == 24); /* upward */
        free_above = 0.01 * (p[8] | p[9] << 8);
    }
}

static void listen(uint32_t now)
{
    uint8_t out[DL_MAV_MAX_FRAME];
    size_t n;
    dl_parser_t parser;
    dl_parser_init(&parser);
    points = 0;
    free_above = 0;
    dl_link_poll(&L, now);
    while ((n = dl_link_to_fc(&L, out, sizeof(out))) > 0) {
        dl_parser_feed(&parser, out, n, now, on_frame, NULL);
    }
}

/* ArduPilot's sectors: 45 degrees each, number 0 around the nose, clockwise from above. */
static int sector_of(vec_t p)
{
    return (int)floor(fmod(atan2(p.y, p.x) / RAD + 360.0 + 22.5, 360.0) / 45.0);
}

static vec_t nearest(void)
{
    vec_t best = {1e9, 0, 0};
    for (unsigned i = 0; i < points; i++) {
        best = length(point[i]) < length(best) ? point[i] : best;
    }
    return best;
}

static void take_off(const drone_t *d, uint8_t lidar)
{
    static const dl_identity_t identity = {DL_BOARD_HOST, true, true, {0, 0}, "test"};
    static const uint8_t armed[] = {0xFD, 9, 0, 0, 0, 1, 1, 0, 0, 0, 4, 0, 0, 0, 2, 3, 0x81, 4, 3};
    uint8_t f[21];
    dl_config_t cfg;
    dl_config_defaults(&cfg, d->airframe);
    cfg.lidar.type = lidar;
    dl_link_init(&L, &cfg, &identity, NULL, 0);
    memcpy(f, armed, sizeof(armed));
    uint16_t crc = dl_crc_update(DL_CRC_INIT, f + 1, sizeof(armed) - 1);
    crc = dl_crc_update(crc, &dl_msg_find(0)->crc_extra, 1);
    f[19] = (uint8_t)crc;
    f[20] = (uint8_t)(crc >> 8);
    dl_link_from_fc(&L, f, sizeof(f), 0);
}

/* ---- tests ---- */

static void test_table(const drone_t *d)
{
    dl_info_t info;
    take_off(d, DL_LIDAR_AUTO);
    dl_link_get_info(&L, &info);
    CHECK(info.airframe == d->airframe);
    CHECK(!(info.flags & (DL_INFO_LAYOUT_PROVISIONAL | DL_INFO_LAYOUT_CUSTOM)));
    for (int i = 0; i < 7; i++) {
        const dl_sensor_mount_t *m = &info.sensors[i];
        CHECK_NEAR(m->x_mm, 1000 * d->pod[i].at.x, 0.51);
        CHECK_NEAR(m->y_mm, 1000 * d->pod[i].at.y, 0.51);
        CHECK_NEAR(m->z_mm, 1000 * d->pod[i].at.z, 0.51);
        CHECK(m->flags & DL_MOUNT_ENABLED);
        CHECK(((m->flags & DL_MOUNT_UP) != 0) == (i == 6) && ((m->flags & DL_MOUNT_FACES) != 0) == (i < 6));
        CHECK(((m->flags & DL_MOUNT_TURNED) != 0) == (d->pod[i].socket.z > 0));
    }
    CHECK(info.sensors[7].flags == 0);
    CHECK_NEAR(info.lidar.z_mm, 1000 * (d->scanner.z - BEAM_ABOVE_BASE), 0.51);
}

/* A wall in each of the eight directions, 0 = ahead, 2 = to the right. */
static void test_walls(const drone_t *d)
{
    take_off(d, DL_LIDAR_NONE);
    uint32_t now = 1000;
    for (int k = 0; k < 8; k++) {
        for (double dist = 0.6; dist < 3.0; dist += 0.3) {
            const scene_t s = {{cos(45 * k * RAD), sin(45 * k * RAD), 0}, dist, {0, 0, 0}, 0};
            now += 100;
            CHECK(look(d, &s, now) > 0);
            listen(now);
            CHECK(points > 0 && sector_of(nearest()) == k);
            CHECK(length(nearest()) > dist - 0.003 && length(nearest()) < 1.05 * dist);
            for (unsigned i = 0; i < points; i++) {
                CHECK_NEAR(dot(s.n, point[i]), dist, 0.003);
            }
        }
    }
}

static void test_above_and_below(const drone_t *d)
{
    take_off(d, DL_LIDAR_NONE);
    uint32_t now = 1000;
    for (double h = 0.4; h < 3.0; h += 0.2) {
        const scene_t ceiling = {UP, h, {0, 0, 0}, 0};
        now += 100;
        CHECK(look(d, &ceiling, now) >= 64);
        listen(now);
        CHECK_NEAR(free_above, h, 0.006);
        for (unsigned i = 0; i < points; i++) {
            CHECK_NEAR(point[i].z, -h, 0.003);
        }
        const scene_t floor_below = {DOWN, h, {0, 0, 0}, 0};
        now += 100;
        (void)look(d, &floor_below, now);
        listen(now);
        CHECK(free_above == 0 && (points > 0 || h > 1.5));
        for (unsigned i = 0; i < points; i++) {
            CHECK_NEAR(point[i].z, h, 0.003);
        }
    }
}

/* A ball anywhere: both the flight controller's points and the phone's pictures put it where
 * it is, and in the pictures it is the right way up. */
static void test_balls(const drone_t *d)
{
    dl_info_t info;
    take_off(d, DL_LIDAR_NONE);
    dl_link_get_info(&L, &info);
    uint32_t now = 1000;
    unsigned seen = 0;
    unsigned pictures[7] = {0};
    rnd_seed(d->airframe);
    for (int n = 0; n < 20000; n++) {
        const double az = 360 * sim_uniform() * RAD, up = asin(2 * sim_uniform() - 1);
        const double away = 0.7 + 2.3 * sim_uniform();
        const scene_t s = {{0, 0, 0}, 0,
                           {away * cos(up) * cos(az), away * cos(up) * sin(az), -away * sin(up)},
                           0.1 + 0.2 * sim_uniform()};
        now += 100;
        const int hits = look(d, &s, now);
        listen(now);
        seen += hits > 0;
        for (unsigned i = 0; i < points; i++) {
            CHECK_NEAR(length(add(point[i], -1, s.ball)), s.r, 0.004);
        }
        int found = 0;
        for (uint8_t i = 0; i < 7; i++) {
            dl_ranges_t g;
            const dl_sensor_mount_t *m = &info.sensors[i];
            CHECK(dl_link_get_ranges(&L, i, &g));
            for (int zone = 0; zone < 64; zone++) {
                if (g.mm[zone] >= DL_MM_MASKED) {
                    continue;
                }
                /* the app's way: the formula in the protocol header, with INFO's table */
                const double r = g.mm[zone] * 0.001, y = m->yaw_cdeg * 0.01 * RAD, q = m->pitch_cdeg * 0.01 * RAD;
                const double right = r * tan((zone % 8 - 3.5) * 7.5 * RAD);
                const double high = r * tan((3.5 - zone / 8) * 7.5 * RAD);
                const double level = r * cos(q) - high * sin(q); /* pitch lifts the nose */
                const vec_t p = {m->x_mm * 0.001 + level * cos(y) - right * sin(y),
                                 m->y_mm * 0.001 + level * sin(y) + right * cos(y),
                                 m->z_mm * 0.001 - r * sin(q) - high * cos(q)};
                CHECK_NEAR(length(add(p, -1, s.ball)), s.r, 0.004);
                /* row 0 is the top; of the upward sensor it is the row nearest to the nose */
                const vec_t from = add(p, -1, d->pod[i].at);
                CHECK((i == 6 ? from.x > 0 : from.z < 0) == (zone / 8 < 4));
                found++;
                pictures[i]++;
            }
            CHECK(m->roll_cdeg == 0);
        }
        CHECK(found == hits);
    }
    CHECK(seen > 5000);
    for (int i = 0; i < 7; i++) {
        CHECK(pictures[i] > 2000);
    }
}

/* The scanner: walls in the eight directions, then a post anywhere. */
static void test_scanner(const drone_t *d)
{
    static const scene_t nothing;
    sim_lidar_t dev = scanner_of(d);
    take_off(d, DL_LIDAR_STL27L);
    uint32_t now = 0;
    for (int n = -5; n < 80; n++) {
        const double dist = 3 + 0.1 * n;
        const double az = n < 8 ? 45 * n : 5 * (n - 8), c = cos(az * RAD), s = sin(az * RAD);
        const sim_thing_t thing = n < 8 ? (sim_thing_t){dist * c - s, dist * s + c, dist * c + s, dist * s - c, 0, 200}
                                        : (sim_thing_t){dist * c, dist * s, 0, 0, 0.1, 200};
        for (uint32_t end = now + 500; now < end; now += 10) {
            for (double until = dev.time_ms + 10; dev.time_ms < until;) {
                uint8_t packet[47];
                sim_packet(&dev, &thing, 1, packet);
                dl_link_from_lidar(&L, packet, sizeof(packet), now);
            }
            if (now % 100 == 0) {
                (void)look(d, &nothing, now);
            }
            listen(now);
        }
        if (n < 0) {
            continue; /* it needs some time after power-up */
        }
        for (int i = 0; i < 10 && points == 0; i++) { /* sets do not come with every call */
            now += 10;
            listen(now);
        }
        CHECK(points > 0);
        const vec_t p = nearest();
        CHECK(sector_of(p) == sector_of((vec_t){c, s, 0}));
        CHECK_NEAR(p.z, d->scanner.z - BEAM_ABOVE_BASE, 0.001);
        dl_scan_t scan;
        dl_lidar_scan(&L.lidar, 2, &scan);
        int first = -1;
        for (int b = 0; b < scan.count; b++) {
            if (scan.bin[b] != 0 && (first < 0 || scan.bin[b] < scan.bin[first])) {
                first = b;
            }
        }
        const double off = fabs(remainder(2 * first - az, 360));
        if (n < 8) { /* a wall 2 m wide, square to the direction */
            CHECK_NEAR(p.x * c + p.y * s, dist, 0.02);
            CHECK(off < 12); /* the nearest 5 cm step covers that much of it */
        } else {
            CHECK_NEAR(hypot(p.x - dist * c, p.y - dist * s), 0.1, 0.03);
            CHECK(off < 3);
        }
        CHECK_NEAR(0.05 * scan.bin[first], n < 8 ? dist : dist - 0.1, 0.06);
    }
}

int main(void)
{
    for (int i = 0; i < 2; i++) {
        test_table(&drones[i]);
        test_walls(&drones[i]);
        test_above_and_below(&drones[i]);
        test_balls(&drones[i]);
        test_scanner(&drones[i]);
    }
    return test_result("test_airframes");
}
