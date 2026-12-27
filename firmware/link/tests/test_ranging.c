/* Geometry, filtering, reduction to ArduPilot's faces, mask learning.
 *
 * The simulated walls use their own double-precision rotation code, so an error
 * in the firmware's geometry cannot cancel out. */
#include <math.h>

#include "dl_config.h"
#include "dl_ranging.h"
#include "test.h"

#define PI 3.14159265358979323846
#define DEG(x) ((x) * PI / 180.0)

static dl_ranging_t r;
static dl_config_t cfg;

static int16_t mm[64];
static uint8_t st[64];
static uint8_t nb[64];

typedef struct vec {
    double x, y, z;
} vec_t;

static double dot(vec_t a, vec_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/* Reference model: body-frame ray of a zone of the upright picture, scaled to length 1
 * along the line of sight. Built from rotation matrices applied one after the other. */
static vec_t ref_ray(const dl_sensor_mount_t *m, int zone)
{
    const double col = (m->flags & DL_MOUNT_MIRROR) ? 7 - zone % 8 : zone % 8;
    const double row = zone / 8;
    vec_t v = {1.0, tan(DEG((col - 3.5) * 7.5)), -tan(DEG((3.5 - row) * 7.5))};
    double a = DEG(m->roll_cdeg / 100.0); /* about x: right wing down */
    v = (vec_t){v.x, v.y * cos(a) - v.z * sin(a), v.y * sin(a) + v.z * cos(a)};
    a = DEG(m->pitch_cdeg / 100.0); /* about y: nose up */
    v = (vec_t){v.x * cos(a) + v.z * sin(a), v.y, -v.x * sin(a) + v.z * cos(a)};
    a = DEG(m->yaw_cdeg / 100.0); /* about z: clockwise from above */
    v = (vec_t){v.x * cos(a) - v.y * sin(a), v.x * sin(a) + v.y * cos(a), v.z};
    return v;
}

static vec_t mount_pos(const dl_sensor_mount_t *m)
{
    return (vec_t){m->x_mm / 1000.0, m->y_mm / 1000.0, m->z_mm / 1000.0};
}

static void clear_grid(void)
{
    for (int z = 0; z < 64; z++) {
        mm[z] = 0;
        st[z] = 255;
        nb[z] = 0;
    }
}

/* Where a sensor delivers zone z of the upright picture. */
static int raw(uint8_t s, int z)
{
    return (cfg.mount[s].flags & DL_MOUNT_TURNED) ? 63 - z : z;
}

/* What sensor `s` reports for the plane n.p = d (n points away from the drone). */
static int see_plane(uint8_t s, vec_t n, double d)
{
    int hits = 0;
    clear_grid();
    for (int z = 0; z < 64; z++) {
        const vec_t ray = ref_ray(&cfg.mount[s], raw(s, z));
        const double along = dot(n, ray);
        if (along <= 1e-6) {
            continue;
        }
        const double range = (d - dot(n, mount_pos(&cfg.mount[s]))) / along;
        if (range > 0 && range < 3.5) {
            mm[z] = (int16_t)lround(range * 1000.0);
            st[z] = 5;
            nb[z] = 1;
            hits++;
        }
    }
    return hits;
}

static void load(uint8_t airframe)
{
    dl_config_defaults(&cfg, airframe);
    dl_ranging_init(&r, cfg.mount, cfg.min_mm, cfg.max_mm);
}

/* ---- tests ---------------------------------------------------------------- */

static void test_zone_directions(void)
{
    dl_sensor_mount_t m;
    memset(&m, 0, sizeof(m));
    m.flags = DL_MOUNT_ENABLED;

    /* Looking out along +x: zone 0 is up and to the left. */
    const dl_vec3_t z0 = dl_zone_ray(&m, 0);
    const dl_vec3_t z7 = dl_zone_ray(&m, 7);
    const dl_vec3_t z56 = dl_zone_ray(&m, 56);
    const dl_vec3_t z63 = dl_zone_ray(&m, 63);
    CHECK_NEAR(z0.x, 1.0, 1e-6);
    CHECK_NEAR(z0.y, -tan(DEG(26.25)), 1e-6);
    CHECK_NEAR(z0.z, -tan(DEG(26.25)), 1e-6);
    CHECK(z7.y > 0 && z7.z < 0);   /* right, up */
    CHECK(z56.y < 0 && z56.z > 0); /* left, down */
    CHECK(z63.y > 0 && z63.z > 0); /* right, down */

    m.flags |= DL_MOUNT_MIRROR;
    CHECK(dl_zone_ray(&m, 0).y > 0 && dl_zone_ray(&m, 0).z < 0);
    m.flags = DL_MOUNT_ENABLED;

    /* module turned a quarter clockwise, seen looking out: top-left goes top-right */
    m.roll_cdeg = 9000;
    CHECK(dl_zone_ray(&m, 0).y > 0 && dl_zone_ray(&m, 0).z < 0);
    m.roll_cdeg = 0;

    /* looking right: the image's right-hand side is towards the tail */
    m.yaw_cdeg = 9000;
    CHECK_NEAR(dl_zone_ray(&m, 27).y, 1.0, 1e-6);
    CHECK(dl_zone_ray(&m, 7).x < 0);
    m.yaw_cdeg = 0;

    /* looking up: the line of sight is -z, the image's top edge towards the tail */
    m.pitch_cdeg = 9000;
    CHECK_NEAR(dl_zone_ray(&m, 27).z, -1.0, 1e-6);
    CHECK(dl_zone_ray(&m, 0).x < 0 && dl_zone_ray(&m, 0).y < 0);

    /* random mounts against the reference model */
    for (int i = 0; i < 3000; i++) {
        m.yaw_cdeg = (int16_t)((int)rnd_below(36001) - 18000);
        m.pitch_cdeg = (int16_t)((int)rnd_below(18001) - 9000);
        m.roll_cdeg = (int16_t)((int)rnd_below(36001) - 18000);
        m.flags = rnd_below(2) ? DL_MOUNT_ENABLED : DL_MOUNT_ENABLED | DL_MOUNT_MIRROR;
        const uint8_t z = (uint8_t)rnd_below(64);
        const dl_vec3_t got = dl_zone_ray(&m, z);
        const vec_t want = ref_ray(&m, z);
        CHECK_NEAR(got.x, want.x, 2e-6);
        CHECK_NEAR(got.y, want.y, 2e-6);
        CHECK_NEAR(got.z, want.z, 2e-6);
    }
}

/* A board that hangs upside down gives the same picture, masks and points as one that
 * does not, although its zones arrive in the opposite order. */
static void test_turned(void)
{
    static dl_ranging_t up;
    static dl_ranging_t down;
    for (uint32_t seed = 1; seed <= 500; seed++) {
        rnd_seed(seed);
        dl_config_defaults(&cfg, DL_AIRFRAME_L); /* where nothing is turned */
        for (int s = 0; s < 7; s++) {
            CHECK(!(cfg.mount[s].flags & DL_MOUNT_TURNED));
            cfg.mount[s].mask[rnd_below(8)] = (uint8_t)rnd();
        }
        dl_ranging_init(&up, cfg.mount, cfg.min_mm, cfg.max_mm);
        for (int s = 0; s < 7; s++) {
            cfg.mount[s].flags |= DL_MOUNT_TURNED;
        }
        dl_ranging_init(&down, cfg.mount, cfg.min_mm, cfg.max_mm);
        dl_learn_start(&up, 0, 1, 0);
        dl_learn_start(&down, 0, 1, 0);
        for (uint8_t s = 0; s < 7; s++) {
            int16_t mm2[64];
            uint8_t st2[64];
            uint8_t nb2[64];
            for (int z = 0; z < 64; z++) {
                mm[z] = mm2[63 - z] = (int16_t)rnd_below(4000);
                st[z] = st2[63 - z] = (uint8_t)(rnd_below(4) ? 5 : rnd_below(12));
                nb[z] = nb2[63 - z] = (uint8_t)(rnd_below(8) != 0);
            }
            for (uint32_t t = 0; t < 1000; t += 100) {
                dl_ranging_grid(&up, s, mm, st, nb, t);
                dl_ranging_grid(&down, s, mm2, st2, nb2, t);
            }
            CHECK(memcmp(up.grid[s].mm, down.grid[s].mm, sizeof(up.grid[s].mm)) == 0);
        }
        dl_scene_t a;
        dl_scene_t b;
        dl_ranging_reduce(&up, 900, 250, false, &a);
        dl_ranging_reduce(&down, 900, 250, false, &b);
        CHECK(a.faces > 0 && memcmp(&a, &b, sizeof(a)) == 0);
        CHECK(dl_learn_poll(&up, 1000, 10) && dl_learn_poll(&down, 1000, 10));
        for (int s = 0; s < 7; s++) {
            CHECK(memcmp(up.mount[s].mask, down.mount[s].mask, 8) == 0);
        }
    }
}

/* Independent version of ArduPilot's binning, in double precision. */
static void ref_face(vec_t p, int *layer, int *sector, double *margin_deg)
{
    double yaw = atan2(p.y, p.x) * 180.0 / PI;
    if (yaw < 0) {
        yaw += 360.0;
    }
    double pitch = atan2(-p.z, sqrt(p.x * p.x + p.y * p.y)) * 180.0 / PI;
    *sector = (int)floor(fmod(yaw + 22.5, 360.0) / 45.0);
    pitch = pitch < -75.0 ? -75.0 : (pitch > 74.9 ? 74.9 : pitch);
    *layer = (int)floor((pitch + 75.0) / 30.0);
    const double y = fmod(yaw + 22.5, 45.0);
    const double q = fmod(pitch + 75.0, 30.0);
    const double my = y < 45.0 - y ? y : 45.0 - y;
    const double mq = q < 30.0 - q ? q : 30.0 - q;
    *margin_deg = my < mq ? my : mq;
}

static void test_faces(void)
{
    const struct {
        double yaw, pitch;
        int sector, layer;
    } cases[] = {
        {0, 0, 0, 2},       {22.4, 0, 0, 2},   {22.6, 0, 1, 2},    {90, 0, 2, 2},
        {180, 0, 4, 2},     {-90, 0, 6, 2},    {337.4, 0, 7, 2},   {337.6, 0, 0, 2},
        {359.9, 0, 0, 2},   {0, 14.9, 0, 2},   {0, 15.1, 0, 3},    {0, 44.9, 0, 3},
        {0, 45.1, 0, 4},    {0, 89, 0, 4},     {0, -14.9, 0, 2},   {0, -15.1, 0, 1},
        {0, -44.9, 0, 1},   {0, -45.1, 0, 0},  {0, -89, 0, 0},     {270, 30, 6, 3},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        const double y = DEG(cases[i].yaw);
        const double p = DEG(cases[i].pitch);
        const dl_vec3_t v = {(float)(2 * cos(p) * cos(y)), (float)(2 * cos(p) * sin(y)),
                             (float)(-2 * sin(p))};
        uint8_t layer;
        uint8_t sector;
        CHECK_NEAR(dl_face_of(v, &layer, &sector), 2.0, 1e-5);
        CHECK(layer == cases[i].layer && sector == cases[i].sector);
    }
    for (int i = 0; i < 200000; i++) {
        const vec_t p = {(rnd_below(8001) - 4000.0) / 1000.0, (rnd_below(8001) - 4000.0) / 1000.0,
                         (rnd_below(8001) - 4000.0) / 1000.0};
        const dl_vec3_t v = {(float)p.x, (float)p.y, (float)p.z};
        int layer;
        int sector;
        double margin;
        uint8_t got_layer;
        uint8_t got_sector;
        ref_face(p, &layer, &sector, &margin);
        const float d = dl_face_of(v, &got_layer, &got_sector);
        CHECK(got_layer < DL_LAYERS && got_sector < DL_SECTORS);
        CHECK_NEAR(d, sqrt(dot(p, p)), 1e-4);
        if (margin > 0.001) {
            CHECK(got_layer == layer && got_sector == sector);
        }
    }
}

/* A flat wall at any bearing and distance, seen by the whole ring. */
static void test_flat_wall(void)
{
    const uint8_t airframe[2] = {DL_AIRFRAME_S, DL_AIRFRAME_L};
    for (int a = 0; a < 2; a++) {
        for (int bearing = 0; bearing < 360; bearing += 5) {
            for (double d = 0.5; d < 3.3; d += 0.45) {
                load(airframe[a]);
                const vec_t n = {cos(DEG(bearing)), sin(DEG(bearing)), 0};
                int seen = 0;
                for (uint8_t s = 0; s < 6; s++) {
                    seen += see_plane(s, n, d);
                    dl_ranging_grid(&r, s, mm, st, nb, 1000);
                }
                CHECK(seen > 0);
                dl_scene_t scene;
                dl_ranging_reduce(&r, 1000, 250, false, &scene);
                /* the nearest point: right distance, right direction */
                CHECK(scene.faces > 0);
                CHECK(scene.nearest_m >= d - 0.002);
                CHECK(scene.nearest_m <= d * 1.08);
                double off = fabs(scene.nearest_deg - bearing);
                off = off > 180 ? 360 - off : off;
                CHECK(off < 17.0); /* between two sensors, near the corners of Dragon-L */
                /* the face that points at the wall has it, and every point of
                 * every face lies on the wall */
                uint8_t layer;
                uint8_t sector;
                const dl_vec3_t at = {(float)(n.x * d), (float)(n.y * d), 0};
                (void)dl_face_of(at, &layer, &sector);
                CHECK(layer == 2 && scene.face_m[2][sector] > 0);
                CHECK(scene.face_m[2][sector] >= d - 0.002 && scene.face_m[2][sector] <= d * 1.08);
                unsigned faces = 0;
                for (int i = 0; i < DL_LAYERS; i++) {
                    for (int k = 0; k < DL_SECTORS; k++) {
                        if (scene.face_m[i][k] == 0) {
                            continue;
                        }
                        faces++;
                        const dl_vec3_t p = scene.face[i][k];
                        const vec_t q = {p.x, p.y, p.z};
                        CHECK_NEAR(dot(n, q), d, 0.002);
                        CHECK_NEAR(sqrt(dot(q, q)), scene.face_m[i][k], 1e-4);
                        CHECK(scene.face_m[i][k] <= r.reach_m);
                    }
                }
                CHECK(faces == scene.faces);
            }
        }
    }
}

/* A flat wall square in front of a sensor gives the same reading in all zones:
 * the driver reports distance along the line of sight, not along the ray. */
static void test_perpendicular_distance(void)
{
    load(DL_AIRFRAME_L);
    CHECK(see_plane(0, (vec_t){1, 0, 0}, 1.0 + mount_pos(&cfg.mount[0]).x) == 64);
    for (int z = 0; z < 64; z++) {
        CHECK(mm[z] == 1000);
    }
}

static void test_up(void)
{
    for (double h = 0.4; h < 3.4; h += 0.3) {
        load(DL_AIRFRAME_S);
        CHECK(see_plane(6, (vec_t){0, 0, -1}, h) == 64); /* ceiling h above the centre */
        dl_ranging_grid(&r, 6, mm, st, nb, 5);
        dl_scene_t scene;
        dl_ranging_reduce(&r, 5, 250, false, &scene);
        CHECK_NEAR(scene.up_m, h, 0.001);
        CHECK(scene.faces == 0 && scene.nearest_m == 0); /* a ceiling is not a wall */
    }
    /* asked to, the same sensor also fills faces */
    load(DL_AIRFRAME_S);
    cfg.mount[6].flags |= DL_MOUNT_FACES;
    dl_ranging_init(&r, cfg.mount, cfg.min_mm, cfg.max_mm);
    (void)see_plane(6, (vec_t){0, 0, -1}, 1.5);
    dl_ranging_grid(&r, 6, mm, st, nb, 5);
    dl_scene_t scene;
    dl_ranging_reduce(&r, 5, 250, false, &scene);
    CHECK_NEAR(scene.up_m, 1.5, 0.001);
    CHECK(scene.faces == 8 && scene.face_m[4][0] > 0);
}

static void test_filtering(void)
{
    load(DL_AIRFRAME_S);
    clear_grid();
    for (int z = 0; z < 64; z++) {
        mm[z] = 1000;
        nb[z] = 1;
        st[z] = (uint8_t)z; /* zone n has target status n */
    }
    mm[5] = 1234;
    dl_ranging_grid(&r, 0, mm, st, nb, 0);
    for (int z = 0; z < 64; z++) {
        const uint16_t want = z == 5 ? 1234 : (z == 6 || z == 9) ? 1000 : DL_MM_INVALID;
        CHECK(r.grid[0].mm[z] == want);
    }
    memset(st, 5, sizeof(st));
    st[0] = 255;    /* no target */
    nb[1] = 0;      /* no target either */
    mm[2] = 0;      /* nonsense */
    mm[3] = -20;    /* nonsense */
    mm[4] = 99;     /* below the lower limit */
    mm[5] = 100;
    mm[6] = 3500;
    mm[7] = 3501;   /* beyond the upper limit */
    cfg.mount[0].mask[1] = 0x81; /* zones 8 and 15 */
    dl_ranging_init(&r, cfg.mount, 100, 3500);
    dl_ranging_grid(&r, 0, mm, st, nb, 0);
    const uint16_t want[16] = {DL_MM_NO_TARGET, DL_MM_NO_TARGET, DL_MM_INVALID, DL_MM_INVALID,
                               DL_MM_INVALID, 100, 3500, DL_MM_NO_TARGET,
                               DL_MM_MASKED, 1000, 1000, 1000, 1000, 1000, 1000, DL_MM_MASKED};
    for (int z = 0; z < 16; z++) {
        CHECK(r.grid[0].mm[z] == want[z]);
    }
}

static void test_mask_removes_zones(void)
{
    load(DL_AIRFRAME_S);
    const vec_t front = {1, 0, 0};
    (void)see_plane(0, front, 2.0);
    mm[0] = 150; /* a propeller in the corner of the view */
    dl_ranging_grid(&r, 0, mm, st, nb, 0);
    dl_scene_t scene;
    dl_ranging_reduce(&r, 0, 250, false, &scene);
    CHECK(scene.nearest_m < 0.35);

    cfg.mount[0].mask[0] = 0x01;
    dl_ranging_init(&r, cfg.mount, cfg.min_mm, cfg.max_mm);
    dl_ranging_grid(&r, 0, mm, st, nb, 0);
    dl_ranging_reduce(&r, 0, 250, false, &scene);
    CHECK_NEAR(scene.nearest_m, 2.0, 0.02);

    memset(cfg.mount[0].mask, 0xFF, 8);
    dl_ranging_init(&r, cfg.mount, cfg.min_mm, cfg.max_mm);
    dl_ranging_grid(&r, 0, mm, st, nb, 0);
    dl_ranging_reduce(&r, 0, 250, false, &scene);
    CHECK(scene.faces == 0 && scene.nearest_m == 0);
}

/* On its legs, 10 cm above the ground, the ring sees the ground all around. */
static void test_standing_on_the_ground(void)
{
    const uint8_t airframe[2] = {DL_AIRFRAME_S, DL_AIRFRAME_L};
    for (int a = 0; a < 2; a++) {
        dl_scene_t scene;
        load(airframe[a]);
        for (uint8_t s = 0; s < 6; s++) {
            /* half of a level picture is below the horizon; of one that stands on its corner
             * it is 28 zones, 8 more are exactly level and see nothing either */
            const int below = cfg.mount[s].roll_cdeg == 0 ? 32 : 28;
            CHECK(see_plane(s, (vec_t){0, 0, 1}, 0.10) == below);
            dl_ranging_grid(&r, s, mm, st, nb, 0);
        }
        dl_ranging_reduce(&r, 0, 250, false, &scene);
        CHECK(scene.nearest_m < 0.4);
        /* ArduPilot's arming check looks at the layers from "horizontal" upwards */
        float middle = 99;
        for (int k = 0; k < DL_SECTORS; k++) {
            CHECK(scene.face_m[2][k] > 0);
            middle = scene.face_m[2][k] < middle ? scene.face_m[2][k] : middle;
        }
        CHECK(middle < 0.65);
        dl_ranging_reduce(&r, 0, 250, true, &scene);
        CHECK(scene.faces == 0 && scene.nearest_m == 0);

        /* someone standing close is still noticed */
        (void)see_plane(0, (vec_t){1, 0, 0}, 0.45);
        dl_ranging_grid(&r, 0, mm, st, nb, 0);
        dl_ranging_reduce(&r, 0, 250, true, &scene);
        CHECK_NEAR(scene.nearest_m, 0.45, 0.02);
        for (int k = 0; k < DL_SECTORS; k++) {
            CHECK(scene.face_m[0][k] == 0 && scene.face_m[1][k] == 0); /* nothing from below */
        }
    }
}

/* In low flight the nearest point ahead can be the ground. ArduPilot throws that
 * one away, so the wall behind it has to be reported as well. */
static void test_wall_behind_the_ground(void)
{
    for (int bearing = 0; bearing < 720; bearing += 45) { /* once round Dragon-S, once round Dragon-L */
        for (double height = 0.15; height < 0.31; height += 0.05) {
            load(bearing < 360 ? DL_AIRFRAME_S : DL_AIRFRAME_L);
            const vec_t wall = {cos(DEG(bearing)), sin(DEG(bearing)), 0};
            for (uint8_t s = 0; s < 6; s++) {
                (void)see_plane(s, wall, 1.8);
                int16_t to_wall[64];
                memcpy(to_wall, mm, sizeof(mm));
                (void)see_plane(s, (vec_t){0, 0, 1}, height);
                for (int z = 0; z < 64; z++) {
                    if (to_wall[z] > 0 && (mm[z] == 0 || to_wall[z] < mm[z])) {
                        mm[z] = to_wall[z];
                        st[z] = 5;
                        nb[z] = 1;
                    }
                }
                dl_ranging_grid(&r, s, mm, st, nb, 0);
            }
            dl_scene_t scene;
            dl_ranging_reduce(&r, 0, 250, false, &scene);
            const int k = bearing / 45 % 8;
            CHECK(scene.face[DL_MIDDLE_LAYER][k].z > 0.1 && scene.face_m[DL_MIDDLE_LAYER][k] < 1.75);
            CHECK_NEAR(scene.level_m[k], 1.8, 0.03);
            CHECK(scene.level[k].z <= 0);
            CHECK(scene.level_m[(k + 4) % 8] == 0); /* only ground on the other side */
        }
    }
}

static void test_age_and_presence(void)
{
    load(DL_AIRFRAME_S);
    CHECK(dl_ranging_alive(&r, 0, 1000) == 0); /* nothing has arrived yet */
    (void)see_plane(0, (vec_t){1, 0, 0}, 1.0);
    dl_ranging_grid(&r, 0, mm, st, nb, 0xFFFFFF00u); /* just before the clock wraps */
    dl_scene_t scene;
    dl_ranging_reduce(&r, 0xFFFFFF00u + 250u, 250, false, &scene);
    CHECK(scene.faces > 0);
    dl_ranging_reduce(&r, 0xFFFFFF00u + 251u, 250, false, &scene);
    CHECK(scene.faces == 0);
    CHECK(dl_ranging_alive(&r, 100, 500) == 0x01);
    dl_ranging_forget(&r, 0);
    CHECK(dl_ranging_alive(&r, 100, 500) == 0);
    dl_ranging_grid(&r, 7, mm, st, nb, 100); /* not fitted: ignored */
    dl_ranging_grid(&r, 8, mm, st, nb, 100); /* does not exist: ignored */
    CHECK(dl_ranging_alive(&r, 100, 500) == 0);
}

static void feed_learning(uint32_t *now, int frames, int near_every, int zones)
{
    for (int i = 0; i < frames; i++) {
        *now += 100;
        for (uint8_t s = 0; s < 7; s++) {
            clear_grid();
            if (s == 3) {
                for (int z = 0; z < zones; z++) {
                    nb[z] = 1;
                    st[z] = 5;
                    mm[z] = i % near_every == 0 ? 60 : 2500; /* nearer than min_mm */
                }
                nb[63] = 1;
                st[63] = 5;
                mm[63] = i % 10 == 0 ? 200 : 2500; /* now and then only */
            }
            dl_ranging_grid(&r, s, mm, st, nb, *now);
        }
        CHECK(!dl_learn_poll(&r, *now, 10) || i == frames - 1);
    }
}

static void test_learning(void)
{
    uint32_t now = 0xFFFFF000u; /* also across the clock's wrap */
    load(DL_AIRFRAME_S);
    cfg.mount[3].mask[7] = 0x01; /* an old mask that is no longer needed */
    dl_ranging_init(&r, cfg.mount, cfg.min_mm, cfg.max_mm);

    dl_learn_start(&r, now, 5, 0);
    CHECK(r.learn.state == DL_LEARN_RUNNING);
    feed_learning(&now, 49, 1, 10);
    CHECK(dl_learn_percent(&r, now) == 98);
    now += 100;
    CHECK(dl_learn_poll(&r, now, 10));
    CHECK(r.learn.state == DL_LEARN_DONE && dl_learn_percent(&r, now) == 100);
    CHECK(r.mount[3].mask[0] == 0xFF && r.mount[3].mask[1] == 0x03); /* zones 0..9 */
    CHECK(r.mount[3].mask[7] == 0);  /* old mask gone, zone 63 (10 %) not masked */
    CHECK(r.mount[1].mask[0] == 0);
    CHECK(!dl_learn_poll(&r, now + 1000, 10)); /* reports success only once */

    /* near in one reading out of four: still the drone (a turning propeller) */
    load(DL_AIRFRAME_S);
    dl_learn_start(&r, now, 5, 0);
    feed_learning(&now, 49, 4, 3);
    now += 100;
    CHECK(dl_learn_poll(&r, now, 10) && r.mount[3].mask[0] == 0x07);

    /* something big in the way: refuse and keep the masks */
    load(DL_AIRFRAME_S);
    r.mount[1].mask[3] = 0x55;
    dl_learn_start(&r, now, 5, 0);
    feed_learning(&now, 49, 1, 41);
    now += 100;
    CHECK(!dl_learn_poll(&r, now, 10) && r.learn.state == DL_LEARN_NOT_CLEAR);
    CHECK(r.mount[1].mask[3] == 0x55 && r.mount[3].mask[0] == 0);

    /* a sensor that delivers too little */
    load(DL_AIRFRAME_S);
    dl_learn_start(&r, now, 5, 0);
    feed_learning(&now, 20, 1, 10);
    now += 3000;
    CHECK(!dl_learn_poll(&r, now, 10) && r.learn.state == DL_LEARN_NO_DATA);

    load(DL_AIRFRAME_S);
    dl_learn_start(&r, now, 0, 0);
    CHECK(r.learn.duration_ms == 10000 && r.learn.near_mm == 400);
    dl_learn_cancel(&r);
    CHECK(r.learn.state == DL_LEARN_CANCELLED && !dl_learn_poll(&r, now + 20000, 10));
}

/* Random grids: results always make sense, whatever the sensors say. */
static void test_random_grids(void)
{
    for (uint32_t seed = 1; seed <= 2000; seed++) {
        rnd_seed(seed);
        load(rnd_below(2) ? DL_AIRFRAME_S : DL_AIRFRAME_L);
        for (uint8_t s = 0; s < 8; s++) {
            for (int z = 0; z < 64; z++) {
                mm[z] = (int16_t)rnd();
                st[z] = (uint8_t)rnd_below(12);
                nb[z] = (uint8_t)rnd_below(3);
            }
            dl_ranging_grid(&r, s, mm, st, nb, 0);
        }
        dl_scene_t scene;
        dl_ranging_reduce(&r, 0, 250, false, &scene);
        for (int i = 0; i < DL_LAYERS; i++) {
            for (int k = 0; k < DL_SECTORS; k++) {
                const float d = scene.face_m[i][k];
                CHECK(d >= 0 && d <= r.reach_m + 0.001f);
                if (d > 0) {
                    uint8_t layer;
                    uint8_t sector;
                    CHECK_NEAR(dl_face_of(scene.face[i][k], &layer, &sector), d, 1e-5);
                    CHECK(layer == i && sector == k);
                    CHECK(d >= scene.nearest_m);
                }
            }
        }
        /* the second point of the middle layer, found the slow way */
        float level[DL_SECTORS] = {0};
        for (uint8_t s = 0; s < 6; s++) {
            const dl_sensor_mount_t *m = &r.mount[s];
            for (uint8_t z = 0; z < 64; z++) {
                if (r.grid[s].mm[z] >= DL_MM_MASKED) {
                    continue;
                }
                const float d = r.grid[s].mm[z] * 0.001f;
                const dl_vec3_t ray = dl_zone_ray(m, z);
                const dl_vec3_t p = {m->x_mm * 0.001f + d * ray.x, m->y_mm * 0.001f + d * ray.y,
                                     m->z_mm * 0.001f + d * ray.z};
                uint8_t layer;
                uint8_t k;
                const float dist = dl_face_of(p, &layer, &k);
                if (layer == 2 && p.z <= 0 && (level[k] == 0 || dist < level[k])) {
                    level[k] = dist;
                }
            }
        }
        for (int k = 0; k < DL_SECTORS; k++) {
            const bool hidden = scene.face_m[2][k] > 0 && scene.face[2][k].z > 0;
            CHECK_NEAR(scene.level_m[k], hidden ? level[k] : 0, 1e-5);
        }
    }
}

int main(void)
{
    test_zone_directions();
    test_turned();
    test_faces();
    test_flat_wall();
    test_perpendicular_distance();
    test_up();
    test_filtering();
    test_mask_removes_zones();
    test_standing_on_the_ground();
    test_wall_behind_the_ground();
    test_age_and_presence();
    test_learning();
    test_random_grids();
    return test_result("test_ranging");
}
