/* Scanning LiDAR: packets, angles, mounting, noise filter, bins. */
#include "dl_lidar.h"
#include "lidar_sim.h"

static dl_lidar_t L;
static sim_lidar_t S;
static uint32_t now;

static dl_lidar_setup_t defaults(uint8_t type)
{
    dl_lidar_setup_t s;
    memset(&s, 0, sizeof(s));
    s.type = type;
    dl_lidar_fill_defaults(&s, type, 200);
    return s;
}

static void start(const sim_lidar_t *sim, const dl_lidar_setup_t *setup)
{
    memset(&L, 0, sizeof(L));
    dl_lidar_init(&L, setup);
    S = *sim;
    S.x_m = setup->x_mm * 0.001;
    S.y_m = setup->y_mm * 0.001;
    S.yaw_deg = setup->yaw_cdeg * 0.01;
    S.inverted = (setup->flags & DL_LIDAR_INVERTED) != 0;
    S.angle = 100;
    now = 5000;
}

/* Lets the LiDAR run until the next turn is complete. */
static void turn(const sim_thing_t *things, int n)
{
    uint8_t p[47];
    for (int i = 0; i < 100000; i++) {
        sim_packet(&S, things, n, p);
        if (dl_lidar_feed(&L, p, sizeof(p), 5000u + (uint32_t)S.time_ms)) {
            now = 5000u + (uint32_t)S.time_ms;
            return;
        }
    }
    CHECK(!"a turn was completed");
}

static unsigned filled(void)
{
    unsigned n = 0;
    for (unsigned i = 0; i < DL_LIDAR_CELLS; i++) {
        n += L.turn.mm[i] != 0;
    }
    return n;
}

static double wrap180(double deg)
{
    return deg - 360 * floor((deg + 180) / 360);
}

/* ---- packets ---------------------------------------------------------------- */

static void test_manual_example(void)
{
    /* printed in section 3.3 of both development manuals */
    static const uint8_t p[47] = {
        0x54, 0x2C, 0x68, 0x08, 0xAB, 0x7E, 0xE0, 0x00, 0xE4, 0xDC, 0x00, 0xE2, 0xD9, 0x00, 0xE5, 0xD5,
        0x00, 0xE3, 0xD3, 0x00, 0xE4, 0xD0, 0x00, 0xE9, 0xCD, 0x00, 0xE4, 0xCA, 0x00, 0xE2, 0xC7, 0x00,
        0xE9, 0xC5, 0x00, 0xE5, 0xC2, 0x00, 0xE5, 0xC0, 0x00, 0xE5, 0xBE, 0x82, 0x3A, 0x1A, 0x50};
    static const uint16_t mm[12] = {224, 220, 217, 213, 211, 208, 205, 202, 199, 197, 194, 192};
    CHECK(dl_lidar_crc(p, 46) == 0x50 && sim_crc(p, 46) == 0x50);
    dl_lidar_setup_t s = defaults(DL_LIDAR_LD19);
    s.min_mm = 20;
    start(&S, &s);
    CHECK(!dl_lidar_feed(&L, p, sizeof(p), 0));
    CHECK(L.packets == 1 && L.errors == 0 && L.speed == 2152 && dl_lidar_turns(&L) == 597);
    /* 324.27 to 334.70 degrees from the front, 144.27 to 154.70 from the tail */
    CHECK(L.group_len == 12 && L.group[0].at == 14427 && L.group[11].at == 15470);
    for (int i = 0; i < 12; i++) {
        CHECK(L.group[i].mm == mm[i]);
        CHECK_NEAR(L.group[i].at, 14427 + 1043 * i / 11.0, 1.0);
    }
    CHECK(L.group_light == 0xE4 + 0xE2 + 0xE5 + 0xE3 + 0xE4 + 0xE9 + 0xE4 + 0xE2 + 0xE9 + 0xE5 + 0xE5 + 0xE5);
}

static void test_checksum(void)
{
    rnd_seed(1);
    for (int k = 0; k < 20000; k++) {
        uint8_t b[64];
        const int n = (int)rnd_below(65);
        for (int i = 0; i < n; i++) {
            b[i] = (uint8_t)rnd();
        }
        CHECK(dl_lidar_crc(b, (size_t)n) == sim_crc(b, n));
    }
}

/* Any splitting, junk between packets, damaged packets: every intact packet is
 * used and almost nothing else. The checksum has only 8 bits, so one false
 * packet in 256 candidates must be expected. */
static void test_parser(void)
{
    const sim_thing_t wall = {3, -20, 3, 20, 0, 200};
    unsigned long intact = 0;
    unsigned long found = 0;
    unsigned long damaged = 0;
    for (uint32_t seed = 1; seed <= 300; seed++) {
        rnd_seed(seed);
        const sim_lidar_t dev = seed % 2 ? sim_stl27l() : sim_ld19();
        const dl_lidar_setup_t setup = defaults(seed % 2 ? DL_LIDAR_STL27L : DL_LIDAR_LD19);
        start(&dev, &setup);
        static uint8_t bytes[200 * 80];
        size_t total = 0;
        unsigned good = 0;
        for (int i = 0; i < 200; i++) {
            uint8_t *p = bytes + total;
            sim_packet(&S, &wall, 1, p);
            total += 47;
            const uint32_t what = rnd_below(10);
            if (what == 0) { /* a wrong bit */
                p[rnd_below(47)] ^= (uint8_t)(1u << rnd_below(8));
                damaged++;
            } else if (what == 1) { /* bytes missing at the end */
                total -= 1 + rnd_below(46);
                damaged++;
            } else {
                good++;
            }
            if (rnd_below(5) == 0) { /* junk, with many false starts */
                const uint32_t n = 1 + rnd_below(30);
                for (uint32_t k = 0; k < n; k++) {
                    const uint32_t r = rnd_below(4);
                    bytes[total++] = r == 0 ? 0x54 : r == 1 ? 0x2C : (uint8_t)rnd();
                }
            }
        }
        for (size_t at = 0; at < total;) {
            size_t n = 1 + rnd_below(120);
            n = n > total - at ? total - at : n;
            (void)dl_lidar_feed(&L, bytes + at, n, now);
            at += n;
        }
        intact += good;
        found += L.packets;
        CHECK(L.errors > 0 && L.len < 47);
    }
    CHECK(damaged > 5000);
    CHECK_NEAR((double)found / (double)intact, 1.0, 0.005);
    printf("parser: %lu of %lu intact packets used, %lu damaged ones in between\n", found, intact, damaged);

    /* undisturbed: every single one, no errors */
    const sim_lidar_t dev = sim_stl27l();
    const dl_lidar_setup_t setup = defaults(DL_LIDAR_STL27L);
    start(&dev, &setup);
    for (int i = 0; i < 10; i++) {
        turn(&wall, 1);
    }
    CHECK(L.errors == 0 && L.turn.sequence == 10 && L.turn.missing_cdeg == 0);
    CHECK(L.turn.duration_ms >= 99 && L.turn.duration_ms <= 101 && dl_lidar_turns(&L) == 1000);
    /* a packet with a right checksum but impossible angles */
    uint8_t p[47];
    sim_packet(&S, &wall, 1, p);
    sim_put16(p + 42, ((unsigned)(p[4] | p[5] << 8) + 2100u) % 36000u);
    p[46] = sim_crc(p, 46);
    const uint32_t before = L.packets;
    (void)dl_lidar_feed(&L, p, sizeof(p), now);
    CHECK(L.packets == before && L.errors == 1);
}

static void test_random_bytes(void)
{
    for (uint32_t seed = 1; seed <= 200; seed++) {
        rnd_seed(seed);
        dl_lidar_setup_t s = defaults(DL_LIDAR_AUTO);
        s.x_mm = (int16_t)((int)rnd_below(2001) - 1000);
        s.y_mm = (int16_t)((int)rnd_below(2001) - 1000);
        s.yaw_cdeg = (int16_t)((int)rnd_below(36001) - 18000);
        s.flags = (uint8_t)rnd_below(2);
        s.min_points = (uint8_t)(1 + rnd_below(15));
        start(&S, &s);
        for (int i = 0; i < 400; i++) {
            uint8_t p[47];
            for (int k = 0; k < 47; k++) {
                p[k] = (uint8_t)rnd();
            }
            p[0] = 0x54;
            p[1] = 0x2C;
            if (rnd_below(4)) { /* possible values */
                sim_put16(p + 2, rnd_below(7201));
                sim_put16(p + 42, ((unsigned)(p[4] | p[5] << 8) + rnd_below(2001)) % 36000u);
            }
            p[46] = sim_crc(p, 46);
            (void)dl_lidar_feed(&L, p, sizeof(p), (uint32_t)i * 7u);
            CHECK(L.group_len <= DL_LIDAR_SURE && L.last_at < 36000 && L.seen_now < 3);
        }
        dl_scan_t scan;
        CHECK(dl_lidar_scan(&L, 2, &scan) == 192 && dl_lidar_scan(&L, 3, &scan) == 132);
    }
}

/* ---- geometry ------------------------------------------------------------------ */

/* A post in a known direction must appear there, however the LiDAR is mounted. */
static void test_directions(void)
{
    const struct {
        int16_t x, y, yaw;
        uint8_t flags;
    } mounts[] = {{0, 0, 0, 0},          {0, 0, 9000, 0},   {0, 0, -13000, 0},
                  {0, 0, 0, 1},          {0, 0, 4500, 1},   {60, 0, 0, 0},
                  {-80, 40, 18000, 0},   {-80, 40, -7000, 1}, {0, 0, -18000, 1}};
    for (size_t m = 0; m < sizeof(mounts) / sizeof(mounts[0]); m++) {
        for (int bearing = 0; bearing < 360; bearing += 9) {
            for (int type = DL_LIDAR_STL27L; type <= DL_LIDAR_LD19; type++) {
                dl_lidar_setup_t s = defaults((uint8_t)type);
                s.x_mm = mounts[m].x;
                s.y_mm = mounts[m].y;
                s.z_mm = -70;
                s.yaw_cdeg = mounts[m].yaw;
                s.flags = mounts[m].flags;
                sim_lidar_t dev = type == DL_LIDAR_LD19 ? sim_ld19() : sim_stl27l();
                dev.sigma_m = 0;
                rnd_seed((uint32_t)bearing);
                start(&dev, &s);
                const double b = bearing * SIM_PI / 180;
                const sim_thing_t post = {4 * cos(b), 4 * sin(b), 0, 0, 0.25, 240};
                turn(&post, 1);
                turn(&post, 1);
                const int sector = ((bearing * 2 + 45) / 90) % 8;
                dl_vec3_t p = {0, 0, 0};
                const float d = dl_lidar_nearest(&L, (uint8_t)sector, &p);
                /* the near side of the post */
                CHECK_NEAR(d, sqrt(3.75 * 3.75 + 0.07 * 0.07), 0.012);
                CHECK_NEAR(wrap180(atan2(p.y, p.x) * 180 / SIM_PI - bearing), 0, 1.1);
                CHECK_NEAR(p.z, -0.07, 1e-6);
                /* the picture's nearest bin looks at it */
                dl_scan_t scan;
                (void)dl_lidar_scan(&L, 2, &scan);
                int best = -1;
                for (int i = 0; i < scan.count; i++) {
                    if (scan.bin[i] != 0 && (best < 0 || scan.bin[i] < scan.bin[best])) {
                        best = i;
                    }
                }
                CHECK(best >= 0 && fabs(wrap180(best * 2 - bearing)) <= 3.0);
                CHECK(scan.bin[(bearing / 2) % 180] == 74 || scan.bin[(bearing / 2) % 180] == 75);
                CHECK(((scan.flags & DL_SCAN_COUNTERCLOCKWISE) != 0) == S.inverted);
                /* and nothing is where nothing is */
                CHECK(filled() <= 18);
                CHECK(L.turn.noise == 0);
            }
        }
    }
}

/* Nearest exact distance in a bin, and the nearest that a LiDAR with points
 * `step` degrees apart finds if they fall as badly as possible. */
static void bin_truth(const sim_thing_t *things, int n, double middle, double width, double step,
                      double *exact, double *found)
{
    uint8_t light;
    *exact = 1e9;
    *found = 0;
    for (int phase = 0; phase < 10; phase++) {
        double nearest = 1e9;
        for (double a = -width / 2 + phase * step / 10; a < width / 2; a += step) {
            nearest = fmin(nearest, sim_ray(&S, things, n, middle + a, &light));
        }
        *exact = fmin(*exact, nearest);
        *found = fmax(*found, nearest);
    }
}

/* Every bin of a square room against the exact distance. */
static void test_bins(void)
{
    const sim_thing_t room[] = {{6, -4, 6, 4, 0, 230}, {6, 4, -6, 4, 0, 230}, {-6, 4, -6, -4, 0, 230}, {-6, -4, 6, -4, 0, 230}};
    for (int type = DL_LIDAR_STL27L; type <= DL_LIDAR_LD19; type++) {
        const dl_lidar_setup_t s = defaults((uint8_t)type);
        sim_lidar_t dev = type == DL_LIDAR_LD19 ? sim_ld19() : sim_stl27l();
        dev.sigma_m = 0;
        start(&dev, &s);
        turn(room, 4);
        for (uint8_t width = 2; width <= 3; width++) {
            dl_scan_t scan;
            CHECK(dl_lidar_scan(&L, width, &scan) == 12u + 360u / width);
            CHECK(scan.version == DL_PROTOCOL_VERSION && scan.bin_deg == width && scan.count == 360 / width);
            CHECK(scan.sequence == 1 && scan.time_ms == now && scan.turn_ms >= 97 && scan.flags == 0);
            for (int i = 0; i < scan.count; i++) {
                double exact;
                double found;
                bin_truth(room, 4, i * width, width, 3600 / dev.points_per_s, &exact, &found);
                const double got = scan.bin[i] * 0.05; /* rounded down */
                CHECK(got > exact - 0.055 && got <= found + 0.005);
            }
        }
    }
    /* ends of the scale */
    const dl_lidar_setup_t s = defaults(DL_LIDAR_STL27L);
    const sim_lidar_t dev = sim_stl27l();
    start(&dev, &s);
    const sim_thing_t far[] = {{12.7, -3, 12.7, 3, 0, 200}, {-20, -5, -20, 5, 0, 200}, {-0.5, 0.23, 0.5, 0.23, 0, 200}};
    turn(far, 3);
    dl_scan_t scan;
    (void)dl_lidar_scan(&L, 2, &scan);
    CHECK(scan.bin[0] >= 252 && scan.bin[0] <= 254); /* 12.7 m */
    CHECK(scan.bin[90] == 255);                       /* 20 m */
    CHECK(scan.bin[45] == 4);                         /* 0.23 m */
    /* the near wall reaches from 25 to 155 degrees, the far one ahead to 13 */
    CHECK(scan.bin[10] == 0 && scan.bin[135] == 0 && scan.bin[60] == 5);
}

/* Things nearer than min_mm are the drone, things beyond max_mm do not count. */
static void test_limits(void)
{
    dl_lidar_setup_t s = defaults(DL_LIDAR_STL27L);
    s.min_mm = 300;
    s.max_mm = 5000;
    sim_lidar_t dev = sim_stl27l();
    dev.sigma_m = 0;
    start(&dev, &s);
    const sim_thing_t things[] = {{0.29, -0.05, 0.29, 0.05, 0, 250}, {-0.2, 0.31, 0.2, 0.31, 0, 250},
                                  {-4.99, -1, -4.99, 1, 0, 250},     {-3, -5.02, 3, -5.02, 0, 250}};
    turn(things, 4);
    dl_vec3_t p;
    CHECK(dl_lidar_nearest(&L, 0, &p) == 0.0f);
    CHECK_NEAR(dl_lidar_nearest(&L, 2, &p), 0.31, 0.002);
    CHECK_NEAR(dl_lidar_nearest(&L, 4, &p), 4.99, 0.002);
    CHECK(dl_lidar_nearest(&L, 6, &p) == 0.0f);
    CHECK_NEAR(dl_lidar_reach(&L), 5.0, 1e-5);
}

/* ---- the filter's rules ------------------------------------------------------------ */

/* One post of a given width in points, brightness and distance; returns in which
 * turn it was first reported, 0 = never within `turns`. */
static int first_seen(int type, int points, uint8_t light, double dist, int turns)
{
    const dl_lidar_setup_t s = defaults((uint8_t)type);
    sim_lidar_t dev = type == DL_LIDAR_LD19 ? sim_ld19() : sim_stl27l();
    dev.sigma_m = 0;
    start(&dev, &s);
    /* start on a multiple of the step, so that the number of points is exact */
    const double step = 360.0 * dev.turns_per_s / dev.points_per_s;
    S.angle = step * floor(100 / step);
    turn(NULL, 0);
    const double half = dist * tan((points / 2.0 - 0.01) * step * SIM_PI / 180);
    const double b = (60 * step + (points % 2 ? 0 : step / 2)) * SIM_PI / 180;
    const sim_thing_t w = {dist * cos(b) + half * sin(b), dist * sin(b) - half * cos(b),
                           dist * cos(b) - half * sin(b), dist * sin(b) + half * cos(b), 0, light};
    for (int i = 1; i <= turns; i++) {
        turn(&w, 1);
        CHECK(L.turn.used + L.turn.noise == points);
        if (L.turn.used > 0) {
            return i;
        }
    }
    return 0;
}

static void test_rules(void)
{
    const struct {
        int type, points;
        uint8_t light;
        double dist;
        int seen; /* 0 = never, 1 = at once, 2 = in the second turn */
    } cases[] = {
        {DL_LIDAR_LD19, 16, 1, 1, 1},    /* a surface, however dark */
        {DL_LIDAR_LD19, 15, 100, 1, 2},  /* not large and not bright: wants to be seen twice */
        {DL_LIDAR_LD19, 3, 16, 1.9, 2},
        {DL_LIDAR_LD19, 2, 219, 1.9, 0}, /* near and too small */
        {DL_LIDAR_LD19, 2, 220, 1.9, 1}, /* small but bright */
        {DL_LIDAR_LD19, 2, 16, 2.1, 2},
        {DL_LIDAR_LD19, 2, 15, 2.1, 0},  /* near and dark */
        {DL_LIDAR_LD19, 2, 15, 6, 2},    /* far and dark */
        {DL_LIDAR_LD19, 1, 219, 6, 0},
        {DL_LIDAR_LD19, 1, 220, 6, 1},
        {DL_LIDAR_STL27L, 16, 1, 1, 1},
        {DL_LIDAR_STL27L, 15, 29, 1, 2},
        {DL_LIDAR_STL27L, 4, 11, 1.9, 2},
        {DL_LIDAR_STL27L, 3, 29, 1.9, 0},
        {DL_LIDAR_STL27L, 3, 11, 2.1, 2},
        {DL_LIDAR_STL27L, 3, 10, 2.1, 0},
        {DL_LIDAR_STL27L, 3, 10, 15, 2},
        {DL_LIDAR_STL27L, 2, 29, 9, 0},
        {DL_LIDAR_STL27L, 1, 30, 9, 1},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        const int got = first_seen(cases[i].type, cases[i].points, cases[i].light, cases[i].dist, 5);
        CHECK(got == cases[i].seen);
        if (got != cases[i].seen) {
            printf("  case %zu: %d\n", i, got);
        }
    }
}

/* A trunk straight ahead lies across the place where one turn ends and the next
 * begins. It must be complete in every turn. */
static void test_across_the_nose(void)
{
    for (int type = DL_LIDAR_STL27L; type <= DL_LIDAR_LD19; type++) {
        for (int k = -6; k <= 6; k++) {
            const dl_lidar_setup_t s = defaults((uint8_t)type);
            sim_lidar_t dev = type == DL_LIDAR_LD19 ? sim_ld19() : sim_stl27l();
            rnd_seed((uint32_t)(k + 50));
            start(&dev, &s);
            const double b = k * 0.3 * SIM_PI / 180;
            const sim_thing_t trunk = {5 * cos(b), 5 * sin(b), 0, 0, 0.15, 25};
            turn(&trunk, 1);
            turn(&trunk, 1);
            const unsigned points = L.turn.used;
            for (int i = 0; i < 20; i++) {
                turn(&trunk, 1);
                dl_vec3_t p;
                CHECK_NEAR(dl_lidar_nearest(&L, 0, &p), 4.85, 0.06);
                CHECK(L.turn.noise == 0 && L.turn.used + 2u >= points && L.turn.used >= 3);
            }
        }
    }
}

/* The drone moves and turns: a small dim thing must still be seen, at the latest
 * in the second turn. */
static void test_moving(void)
{
    const struct {
        double speed, yaw_rate, side; /* m/s, deg/s, m to the right of the path */
    } cases[] = {{0, 0, 0}, {5, 0, 0}, {12, 0, 0}, {5, 60, 0}, {12, 0, 1}, {-1, 0, 0}, {3, -90, 0.5}};
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        for (int type = DL_LIDAR_STL27L; type <= DL_LIDAR_LD19; type++) {
            const dl_lidar_setup_t s = defaults((uint8_t)type);
            sim_lidar_t dev = type == DL_LIDAR_LD19 ? sim_ld19() : sim_stl27l();
            rnd_seed(7);
            start(&dev, &s);
            turn(NULL, 0);
            double ahead = 10;
            double yaw = 0;
            int seen = 0;
            int turns = 0;
            while (ahead > 4 && ahead < 11.5 && turns < 15) {
                /* the world as the drone sees it now */
                const double a = -yaw * SIM_PI / 180;
                const sim_thing_t trunk = {ahead * cos(a) - cases[c].side * sin(a),
                                           ahead * sin(a) + cases[c].side * cos(a), 0, 0, 0.3, 25};
                turn(&trunk, 1);
                turns++;
                seen += L.turn.used > 0;
                ahead -= cases[c].speed * 0.1;
                yaw += cases[c].yaw_rate * 0.1;
            }
            CHECK(turns >= 5 && seen >= turns - 1);
            if (seen < turns - 1) {
                printf("  case %zu, type %d: seen in %d of %d turns\n", c, type, seen, turns);
            }
        }
    }
}

/* ---- holes, silence, time ------------------------------------------------------------ */

static void test_missing_packets(void)
{
    const sim_thing_t wall = {3, -20, 3, 20, 0, 200};
    const dl_lidar_setup_t s = defaults(DL_LIDAR_STL27L);
    const sim_lidar_t dev = sim_stl27l();
    start(&dev, &s);
    turn(&wall, 1);
    CHECK(dl_lidar_alive(&L, now, 500) && !dl_lidar_alive(&L, now + 501, 500));
    /* lose a sixth of every turn, then more than a quarter */
    const struct {
        double from, to;
        bool alive;
    } holes[] = {{200, 260, true}, {200, 300, false}, {330, 25, true}, {300, 40, false}};
    for (size_t h = 0; h < 4; h++) {
        start(&dev, &s);
        uint8_t p[47];
        uint32_t t = 0;
        unsigned turns = 0;
        for (int i = 0; i < 180 * 12; i++) {
            const double a = S.angle;
            const bool lost = holes[h].from < holes[h].to ? a >= holes[h].from && a < holes[h].to
                                                          : a >= holes[h].from || a < holes[h].to;
            sim_packet(&S, &wall, 1, p);
            t = 5000u + (uint32_t)S.time_ms;
            if (!lost) {
                turns += dl_lidar_feed(&L, p, sizeof(p), t);
            }
        }
        const double width = holes[h].to - holes[h].from + (holes[h].from > holes[h].to ? 360 : 0);
        CHECK(turns >= 10 && L.errors == 0); /* every turn is still reported */
        CHECK_NEAR(L.turn.missing_cdeg, width * 100, 450);
        CHECK(dl_lidar_alive(&L, t, 500) == holes[h].alive);
        dl_scan_t scan;
        (void)dl_lidar_scan(&L, 2, &scan);
        CHECK(scan.flags & DL_SCAN_PARTIAL);
    }
}

static void test_nothing_there(void)
{
    const dl_lidar_setup_t s = defaults(DL_LIDAR_LD19);
    const sim_lidar_t dev = sim_ld19();
    start(&dev, &s);
    for (int i = 0; i < 5; i++) {
        turn(NULL, 0);
        dl_vec3_t p;
        CHECK(L.turn.used == 0 && L.turn.noise == 0 && filled() == 0);
        CHECK(dl_lidar_alive(&L, now, 500)); /* it works, it just sees nothing */
        for (uint8_t k = 0; k < 8; k++) {
            CHECK(dl_lidar_nearest(&L, k, &p) == 0.0f);
        }
    }
    /* a motor that stands still: packets, but no turns */
    S.turns_per_s = 0;
    uint8_t p[47];
    uint32_t t = 0;
    const uint16_t before = L.turn.sequence;
    for (int i = 0; i < 1000; i++) {
        sim_packet(&S, NULL, 0, p);
        t = 5000u + (uint32_t)S.time_ms;
        (void)dl_lidar_feed(&L, p, sizeof(p), t);
    }
    CHECK(L.turn.sequence == before && !dl_lidar_alive(&L, t, 500));
}

static void test_clock_wrap(void)
{
    const sim_thing_t wall = {3, -20, 3, 20, 0, 200};
    const dl_lidar_setup_t s = defaults(DL_LIDAR_STL27L);
    const sim_lidar_t dev = sim_stl27l();
    start(&dev, &s);
    uint8_t p[47];
    uint32_t t = 0;
    for (int i = 0; i < 1000; i++) {
        sim_packet(&S, &wall, 1, p);
        t = 0xFFFFFF00u + (uint32_t)S.time_ms;
        if (dl_lidar_feed(&L, p, sizeof(p), t)) {
            CHECK(L.turn.duration_ms >= 99 && L.turn.duration_ms <= 101);
        }
        CHECK(L.turn.sequence == 0 || dl_lidar_alive(&L, t, 500));
    }
    CHECK(t < 1000);
}

/* ---- noise ------------------------------------------------------------------------------ */

typedef struct noise {
    const char *name;
    double share, from, to;
    unsigned light; /* strongest false return */
} noise_t;

typedef struct result {
    double raw;      /* 2-degree bins with a false return per turn, unfiltered */
    double group;    /* the same after the filter without the second look (turns = 1) */
    double both;     /* with it */
    double blocked;  /* share of turns with at least one false bin */
} result_t;

static unsigned bins_filled(void)
{
    dl_scan_t scan;
    unsigned n = 0;
    (void)dl_lidar_scan(&L, 2, &scan);
    for (int i = 0; i < scan.count; i++) {
        n += scan.bin[i] != 0;
    }
    return n;
}

static double run_noise(int type, const noise_t *n, int mode, int turns, double *blocked)
{
    dl_lidar_setup_t s = defaults((uint8_t)type);
    if (mode == 0) { /* no filter: everything is bright enough */
        s.bright = 1;
    } else if (mode == 1) {
        s.turns = 1;
    }
    sim_lidar_t dev = type == DL_LIDAR_LD19 ? sim_ld19() : sim_stl27l();
    dev.ghosts = n->share;
    dev.ghost_min_m = n->from;
    dev.ghost_max_m = n->to;
    dev.ghost_light_max = n->light;
    rnd_seed(99);
    start(&dev, &s);
    turn(NULL, 0);
    turn(NULL, 0);
    unsigned long bins = 0;
    unsigned long hit = 0;
    for (int i = 0; i < turns; i++) {
        turn(NULL, 0);
        const unsigned b = bins_filled();
        bins += b;
        hit += b > 0;
    }
    if (blocked != NULL) {
        *blocked = (double)hit / turns;
    }
    return (double)bins / turns;
}

/* Share of turns in which a real thing is reported at the right place while false
 * returns are around, and how often it was still missing after two turns. */
static double run_detection(int type, const noise_t *n, const sim_thing_t *thing, double dist,
                            int trials)
{
    const dl_lidar_setup_t s = defaults((uint8_t)type);
    sim_lidar_t dev = type == DL_LIDAR_LD19 ? sim_ld19() : sim_stl27l();
    dev.turns_per_s = 10.03; /* so that small things are not always hit the same way */
    dev.ghosts = n->share;
    dev.ghost_min_m = n->from;
    dev.ghost_max_m = n->to;
    dev.ghost_light_max = n->light;
    rnd_seed(5);
    start(&dev, &s);
    turn(thing, 1);
    turn(thing, 1);
    int ok = 0;
    for (int i = 0; i < trials; i++) {
        turn(thing, 1);
        dl_scan_t scan;
        (void)dl_lidar_scan(&L, 2, &scan);
        bool seen = false;
        for (int b = -6; b <= 6; b++) {
            const double got = scan.bin[(b + 180) % 180] * 0.05;
            seen = seen || (got > dist - 0.15 && got < dist + 0.15);
        }
        ok += seen;
    }
    return (double)ok / trials;
}

static void test_noise(void)
{
    /* What sunlight really does is not in any document; these are guesses that go
     * from annoying to hopeless. Intensities stay below `bright`, as the maker's
     * thresholds suggest. */
    const noise_t ld19[] = {{"5 % of rays, 0.2-12 m", 0.05, 0.2, 12, 150},
                            {"20 % of rays, 0.2-12 m", 0.20, 0.2, 12, 150},
                            {"5 % of rays, 0.2-0.4 m", 0.05, 0.2, 0.4, 150},
                            {"20 % of rays, 0.2-2 m", 0.20, 0.2, 2, 150},
                            {"50 % of rays, 0.2-2 m", 0.50, 0.2, 2, 150}};
    const noise_t stl[] = {{"5 % of rays, 0.2-25 m", 0.05, 0.2, 25, 29},
                           {"20 % of rays, 0.2-25 m", 0.20, 0.2, 25, 29},
                           {"5 % of rays, 0.2-0.4 m", 0.05, 0.2, 0.4, 29},
                           {"20 % of rays, 0.2-2 m", 0.20, 0.2, 2, 29},
                           {"50 % of rays, 0.2-2 m", 0.50, 0.2, 2, 29}};
    /* Acceptable false bins per turn: one false point in ten seconds or less, except
     * in the hopeless case. */
    const double limit[5] = {0.01, 0.05, 0.01, 0.01, 0.1};
    printf("false returns in an empty world, 2-degree bins per turn\n");
    printf("  %-8s %-24s %9s %9s %9s %14s\n", "", "false returns", "raw", "groups", "+ 2 of 3", "turns with any");
    for (int type = DL_LIDAR_LD19; type >= DL_LIDAR_STL27L; type--) {
        for (int k = 0; k < 5; k++) {
            const noise_t *n = type == DL_LIDAR_LD19 ? &ld19[k] : &stl[k];
            const int turns = type == DL_LIDAR_LD19 ? 4000 : 1000;
            result_t r;
            r.raw = run_noise(type, n, 0, 200, NULL);
            r.group = run_noise(type, n, 1, turns, NULL);
            r.both = run_noise(type, n, 2, turns, &r.blocked);
            printf("  %-8s %-24s %9.1f %9.4f %9.4f %13.2f%%\n", type == DL_LIDAR_LD19 ? "LD19" : "STL-27L",
                   n->name, r.raw, r.group, r.both, r.blocked * 100);
            CHECK(r.raw > 5 && r.group < r.raw / 5 && r.both <= r.group);
            CHECK(r.both <= limit[k]);
        }
    }

    const struct {
        const char *name;
        sim_thing_t thing;
        double dist;
        double least[2]; /* LD19, STL-27L: share of turns, with 20 % false returns */
    } things[] = {
        {"wall, 8 m", {8, -4, 8, 4, 0, 120}, 8.0, {0.99, 0.99}},
        {"trunk 30 cm, 10 m", {10.15, 0, 0, 0, 0.15, 25}, 10.0, {0.9, 0.99}},
        {"trunk 30 cm, 6 m", {6.15, 0, 0, 0, 0.15, 25}, 6.0, {0.99, 0.99}},
        {"trunk 10 cm, 6 m", {6.05, 0, 0, 0, 0.05, 25}, 6.0, {0.0, 0.99}},
        {"trunk 10 cm, 4 m", {4.05, 0, 0, 0, 0.05, 25}, 4.0, {0.6, 0.99}},
        {"trunk 10 cm, 3 m", {3.05, 0, 0, 0, 0.05, 25}, 3.0, {0.99, 0.99}},
        {"post 5 cm, 4 m", {4.025, 0, 0, 0, 0.025, 25}, 4.0, {0.0, 0.99}},
        {"post 5 cm, 2.1 m", {2.125, 0, 0, 0, 0.025, 25}, 2.1, {0.5, 0.99}},
        {"post 5 cm, 1 m", {1.025, 0, 0, 0, 0.025, 25}, 1.0, {0.6, 0.99}},
        {"bright post 5 cm, 3 m", {3.025, 0, 0, 0, 0.025, 230}, 3.0, {0.99, 0.99}},
    };
    const noise_t none = {"none", 0, 1, 2, 1};
    printf("share of turns in which a real, dim thing is reported\n");
    printf("  %-24s %12s %12s %12s %12s\n", "", "LD19", "+20 % false", "STL-27L", "+20 % false");
    for (size_t i = 0; i < sizeof(things) / sizeof(things[0]); i++) {
        double r[2][2];
        for (int t = 0; t < 2; t++) {
            const int type = t == 0 ? DL_LIDAR_LD19 : DL_LIDAR_STL27L;
            const noise_t *n = t == 0 ? &ld19[1] : &stl[1];
            r[t][0] = run_detection(type, &none, &things[i].thing, things[i].dist, 500);
            r[t][1] = run_detection(type, n, &things[i].thing, things[i].dist, 500);
            CHECK(r[t][0] >= things[i].least[t] && r[t][1] >= things[i].least[t] * 0.6);
        }
        printf("  %-24s %11.0f%% %11.0f%% %11.0f%% %11.0f%%\n", things[i].name, r[0][0] * 100, r[0][1] * 100,
               r[1][0] * 100, r[1][1] * 100);
    }
}

/* A thin thing right behind the drone is measured just before and just after a turn
 * ends. Its few points belong together and to the turn they began in: no halves
 * that are too small to count, and nothing old in the next picture. (A group of 16
 * points or more is certain anyway, so it does not matter where it is cut.) */
static void test_across_the_tail(void)
{
    for (int k = 0; k < 4; k++) {
        const double radius = k & 1 ? 0.2 : 0.05; /* 9 or 11 points at 3 m */
        const sim_thing_t before = {-3, 0, 0, 0, radius, 230};
        const sim_thing_t after = {-5, 0, 0, 0, radius, 230};
        const sim_lidar_t sim = k & 1 ? sim_ld19() : sim_stl27l();
        dl_lidar_setup_t s = defaults(k & 1 ? DL_LIDAR_LD19 : DL_LIDAR_STL27L);
        s.flags = k & 2 ? DL_LIDAR_INVERTED : 0;
        start(&sim, &s);
        for (int i = 0; i < 4; i++) {
            turn(&before, 1);
            CHECK(L.turn.used >= 8 && L.turn.used <= 13 && L.turn.noise == 0);
        }
        /* while the beam looks ahead, it jumps from 3 m to 5 m */
        uint8_t p[47];
        for (const double half = S.time_ms + 50; S.time_ms < half;) {
            sim_packet(&S, &before, 1, p);
            CHECK(!dl_lidar_feed(&L, p, sizeof(p), 5000u + (uint32_t)S.time_ms));
        }
        turn(&after, 1);
        CHECK(filled() >= 2 && L.turn.used >= 5);
        for (unsigned i = 0; i < DL_LIDAR_CELLS; i++) {
            CHECK(L.turn.mm[i] == 0 || L.turn.mm[i] > 4700);
        }
    }
}

int main(void)
{
    test_manual_example();
    test_checksum();
    test_parser();
    test_random_bytes();
    test_directions();
    test_bins();
    test_limits();
    test_rules();
    test_across_the_nose();
    test_moving();
    test_missing_packets();
    test_nothing_there();
    test_clock_wrap();
    test_noise();
    test_across_the_tail();
    return test_result("test_lidar");
}
