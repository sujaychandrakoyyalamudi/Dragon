/* The complete bridge: identities, ordering, obstacle messages, status, faults. */
#include <math.h>

#include "dl_link.h"
#include "lidar_sim.h"

static dl_link_t L;
static const dl_identity_t identity = {DL_BOARD_HOST, true, false, {0xAB, 0xCD}, "test"};

static int16_t mm[64];
static uint8_t st[64];
static uint8_t nb[64];

/* With the ring only; the tests that need the LiDAR switch it on. */
static void setup(uint32_t now)
{
    dl_config_t cfg;
    dl_config_defaults(&cfg, DL_AIRFRAME_S);
    cfg.lidar.type = DL_LIDAR_NONE;
    dl_link_init(&L, &cfg, &identity, NULL, now);
}

/* ---- frames from the flight controller ---- */

static size_t fc_frame(uint8_t *out, uint8_t sysid, uint8_t compid, uint32_t msgid,
                       const uint8_t *payload, uint8_t len)
{
    /* built by hand because our own encoder refuses some of these ids */
    static uint8_t seq;
    out[0] = 0xFD;
    out[1] = len;
    out[2] = out[3] = 0;
    out[4] = seq++;
    out[5] = sysid;
    out[6] = compid;
    out[7] = (uint8_t)msgid;
    out[8] = (uint8_t)(msgid >> 8);
    out[9] = (uint8_t)(msgid >> 16);
    memcpy(out + 10, payload, len);
    uint16_t crc = dl_crc_update(DL_CRC_INIT, out + 1, len + 9u);
    crc = dl_crc_update(crc, &dl_msg_find(msgid)->crc_extra, 1);
    out[10 + len] = (uint8_t)crc;
    out[11 + len] = (uint8_t)(crc >> 8);
    return len + 12u;
}

static size_t heartbeat(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t autopilot, bool armed)
{
    const uint8_t p[9] = {4, 0, 0, 0, 2, autopilot, armed ? 0x81 : 0x01, 4, 3};
    return fc_frame(out, sysid, compid, 0, p, sizeof(p));
}

static void fc_heartbeat(uint8_t sysid, bool armed, uint32_t now)
{
    uint8_t f[32];
    dl_link_from_fc(&L, f, heartbeat(f, sysid, 1, 3, armed), now);
}

/* ---- everything on the UART, decoded ---- */

typedef struct tx {
    uint32_t msgid;
    uint8_t sysid, compid;
    uint8_t payload[255];
    uint8_t len;
} tx_t;

static tx_t tx[4096];
static unsigned tx_len;

static void on_tx(void *ctx, const dl_frame_t *f)
{
    (void)ctx;
    tx_t *t = &tx[tx_len++];
    CHECK(f->entry != NULL);
    t->msgid = f->msgid;
    t->sysid = f->sysid;
    t->compid = f->compid;
    memset(t->payload, 0, sizeof(t->payload));
    memcpy(t->payload, f->payload, f->payload_len);
    t->len = f->payload_len;
}

/* Sends everything queued; every dl_link_to_fc() result must be a whole frame. */
static void drain_uart(void)
{
    uint8_t out[DL_MAV_MAX_FRAME];
    size_t n;
    while ((n = dl_link_to_fc(&L, out, sizeof(out))) > 0) {
        dl_parser_t p;
        dl_parser_init(&p);
        const unsigned before = tx_len;
        dl_parser_feed(&p, out, n, 0, on_tx, NULL);
        CHECK(tx_len == before + 1 && p.len == 0 && p.junk_bytes == 0);
    }
}

static float f32(const uint8_t *p)
{
    float v;
    memcpy(&v, p, 4);
    return v;
}

static uint32_t u32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}

static void grid(uint8_t sensor, int16_t distance, uint32_t now)
{
    for (int z = 0; z < 64; z++) {
        mm[z] = distance;
        nb[z] = distance > 0;
        st[z] = distance > 0 ? 5 : 255;
    }
    dl_link_grid(&L, sensor, mm, st, nb, now);
}

static void all_grids(int16_t distance, uint32_t now)
{
    for (uint8_t s = 0; s < 7; s++) {
        grid(s, distance, now);
    }
}

static unsigned count(uint32_t msgid)
{
    unsigned n = 0;
    for (unsigned i = 0; i < tx_len; i++) {
        n += tx[i].msgid == msgid;
    }
    return n;
}

/* ---- tests ---- */

/* The bridge speaks with the flight controller's id and never with the phone's
 * or the laptop's, whatever it hears. */
static void test_heartbeat_rule(void)
{
    setup(0);
    tx_len = 0;
    const uint8_t claims[] = {0, 1, 7, 254, 255, 42, 255, 1};
    uint32_t now = 0;
    for (size_t i = 0; i < sizeof(claims); i++) {
        fc_heartbeat(claims[i], i % 2 != 0, now);
        all_grids(1500, now);
        for (int k = 0; k < 300; k++) {
            now += 10;
            dl_link_poll(&L, now);
            if (k % 10 == 0) {
                all_grids(1500, now);
            }
        }
        dl_link_log_to_fc(&L, 4, "text");
        drain_uart();
    }
    CHECK(count(DL_MSGID_HEARTBEAT) == 24); /* one per second */
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) > 30);
    CHECK(count(DL_MSGID_DISTANCE_SENSOR) > 0 && count(DL_MSGID_STATUSTEXT) == sizeof(claims));
    unsigned with_id[256] = {0};
    for (unsigned i = 0; i < tx_len; i++) {
        CHECK(tx[i].sysid != 255 && tx[i].sysid != 254 && tx[i].sysid != 0);
        CHECK(tx[i].compid == DL_COMPID_LINK);
        with_id[tx[i].sysid]++;
        if (tx[i].msgid == DL_MSGID_HEARTBEAT) {
            CHECK(tx[i].payload[4] == 18 && tx[i].payload[5] == 8 && tx[i].payload[6] == 0);
        }
    }
    CHECK(with_id[1] > 0 && with_id[7] > 0 && with_id[42] > 0); /* it follows the FC's id */
    CHECK(with_id[1] + with_id[7] + with_id[42] == tx_len);
}

/* Phone bytes in any pieces, bridge frames in between: only whole frames leave,
 * the phone's in their original order. */
static void test_injection(void)
{
    for (uint32_t seed = 1; seed <= 200; seed++) {
        rnd_seed(seed);
        setup(0);
        tx_len = 0;
        uint8_t sent[40][64];
        size_t sent_len[40];
        uint8_t bytes[4096];
        size_t total = 0;
        for (uint32_t i = 0; i < 40; i++) {
            uint8_t p[40];
            memset(p, (int)(i + 1), sizeof(p));
            sent_len[i] = fc_frame(sent[i], 255, 190, 76, p, (uint8_t)(1 + rnd_below(33)));
            memcpy(bytes + total, sent[i], sent_len[i]);
            total += sent_len[i];
        }
        uint32_t now = 0;
        size_t at = 0;
        while (at < total) {
            size_t n = 1 + rnd_below(200);
            if (n > total - at) {
                n = total - at;
            }
            dl_link_from_phone(&L, bytes + at, n, now);
            at += n;
            now += 20;
            all_grids(900, now);
            dl_link_poll(&L, now);
            if (rnd_below(3) == 0) {
                drain_uart();
            }
        }
        drain_uart();
        uint32_t next = 0;
        for (unsigned i = 0; i < tx_len; i++) {
            if (tx[i].sysid == 255) {
                CHECK(tx[i].msgid == 76 && tx[i].payload[0] == next + 1);
                CHECK(tx[i].len == sent_len[next] - 12);
                next++;
            } else {
                CHECK(tx[i].compid == DL_COMPID_LINK);
            }
        }
        CHECK(next == 40);
        CHECK(L.to_fc_lost == 0 && L.to_fc_frames == 40);
    }
}

static void test_taking_turns(void)
{
    setup(0);
    fc_heartbeat(1, true, 0);
    all_grids(900, 0);
    dl_link_poll(&L, 0);
    uint8_t f[32];
    const uint8_t p[33] = {9};
    for (int i = 0; i < 30; i++) {
        dl_link_from_phone(&L, f, fc_frame(f, 255, 190, 76, p, 1), 0);
    }
    tx_len = 0;
    drain_uart();
    unsigned run = 0;
    unsigned seen = 0;
    for (unsigned i = 0; i < tx_len && seen < 10; i++) { /* while both have something to say */
        const bool phone = tx[i].sysid == 255;
        run = phone ? run + 1 : 0;
        seen += phone;
        CHECK(run <= 1);
    }
    CHECK(tx[0].sysid == 255); /* the phone goes first */

    /* a phone that floods the bridge loses its own frames, never the bridge's */
    setup(0);
    fc_heartbeat(1, true, 0);
    for (int i = 0; i < 1000; i++) {
        dl_link_from_phone(&L, f, fc_frame(f, 255, 190, 76, p, 1), 0);
    }
    all_grids(900, 0);
    dl_link_poll(&L, 0);
    const uint32_t lost = L.to_fc_lost;
    CHECK(lost > 0 && L.phone_fifo.used <= DL_PHONE_FIFO);
    tx_len = 0;
    drain_uart();
    CHECK(count(76) == 1000 - lost);
    CHECK(count(DL_MSGID_HEARTBEAT) == 1 && count(DL_MSGID_OBSTACLE_DISTANCE_3D) > 5);
}

/* Obstacle frames of a scene: its points and one that ends the set. */
static unsigned expected_frames(const dl_scene_t *scene)
{
    unsigned n = scene->faces + 1u;
    for (int k = 0; k < DL_SECTORS; k++) {
        n += (scene->level_m[k] > 0) + (scene->lidar_m[k] > 0);
    }
    return n;
}

/* What one set of obstacle messages consists of. */
static void test_set_frames(void)
{
    setup(0);
    fc_heartbeat(1, false, 1000);
    all_grids(1500, 1000);
    tx_len = 0;
    dl_link_poll(&L, 1000);
    drain_uart();
    dl_scene_t scene;
    dl_link_get_scene(&L, &scene);
    const unsigned n = count(DL_MSGID_OBSTACLE_DISTANCE_3D);
    CHECK(scene.faces > 8 && n == expected_frames(&scene) && count(DL_MSGID_DISTANCE_SENSOR) == 1);
    unsigned k = 0;
    for (unsigned i = 0; i < tx_len; i++) {
        const uint8_t *p = tx[i].payload;
        if (tx[i].msgid == DL_MSGID_OBSTACLE_DISTANCE_3D) {
            const float x = f32(p + 4), y = f32(p + 8), z = f32(p + 12);
            const float lo = f32(p + 16), hi = f32(p + 20);
            const float d = sqrtf(x * x + y * y + z * z);
            CHECK(p[27] == 12); /* MAV_FRAME_BODY_FRD */
            CHECK(isfinite(d) && lo < hi);
            if (++k < n) {
                CHECK(u32(p) == 1000 && d >= lo && d <= hi);
            } else { /* the last one ends the set and is out of range */
                CHECK(u32(p) == 1001 && d > hi);
            }
        } else if (tx[i].msgid == DL_MSGID_DISTANCE_SENSOR) {
            CHECK(p[12] == 24); /* up, not 25 = down */
            CHECK((p[8] | p[9] << 8) == 157); /* 1.50 m + 6.6 cm that the sensor sits higher */
        }
    }
    CHECK(L.obstacle_frames == n + 1);

    /* nothing in range: one sign of life per set and nothing else */
    for (uint32_t t = 1100; t < 2100; t += 100) {
        all_grids(0, t);
        tx_len = 0;
        dl_link_poll(&L, t);
        drain_uart();
        CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 1 && count(DL_MSGID_DISTANCE_SENSOR) == 0);
    }

    /* a set that could not be sent in time is replaced, not queued up */
    for (uint32_t t = 2100; t < 4100; t += 100) {
        all_grids(1000, t);
        dl_link_poll(&L, t);
    }
    tx_len = 0;
    drain_uart();
    dl_link_get_scene(&L, &scene);
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == expected_frames(&scene));
    CHECK(L.obstacle_unsent > 0);
}

/* Standing on the ground, points from below are left out so that the drone can
 * arm; as soon as it is armed they are sent. */
static void test_ground_points(void)
{
    for (int armed = 0; armed < 2; armed++) {
        setup(0);
        fc_heartbeat(1, armed != 0, 0);
        all_grids(600, 0);
        tx_len = 0;
        dl_link_poll(&L, 0);
        drain_uart();
        unsigned below = 0;
        unsigned above = 0;
        for (unsigned i = 0; i < tx_len; i++) {
            if (tx[i].msgid == DL_MSGID_OBSTACLE_DISTANCE_3D && f32(tx[i].payload + 4) < 7.0f) {
                const float z = f32(tx[i].payload + 12);
                below += z > 0.0f;
                above += z < 0.0f;
            }
        }
        CHECK(above >= 8);
        CHECK(armed ? below >= 8 : below == 0);
    }
}

/* On the ground a missing sensor silences the obstacle messages (both kinds, as
 * ArduPilot accepts either as a sign of life), so arming is refused. */
static void test_hold_until_all_sensors_work(void)
{
    dl_status_t s;
    setup(0);
    fc_heartbeat(1, false, 0);
    for (uint32_t t = 0; t < 1000; t += 100) {
        for (uint8_t i = 0; i < 7; i++) {
            if (i != 4) {
                grid(i, 1500, t);
            }
        }
        dl_link_poll(&L, t);
    }
    tx_len = 0;
    drain_uart();
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 0 && count(DL_MSGID_DISTANCE_SENSOR) == 0);
    dl_link_get_status(&L, &s, 900);
    CHECK((s.flags & DL_FLAG_PRX_HELD) && s.sensors_fitted == 0x7F && s.sensors_ok == 0x6F);
    CHECK(s.fault_code == 0); /* sensors are still allowed to be starting */
    dl_link_get_status(&L, &s, DL_SENSOR_START_MS + 1);
    CHECK(s.fault_code != 0);

    /* the sensor comes up: messages start */
    all_grids(1500, 1000);
    dl_link_poll(&L, 1000);
    tx_len = 0;
    drain_uart();
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) > 1);

    /* armed, one sensor dies in flight: the others keep working */
    fc_heartbeat(1, true, 1000);
    for (uint32_t t = 1100; t < 3000; t += 100) {
        for (uint8_t i = 1; i < 7; i++) {
            grid(i, 1500, t);
        }
        tx_len = 0;
        dl_link_poll(&L, t);
        drain_uart();
        CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) > 1);
    }
    dl_link_get_status(&L, &s, 2900);
    CHECK(!(s.flags & DL_FLAG_PRX_HELD) && s.sensors_ok == 0x7E);

    /* all sensors dead: silence, so the flight controller notices */
    for (uint32_t t = 3000; t < 3600; t += 100) {
        dl_link_poll(&L, t);
        drain_uart();
    }
    tx_len = 0;
    for (uint32_t t = 3600; t < 5000; t += 100) {
        dl_link_poll(&L, t);
        drain_uart();
    }
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 0 && count(DL_MSGID_DISTANCE_SENSOR) == 0);
    CHECK(count(DL_MSGID_HEARTBEAT) >= 1);
}

static void test_cycle_timing(void)
{
    setup(500);
    dl_status_t s;
    fc_heartbeat(1, false, 500);
    unsigned cycles = 0;
    uint16_t last = L.cycle;
    for (uint32_t t = 500; t < 10500; t += 7) {
        dl_link_poll(&L, t);
        cycles += L.cycle != last;
        last = L.cycle;
    }
    CHECK(cycles >= 99 && cycles <= 101); /* 10 Hz on average despite 7 ms steps */
    dl_link_get_status(&L, &s, 10500);
    CHECK(s.cycle_ms >= 93 && s.cycle_ms <= 107);
    /* a long stall is not made up for by a burst */
    last = L.cycle;
    dl_link_poll(&L, 20000);
    dl_link_poll(&L, 20001);
    dl_link_poll(&L, 20050);
    CHECK((uint16_t)(L.cycle - last) == 1);
    /* the millisecond clock wraps after 49 days */
    setup(0xFFFFF000u);
    cycles = 0;
    last = L.cycle;
    for (uint32_t i = 0; i < 10000; i += 10) {
        dl_link_poll(&L, 0xFFFFF000u + i);
        cycles += L.cycle != last;
        last = L.cycle;
    }
    CHECK(cycles == 100);
}

/* ---- phone side ---- */

static void test_phone_side(void)
{
    uint8_t out[512];
    uint8_t f[64];
    size_t n;
    const uint8_t p[28] = {1};

    /* nobody is listening: nothing is kept */
    setup(0);
    for (int i = 0; i < 10; i++) {
        dl_link_from_fc(&L, f, fc_frame(f, 1, 1, 77, p, 10), 0);
    }
    CHECK(L.downq.count == 0 && dl_link_to_phone(&L, 100, out, 182, &n) == DL_CHR_NONE && n == 0);

    /* only MAVLink wanted */
    dl_link_phone(&L, DL_CHR_NUS_TX);
    dl_link_from_fc(&L, f, fc_frame(f, 1, 1, 77, p, 10), 1000);
    CHECK(dl_link_to_phone(&L, 1000, out, 182, &n) == DL_CHR_NONE); /* waits for company */
    dl_link_from_fc(&L, f, fc_frame(f, 1, 1, 77, p, 10), 1002);
    CHECK(dl_link_to_phone(&L, 1004, out, 182, &n) == DL_CHR_NUS_TX && n == 2 * 22);

    /* STATUS comes first when due, grids last */
    dl_link_phone(&L, DL_CHR_NUS_TX | DL_CHR_STATUS | DL_CHR_RANGES);
    fc_heartbeat(1, true, 2000);
    all_grids(1234, 2000);
    dl_link_poll(&L, 2000);
    dl_link_from_fc(&L, f, fc_frame(f, 1, 1, 77, p, 10), 2000);
    CHECK(dl_link_to_phone(&L, 2010, out, 182, &n) == DL_CHR_STATUS && n == sizeof(dl_status_t));
    dl_status_t s;
    memcpy(&s, out, sizeof(s));
    CHECK(s.version == DL_PROTOCOL_VERSION && s.uptime_ms == 2010 && s.sensors_ok == 0x7F);
    CHECK((s.flags & DL_FLAG_FC_HEARD) && (s.flags & DL_FLAG_FC_ARMED) && (s.flags & DL_FLAG_PHONE_READY));
    CHECK(s.fc_age_ms == 10 && s.phone_age_ms == 0xFFFF && s.fc_sysid == 1);
    CHECK(s.nearest_mm > 1200 && s.nearest_mm < 1400 && s.up_mm == 1304); /* 1234 mm above a sensor 70 mm up */
    CHECK(dl_link_to_phone(&L, 2010, out, 182, &n) == DL_CHR_NUS_TX);
    unsigned sensors = 0;
    for (int i = 0; i < 7; i++) {
        CHECK(dl_link_to_phone(&L, 2010, out, 182, &n) == DL_CHR_RANGES && n == sizeof(dl_ranges_t));
        dl_ranges_t r;
        memcpy(&r, out, sizeof(r));
        sensors |= 1u << r.sensor;
        CHECK(r.time_ms == 2000 && r.cycle == L.cycle && r.mm[0] == 1234 && r.mm[63] == 1234);
    }
    CHECK(sensors == 0x7F); /* each grid once */
    CHECK(dl_link_to_phone(&L, 2010, out, 182, &n) == DL_CHR_NONE);
    dl_link_poll(&L, 2100); /* without new grids nothing is sent again */
    CHECK(dl_link_to_phone(&L, 2100, out, 182, &n) == DL_CHR_NONE);
    grid(3, 1000, 2103); /* a new one goes out at once, it does not wait for the others */
    CHECK(dl_link_to_phone(&L, 2103, out, 182, &n) == DL_CHR_RANGES && out[0] == 3);
    CHECK(dl_link_to_phone(&L, 2103, out, 182, &n) == DL_CHR_NONE);
    CHECK(dl_link_to_phone(&L, 2509, out, 182, &n) == DL_CHR_NONE);
    CHECK(dl_link_to_phone(&L, 2510, out, 182, &n) == DL_CHR_STATUS);

    /* packets too small for a grid or a status: those are left out, not split */
    all_grids(1234, 3000);
    dl_link_poll(&L, 3000);
    CHECK(dl_link_to_phone(&L, 3600, out, 20, &n) == DL_CHR_NONE);

    /* the phone goes away in the middle of a frame and comes back */
    dl_link_from_fc(&L, f, fc_frame(f, 1, 1, 77, p, 10), 4000);
    const size_t len = fc_frame(f, 255, 190, 76, p, 28);
    dl_link_from_phone(&L, f, len / 2, 4000);
    dl_link_phone(&L, 0);
    CHECK(L.downq.count == 0 && dl_link_to_phone(&L, 5000, out, 182, &n) == DL_CHR_NONE);
    dl_link_phone(&L, DL_CHR_NUS_TX);
    const uint32_t before = L.to_fc_frames;
    dl_link_from_phone(&L, f, len, 5000);
    tx_len = 0;
    drain_uart();
    CHECK(L.to_fc_frames == before + 1 && L.phone_parser.errors == 0);
}

/* A heartbeat behind a false start must still reach the flight controller well
 * inside its failsafe time. */
static void test_false_start_from_phone(void)
{
    setup(0);
    uint8_t f[64];
    const uint8_t lie[10] = {0xFD, 250, 0, 0, 0, 1, 1, 0, 0, 0};
    dl_link_from_phone(&L, lie, sizeof(lie), 0);
    dl_link_from_phone(&L, f, heartbeat(f, 255, 190, 8, false), 0);
    tx_len = 0;
    for (uint32_t t = 0; t <= DL_BLE_GAP_MS; t += 10) {
        dl_link_poll(&L, t);
        drain_uart();
    }
    unsigned from_phone = 0;
    for (unsigned i = 0; i < tx_len; i++) {
        from_phone += tx[i].sysid == 255;
    }
    CHECK(from_phone == 1);
}

/* ---- CONFIG through the bridge ---- */

static uint8_t config(uint8_t op, uint8_t flags, const void *payload, uint8_t len, uint32_t now)
{
    uint8_t cmd[32] = {op, 77, flags, len};
    if (len > 0) {
        memcpy(cmd + 4, payload, len);
    }
    return dl_link_config_write(&L, cmd, 4u + len, now);
}

static void test_config(void)
{
    dl_status_t s;
    dl_info_t info;
    setup(0);
    fc_heartbeat(1, false, 0);
    CHECK(config(DL_OP_NOP, 0, NULL, 0, 0) == DL_RESULT_OK);
    dl_link_get_status(&L, &s, 0);
    CHECK(s.last_cmd_seq == 77 && s.last_cmd_result == DL_RESULT_OK);
    CHECK(!(s.flags & DL_FLAG_CONFIG_UNSAVED) && (s.flags & DL_FLAG_RANGING_ON));

    /* switch sensor 7 on: visible in INFO, STATUS and the ranging code */
    const dl_op_mount_t m = {7, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 1, 2, 3, 400, 500, 600};
    CHECK(config(DL_OP_MOUNT, 0, &m, sizeof(m), 0) == DL_RESULT_OK);
    dl_link_get_status(&L, &s, 0);
    CHECK(s.sensors_fitted == 0xFF && (s.flags & DL_FLAG_CONFIG_UNSAVED));
    dl_link_get_info(&L, &info);
    CHECK(info.sensors[7].x_mm == 1 && info.sensors[7].roll_cdeg == 600);
    const int guessed = dl_layout_provisional(DL_AIRFRAME_S) ? DL_INFO_LAYOUT_PROVISIONAL : 0;
    CHECK(info.flags == (DL_INFO_WIFI | DL_INFO_LAYOUT_CUSTOM | guessed));
    CHECK(info.version == DL_PROTOCOL_VERSION && info.board == DL_BOARD_HOST && info.airframe == 'S');
    CHECK(info.device_id[0] == 0xAB && strcmp(info.build, "test") == 0 && info.range_max_mm == 3500);
    CHECK(!dl_link_take_todo(&L).save_config);
    CHECK(config(DL_OP_SAVE, 0, NULL, 0, 0) == DL_RESULT_OK);
    CHECK(dl_link_take_todo(&L).save_config && !dl_link_take_todo(&L).save_config);
    dl_config_t saved;
    dl_link_get_config(&L, &saved);
    saved.rate_hz++; /* settings that were changed again while they were written */
    dl_link_config_saved(&L, &saved);
    dl_link_get_status(&L, &s, 0);
    CHECK(s.flags & DL_FLAG_CONFIG_UNSAVED);
    saved.rate_hz--;
    dl_link_config_saved(&L, &saved);
    dl_link_get_status(&L, &s, 0);
    CHECK(!(s.flags & DL_FLAG_CONFIG_UNSAVED));

    /* orders for the hardware side */
    const dl_op_sensors_t restart = {0x11};
    const dl_op_wifi_t on = {1};
    CHECK(config(DL_OP_RESTART_SENSORS, 0, &restart, 1, 0) == DL_RESULT_OK);
    CHECK(config(DL_OP_WIFI, 0, &on, 1, 0) == DL_RESULT_OK);
    const dl_todo_t todo = dl_link_take_todo(&L);
    CHECK(todo.restart_sensors == 0x11 && todo.wifi_change && todo.wifi_on && !todo.save_config);

    /* armed: refused and reported */
    fc_heartbeat(1, true, 10);
    const dl_op_ranging_t off = {0, 0, 0, 0};
    CHECK(config(DL_OP_RANGING, 0, &off, sizeof(off), 10) == DL_RESULT_ARMED);
    dl_link_get_status(&L, &s, 10);
    CHECK(s.last_cmd_result == DL_RESULT_ARMED && (s.flags & DL_FLAG_RANGING_ON));

    /* ranging off: no obstacle messages at all */
    fc_heartbeat(1, false, 20);
    CHECK(config(DL_OP_RANGING, 0, &off, sizeof(off), 20) == DL_RESULT_OK);
    drain_uart();
    tx_len = 0;
    for (uint32_t t = 100; t < 1000; t += 100) {
        all_grids(1000, t);
        dl_link_poll(&L, t);
    }
    drain_uart();
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 0 && count(DL_MSGID_DISTANCE_SENSOR) == 0);
    dl_link_get_status(&L, &s, 1000);
    CHECK(!(s.flags & DL_FLAG_RANGING_ON) && s.sensors_ok == 0 && s.nearest_mm == 0xFFFF);
}

static void test_learning_and_saving(void)
{
    setup(0);
    const dl_op_learn_t learn = {1, 1, 0};
    CHECK(config(DL_OP_LEARN_MASKS, DL_CMD_SAVE, &learn, sizeof(learn), 0) == DL_RESULT_OK);
    CHECK(!dl_link_take_todo(&L).save_config); /* not yet: masks are still the old ones */
    dl_status_t s;
    for (uint32_t t = 0; t <= 1000; t += 100) {
        for (uint8_t i = 0; i < 7; i++) {
            for (int z = 0; z < 64; z++) {
                mm[z] = z == 0 && i == 1 ? 150 : 2000;
                nb[z] = 1;
                st[z] = 5;
            }
            dl_link_grid(&L, i, mm, st, nb, t);
        }
        dl_link_get_status(&L, &s, t);
        CHECK(s.learn_state == DL_LEARN_RUNNING && s.learn_percent == t / 10);
        dl_link_poll(&L, t);
    }
    dl_link_get_status(&L, &s, 1000);
    CHECK(s.learn_state == DL_LEARN_DONE);
    CHECK(dl_link_take_todo(&L).save_config);
    dl_config_t cfg;
    dl_link_get_config(&L, &cfg);
    /* sensor 1 hangs upside down: its first zone is the one at the bottom right */
    CHECK(cfg.mount[1].mask[7] == 0x80 && cfg.mount[1].mask[0] == 0 && cfg.mount[0].mask[0] == 0);
}

/* Obstacle sets go out every 30 ms, whatever the sensors' rate; long ones less often,
 * so that half of the serial line stays free. */
static void test_set_rhythm(void)
{
    static const struct {
        uint8_t rate_hz;
        int16_t distance; /* 0 = nothing in range */
    } cases[] = {{10, 0}, {1, 0}, {15, 0}, {10, 1500}, {10, 3400}, {10, 400}};
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        setup(0);
        fc_heartbeat(1, true, 0);
        const dl_op_ranging_t rate = {1, cases[c].rate_hz, 0, 0};
        fc_heartbeat(1, false, 0);
        CHECK(config(DL_OP_RANGING, 0, &rate, sizeof(rate), 0) == DL_RESULT_OK);
        fc_heartbeat(1, true, 0);
        uint32_t bytes = 0;
        uint32_t last = L.obstacle_sets;
        uint32_t last_ms = 0;
        uint32_t longest = 0;
        for (uint32_t t = 0; t < 10000; t += 10) {
            if (t % 100 == 0) {
                all_grids(cases[c].distance, t);
            }
            if (t % 1000 == 0) {
                fc_heartbeat(1, true, t);
            }
            dl_link_poll(&L, t);
            if (L.obstacle_sets != last) {
                CHECK(L.obstacle_sets == last + 1);
                longest = t - last_ms > longest ? t - last_ms : longest;
                last = L.obstacle_sets;
                last_ms = t;
            }
            uint8_t out[DL_MAV_MAX_FRAME];
            for (size_t n; (n = dl_link_to_fc(&L, out, sizeof(out))) > 0;) {
                bytes += (uint32_t)n;
            }
        }
        CHECK(bytes < 10000u * 46u / 2u + 1000u);
        if (cases[c].distance == 0) {
            CHECK(L.obstacle_sets >= 333 && L.obstacle_sets <= 335 && longest == 30);
        } else {
            CHECK(L.obstacle_sets >= 150 && longest <= 60);
        }
        CHECK(L.obstacle_unsent == 0);
    }
}

/* ---- scanning LiDAR ---- */

static sim_lidar_t dev;

static uint8_t set_lidar(uint8_t type, int16_t z_mm, uint32_t now)
{
    const dl_op_lidar_t p = {type, 0, 0, 0, z_mm, 0};
    return config(DL_OP_LIDAR, 0, &p, sizeof(p), now);
}

/* Time goes on by `ms`: the LiDAR turns, the ring reports `ring` millimetres (0 =
 * nothing in range, -1 = it is dead), the bridge does its work. */
static uint32_t run_lidar(uint32_t now, uint32_t ms, int16_t ring, const sim_thing_t *things, int n)
{
    uint8_t p[47];
    for (uint32_t end = now + ms; now < end; now += 10) {
        for (double until = dev.time_ms + 10; dev.time_ms < until;) {
            sim_packet(&dev, things, n, p);
            dl_link_from_lidar(&L, p, sizeof(p), now);
        }
        if (now % 100 == 0 && ring >= 0) {
            all_grids(ring, now);
        }
        dl_link_poll(&L, now);
    }
    return now;
}

/* Lets time pass from 0 until the board has switched the LiDAR on. */
static uint32_t wait_lidar(void)
{
    uint32_t now = 0;
    for (; now <= DL_LIDAR_BOOT_MS + 90; now += 10) {
        CHECK(dl_link_lidar_port(&L).power == (now > DL_LIDAR_BOOT_MS));
        dl_link_poll(&L, now);
    }
    drain_uart();
    tx_len = 0;
    return now;
}

/* A board without a LiDAR must behave as if this feature did not exist, even if
 * something talks on the serial port. */
static void test_without_lidar(void)
{
    static uint8_t plain[200000];
    static uint8_t noisy[200000];
    size_t plain_len = 0;
    size_t noisy_len = 0;
    const sim_thing_t wall = {2, -4, 2, 4, 0, 230};
    dl_status_t s;
    uint8_t beat[2][32]; /* the same frames for both rounds */
    const size_t beat_len = heartbeat(beat[0], 1, 1, 3, false);
    (void)heartbeat(beat[1], 1, 1, 3, true);
    for (int round = 0; round < 2; round++) {
        uint8_t *log = round ? noisy : plain;
        size_t *len = round ? &noisy_len : &plain_len;
        setup(0);
        dl_link_phone(&L, DL_CHR_NUS_TX | DL_CHR_STATUS | DL_CHR_RANGES | DL_CHR_SCAN);
        dl_link_from_fc(&L, beat[0], beat_len, 0);
        dev = sim_stl27l();
        rnd_seed(3);
        for (uint32_t t = 0; t < 5000; t += 10) {
            uint8_t p[47];
            for (int i = 0; round == 1 && i < 18; i++) {
                sim_packet(&dev, &wall, 1, p);
                dl_link_from_lidar(&L, p, sizeof(p), t);
            }
            if (t == 2000) {
                dl_link_from_fc(&L, beat[1], beat_len, t);
            }
            if (t % 100 == 0) {
                all_grids((int16_t)(1000 + t / 10), t);
            }
            dl_link_poll(&L, t);
            size_t n;
            while ((n = dl_link_to_fc(&L, log + *len, DL_MAV_MAX_FRAME)) > 0) {
                *len += n;
            }
            uint8_t out[256];
            for (dl_chr_t c; (c = dl_link_to_phone(&L, t, out, 244, &n)) != DL_CHR_NONE;) {
                CHECK(c != DL_CHR_SCAN);
                memcpy(log + *len, out, n);
                *len += n;
            }
        }
        dl_link_get_status(&L, &s, 5000);
        CHECK(s.lidar_type == 0 && s.lidar_turns == 0 && s.lidar_points == 0 && s.lidar_noise == 0 &&
              s.lidar_errors == 0);
        CHECK(!(s.flags & (DL_FLAG_LIDAR_OK | DL_FLAG_LIDAR_POWER | DL_FLAG_PRX_HELD)));
        dl_link_get_status(&L, &s, DL_SENSOR_START_MS + 1); /* the ring is silent, code 1 */
        CHECK(s.fault_code == 1);
        CHECK(!dl_link_lidar_port(&L).power && L.lidar.packets == 0);
        dl_info_t info;
        dl_link_get_info(&L, &info);
        CHECK(info.lidar.type == DL_LIDAR_NONE);
    }
    CHECK(plain_len > 90000 && plain_len == noisy_len && memcmp(plain, noisy, plain_len) == 0);
}

/* LiDAR and ring in one set: all points carry the same time and the same
 * limits, which cover the LiDAR's range. */
static void test_lidar_frames(void)
{
    const sim_thing_t wall = {10, -3, 10, 3, 0, 60};
    dl_scene_t scene;
    dl_status_t s;
    setup(0);
    dl_link_phone(&L, DL_CHR_SCAN);
    fc_heartbeat(1, true, 0);
    CHECK(set_lidar(DL_LIDAR_STL27L, -70, 0) == DL_RESULT_ARMED);
    fc_heartbeat(1, false, 0);
    CHECK(set_lidar(DL_LIDAR_STL27L, -70, 0) == DL_RESULT_OK);
    fc_heartbeat(1, true, 0);
    dev = sim_stl27l();
    dev.sigma_m = 0;
    uint32_t now = run_lidar(wait_lidar(), 1000, 0, &wall, 1);

    for (int ring = 0; ring < 2; ring++) {
        now = run_lidar(now, 200, ring ? 1500 : 0, &wall, 1);
        drain_uart();
        for (const uint32_t sets = L.obstacle_sets; L.obstacle_sets == sets;) {
            drain_uart();
            tx_len = 0;
            now = run_lidar(now, 10, ring ? 1500 : 0, &wall, 1);
        }
        drain_uart();
        dl_link_get_scene(&L, &scene);
        const unsigned n = count(DL_MSGID_OBSTACLE_DISTANCE_3D);
        CHECK(n == expected_frames(&scene) && (scene.faces > 0) == (ring != 0));
        CHECK_NEAR(scene.lidar_m[0], sqrt(100 + 0.07 * 0.07), 0.01);
        for (int k = 1; k < DL_SECTORS; k++) {
            CHECK(scene.lidar_m[k] == 0);
        }
        unsigned k = 0;
        unsigned far = 0;
        for (unsigned i = 0; i < tx_len; i++) {
            const uint8_t *p = tx[i].payload;
            if (tx[i].msgid != DL_MSGID_OBSTACLE_DISTANCE_3D) {
                continue;
            }
            const float x = f32(p + 4), y = f32(p + 8), z = f32(p + 12);
            const float d = sqrtf(x * x + y * y + z * z);
            const float hi = f32(p + 20);
            CHECK(hi > 25.0f && hi < 25.5f);
            if (++k < n) {
                CHECK(u32(p) == now - 10 && d <= hi);
                if (d > 9) {
                    far++;
                    CHECK_NEAR(x, 10, 0.02);
                    CHECK_NEAR(z, -0.07, 1e-6);
                }
            } else {
                CHECK(u32(p) == now - 9 && d > hi);
            }
        }
        CHECK(k == n && far == 1);
        dl_link_get_status(&L, &s, now);
        CHECK(s.flags & DL_FLAG_LIDAR_OK);
        CHECK(s.lidar_type == DL_LIDAR_STL27L && s.lidar_turns == 1000 && s.lidar_errors == 0);
        CHECK(s.lidar_points > 190 && s.lidar_points < 220 && s.lidar_noise == 0);
        if (ring) {
            CHECK(s.nearest_mm < 1650);
        } else {
            CHECK_NEAR(s.nearest_mm, 10000, 10);
            CHECK(s.nearest_deg <= 18 || s.nearest_deg >= 342);
        }
    }

    /* the LiDAR stops: its points and its range disappear, the ring goes on */
    now = run_lidar(now, 100 - now % 100, 1500, &wall, 1);
    for (uint32_t end = now + 600; now < end; now += 10) {
        if (now % 100 == 0) {
            all_grids(1500, now);
        }
        tx_len = 0;
        dl_link_poll(&L, now);
        drain_uart();
    }
    all_grids(1500, now);
    for (const uint32_t sets = L.obstacle_sets; L.obstacle_sets == sets; now++) {
        tx_len = 0;
        dl_link_poll(&L, now);
        drain_uart();
    }
    dl_link_get_scene(&L, &scene);
    CHECK(scene.lidar_m[0] == 0 && scene.faces > 0 && count(DL_MSGID_OBSTACLE_DISTANCE_3D) > 8);
    CHECK(f32(tx[0].payload + 20) < 6.0f || tx[0].msgid != DL_MSGID_OBSTACLE_DISTANCE_3D);
}

/* Every combination of faces, level points and LiDAR points fits into the queue
 * to the flight controller. */
static void test_full_sets(void)
{
    unsigned most = 0;
    for (uint32_t seed = 1; seed <= 300; seed++) {
        rnd_seed(seed);
        setup(0);
        fc_heartbeat(1, true, 0);
        for (uint8_t i = 6; i < 8; i++) { /* more sensors than the drones have */
            const dl_op_mount_t m = {i, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 0, 0, 0,
                                     (int16_t)((int)rnd_below(36001) - 18000),
                                     (int16_t)(i == 6 ? 7000 : -7000), 0};
            CHECK(config(DL_OP_MOUNT, 0, &m, sizeof(m), 0) == DL_RESULT_ARMED);
            fc_heartbeat(1, false, 0);
            CHECK(config(DL_OP_MOUNT, 0, &m, sizeof(m), 0) == DL_RESULT_OK);
            fc_heartbeat(1, true, 0);
        }
        fc_heartbeat(1, false, 0);
        CHECK(set_lidar(DL_LIDAR_LD19, -70, 0) == DL_RESULT_OK);
        fc_heartbeat(1, true, 0);
        const sim_thing_t post = {0, 0, 0, 0, 3, 230}; /* the LiDAR stands inside: a wall all round */
        dev = sim_ld19();
        const sim_thing_t room[] = {{4, -4, 4, 4, 0, 230}, {4, 4, -4, 4, 0, 230},
                                    {-4, 4, -4, -4, 0, 230}, {-4, -4, 4, -4, 0, 230}, post};
        uint32_t now = run_lidar(wait_lidar(), 400, 0, room, 4);
        now += 100 - now % 100;
        for (uint8_t i = 0; i < 8; i++) {
            for (int z = 0; z < 64; z++) {
                mm[z] = (int16_t)(100 + rnd_below(3400));
                nb[z] = rnd_below(4) != 0;
                st[z] = nb[z] ? 5 : 255;
            }
            dl_link_grid(&L, i, mm, st, nb, now);
        }
        drain_uart();
        tx_len = 0;
        dl_link_poll(&L, now);
        drain_uart();
        dl_scene_t scene;
        dl_link_get_scene(&L, &scene);
        const unsigned n = count(DL_MSGID_OBSTACLE_DISTANCE_3D);
        CHECK(n == expected_frames(&scene));
        most = n > most ? n : most;
    }
    CHECK(most > 35); /* the limit is 40 + 8 + 8 + 1 */
    printf("full sets: up to %u obstacle frames\n", most);
}

/* A configured LiDAR counts like a sensor of the ring: it has to work before the
 * drone can arm. In the air whatever works goes on. */
static void test_hold_for_lidar(void)
{
    dl_status_t s;
    setup(0);
    fc_heartbeat(1, false, 0);
    CHECK(set_lidar(DL_LIDAR_AUTO, -70, 0) == DL_RESULT_OK);

    /* its cable is unplugged: four starts, then the board leaves it off */
    uint32_t now = 0;
    unsigned starts = 0;
    bool was = false;
    tx_len = 0;
    for (; now < 45000; now += 10) {
        if (now % 100 == 0) {
            all_grids(1500, now);
        }
        dl_link_poll(&L, now);
        drain_uart();
        const bool power = dl_link_lidar_port(&L).power;
        starts += power && !was;
        was = power;
        dl_link_get_status(&L, &s, now);
        CHECK(((s.flags & DL_FLAG_LIDAR_POWER) != 0) == power && (power || now < 2000 || starts > 0));
        CHECK((s.flags & DL_FLAG_PRX_HELD) && !(s.flags & DL_FLAG_LIDAR_OK));
        CHECK(s.fault_code == (now < DL_SENSOR_START_MS ? 0 : 11));
        CHECK(s.lidar_type == DL_LIDAR_AUTO && s.sensors_ok == 0x7F);
    }
    CHECK(starts == 4 && !was);
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 0 && count(DL_MSGID_DISTANCE_SENSOR) == 0);

    /* plugged in, settings written again: the board finds the data rate and says
     * which LiDAR that is */
    CHECK(set_lidar(DL_LIDAR_AUTO, -70, now) == DL_RESULT_OK);
    dl_link_get_status(&L, &s, now);
    CHECK(s.fault_code == 0);
    dl_link_poll(&L, now);
    CHECK(dl_link_lidar_port(&L).power && dl_link_lidar_port(&L).baud == 921600);
    for (int i = 0; i < 60 && dl_link_lidar_port(&L).baud != 230400; i++) {
        now = run_lidar(now, 0, 1500, NULL, 0) + 10;
        dl_link_poll(&L, now);
    }
    CHECK(dl_link_lidar_port(&L).baud == 230400 && L.lidar.packets == 0);
    dev = sim_ld19();
    now = run_lidar(now, 1000, 1500, NULL, 0);
    CHECK(L.lidar.packets > 300 && dl_link_lidar_port(&L).baud == 230400);
    tx_len = 0;
    drain_uart();
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) > 8 && count(DL_MSGID_DISTANCE_SENSOR) == 1);
    dl_link_get_status(&L, &s, now);
    CHECK(!(s.flags & DL_FLAG_PRX_HELD) && (s.flags & DL_FLAG_LIDAR_OK) && s.fault_code == 0);
    CHECK(s.lidar_type == DL_LIDAR_LD19);
    dl_info_t info;
    dl_link_get_info(&L, &info);
    CHECK(info.lidar.type == DL_LIDAR_AUTO && info.lidar.max_mm == 12000 && info.lidar.bright == 220 &&
          info.lidar.min_points == 2 && info.lidar.z_mm == -70);

    /* the ring dies on the ground: held; in the air the LiDAR goes on alone */
    now = run_lidar(now, 1000, -1, NULL, 0);
    drain_uart();
    dl_link_get_status(&L, &s, now);
    CHECK((s.flags & DL_FLAG_PRX_HELD) && (s.flags & DL_FLAG_LIDAR_OK));
    fc_heartbeat(1, true, now);
    tx_len = 0;
    now = run_lidar(now, 100, -1, NULL, 0);
    drain_uart();
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 1);
}

/* A drone without the ring, which is the standard. Its seven sensors are not missing:
 * nothing waits for them and nothing reports them, neither to the phone nor with the
 * light. The LiDAR alone makes the obstacle messages. */
static void test_no_ring(void)
{
    const sim_thing_t wall = {4, -3, 4, 3, 0, 60};
    const dl_op_ring_t none = {0};
    const dl_op_ring_t fitted = {1};
    dl_config_t cfg;
    dl_status_t s;
    dl_info_t info;
    dl_scene_t scene;
    uint8_t out[256];
    size_t n;

    dl_config_defaults(&cfg, DL_AIRFRAME_S); /* a new board, with one command ... */
    dl_link_init(&L, &cfg, &identity, NULL, 0);
    CHECK(config(DL_OP_RING, 0, &none, sizeof(none), 0) == DL_RESULT_OK);
    for (int restarted = 0; restarted < 2; restarted++) {
        dl_link_get_status(&L, &s, 0);
        CHECK(s.sensors_fitted == 0);
        dl_link_get_info(&L, &info);
        for (int i = 0; i < 8; i++) {
            CHECK(!(info.sensors[i].flags & DL_MOUNT_ENABLED));
        }
        CHECK(info.sensors[1].yaw_cdeg == 6000 && info.sensors[1].roll_cdeg == 4500);
        CHECK(info.lidar.type == DL_LIDAR_AUTO && !(info.flags & DL_INFO_LAYOUT_CUSTOM));
        dl_link_get_config(&L, &cfg); /* ... and the same board after its next start */
        dl_link_init(&L, &cfg, &identity, NULL, 0);
    }
    dl_link_phone(&L, DL_CHR_NUS_TX | DL_CHR_STATUS | DL_CHR_RANGES | DL_CHR_SCAN);
    fc_heartbeat(1, false, 0);

    /* one minute on the ground, then one in the air */
    dev = sim_stl27l();
    unsigned sets = 0;
    unsigned scans = 0;
    uint32_t now = wait_lidar();
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 0);
    for (uint32_t end = now + 120000; now < end;) {
        fc_heartbeat(1, now > 60000, now);
        tx_len = 0;
        for (int i = 0; i < 10; i++) { /* with grids of sensors that are "not fitted" */
            now = run_lidar(now, 10, 300, &wall, 1);
            drain_uart();
        }
        dl_link_get_status(&L, &s, now);
        CHECK(s.sensors_fitted == 0 && s.sensors_ok == 0 && s.fault_code == 0);
        CHECK((s.flags & DL_FLAG_RANGING_ON) && s.up_mm == 0xFFFF);
        for (uint32_t t = now; t < now + 100; t += 10) {
            CHECK(!(dl_led_rgb(s.flags, s.fault_code, t) & DL_LED_RED));
        }
        for (dl_chr_t c; (c = dl_link_to_phone(&L, now, out, 244, &n)) != DL_CHR_NONE;) {
            CHECK(c != DL_CHR_RANGES);
            scans += c == DL_CHR_SCAN;
        }
        if (now < 4000) { /* the LiDAR has to work before the drone can arm */
            CHECK((s.flags & DL_FLAG_PRX_HELD) || (s.flags & DL_FLAG_LIDAR_OK));
            continue;
        }
        CHECK((s.flags & DL_FLAG_LIDAR_OK) && !(s.flags & DL_FLAG_PRX_HELD));
        /* the wall is 4 m from the scanner's axis, which stands over the drone's middle; the nearest of the
         * turn's points is the one that the noise (15 mm) made shortest */
        CHECK(s.nearest_mm > 4000 - 60 && s.nearest_mm < 4000 + 15);
        dl_link_get_scene(&L, &scene);
        CHECK(scene.faces == 0 && count(DL_MSGID_DISTANCE_SENSOR) == 0);
        /* the wall lies in the three sectors ahead; one frame more ends each set */
        const unsigned frames = count(DL_MSGID_OBSTACLE_DISTANCE_3D);
        CHECK(expected_frames(&scene) == 4 && frames >= 3 * 4 && frames <= 4 * 4);
        sets += frames / 4;
    }
    CHECK(sets > 110 * 30 && scans > 1100);

    /* It dies in flight: silence, and the phone is told at once. */
    now = run_lidar(now, 0, 0, NULL, 0);
    for (uint32_t end = now + 600; now < end; now += 10) {
        dl_link_poll(&L, now);
        drain_uart();
    }
    tx_len = 0;
    for (uint32_t end = now + 1000; now < end; now += 10) {
        dl_link_poll(&L, now);
        drain_uart();
    }
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 0);
    dl_link_get_status(&L, &s, now);
    CHECK(s.fault_code == 11 && !(s.flags & DL_FLAG_LIDAR_OK) && s.sensors_fitted == 0);

    /* The ring is put on after all: from now on it has to work. */
    CHECK(config(DL_OP_RING, 0, &fitted, sizeof(fitted), now) == DL_RESULT_ARMED);
    fc_heartbeat(1, false, now);
    CHECK(config(DL_OP_RING, 0, &fitted, sizeof(fitted), now) == DL_RESULT_OK);
    CHECK(config(DL_OP_LIDAR, 0, &(dl_op_lidar_t){DL_LIDAR_NONE, 0, 0, 0, 0, 0}, 10, now) == DL_RESULT_OK);
    dl_link_poll(&L, now += 40);
    dl_link_get_status(&L, &s, now);
    CHECK(s.sensors_fitted == 0x7F && s.fault_code == 0 && (s.flags & DL_FLAG_PRX_HELD));
    dl_link_get_status(&L, &s, now + DL_SENSOR_START_MS);
    CHECK(s.fault_code == 1);
    dl_link_get_info(&L, &info);
    CHECK((info.sensors[0].flags & DL_MOUNT_ENABLED) && !(info.sensors[7].flags & DL_MOUNT_ENABLED));

    /* Neither ring nor LiDAR: no fault, but no obstacle message either, so the flight
     * controller refuses to arm ("PRX1: No Data"). */
    CHECK(config(DL_OP_RING, 0, &none, sizeof(none), now) == DL_RESULT_OK);
    drain_uart();
    tx_len = 0;
    for (uint32_t end = now + 40000; now < end; now += 10) {
        if (now % 100 == 0) {
            all_grids(1500, now);
        }
        dl_link_poll(&L, now);
        drain_uart();
        dl_link_get_status(&L, &s, now);
        CHECK(s.fault_code == 0 && s.sensors_fitted == 0 && s.lidar_type == DL_LIDAR_NONE);
        CHECK(s.nearest_mm == 0xFFFF);
        tx_len = tx_len > 4000 ? 0 : tx_len;
    }
    CHECK(count(DL_MSGID_OBSTACLE_DISTANCE_3D) == 0 && count(DL_MSGID_DISTANCE_SENSOR) == 0);
    CHECK(count(DL_MSGID_HEARTBEAT) >= 39);
}

/* Its plane may lie below the drone's centre. Standing on the ground, grass would
 * then prevent arming, so those points wait until the drone is armed. */
static void test_lidar_below_the_centre(void)
{
    const sim_thing_t grass = {0.5, -1, 0.5, 1, 0, 230};
    for (int armed = 0; armed < 2; armed++) {
        for (int below = 0; below < 2; below++) {
            setup(0);
            fc_heartbeat(1, false, 0);
            CHECK(set_lidar(DL_LIDAR_LD19, below ? 60 : -60, 0) == DL_RESULT_OK);
            fc_heartbeat(1, armed != 0, 0);
            dev = sim_ld19();
            (void)run_lidar(wait_lidar(), 510, 0, &grass, 1);
            dl_scene_t scene;
            dl_link_get_scene(&L, &scene);
            CHECK((scene.lidar_m[0] > 0) == (armed || !below));
            CHECK((scene.nearest_m > 0) == (armed || !below));
        }
    }
}

/* SCAN: size by payload, newest only, between telemetry and grids. */
static void test_scan(void)
{
    const sim_thing_t wall = {5, -20, 5, 20, 0, 230};
    uint8_t out[256];
    uint8_t f[64];
    size_t n;
    dl_scan_t scan;
    setup(0);
    CHECK(set_lidar(DL_LIDAR_LD19, -70, 0) == DL_RESULT_OK);
    dev = sim_ld19();
    uint32_t now = run_lidar(wait_lidar(), 400, 1000, &wall, 1);
    CHECK(dl_link_to_phone(&L, now, out, 244, &n) == DL_CHR_NONE); /* nobody listens */
    dl_link_phone(&L, DL_CHR_NUS_TX | DL_CHR_RANGES | DL_CHR_SCAN);
    now = run_lidar(now, 500, 1000, &wall, 1);
    const uint8_t p[28] = {1};
    dl_link_from_fc(&L, f, fc_frame(f, 1, 1, 77, p, 10), now - 100);
    CHECK(dl_link_to_phone(&L, now, out, 244, &n) == DL_CHR_NUS_TX);
    CHECK(dl_link_to_phone(&L, now, out, 244, &n) == DL_CHR_SCAN && n == 192);
    memcpy(&scan, out, n);
    CHECK(scan.version == DL_PROTOCOL_VERSION && scan.bin_deg == 2 && scan.count == 180);
    CHECK(scan.sequence >= 7 && now - scan.time_ms <= 110 && scan.turn_ms >= 90 && scan.turn_ms <= 110);
    CHECK(scan.bin[0] == 99 || scan.bin[0] == 100);
    CHECK(scan.bin[90] == 0);
    CHECK(dl_link_to_phone(&L, now, out, 244, &n) == DL_CHR_RANGES); /* one picture per turn */
    const uint16_t before = scan.sequence;

    /* three turns later there is one picture, the newest; smaller packets get
     * wider bins, even smaller ones none */
    now = run_lidar(now, 300, 1000, &wall, 1);
    CHECK(dl_link_to_phone(&L, now, out, 131, &n) == DL_CHR_NONE);
    CHECK(dl_link_to_phone(&L, now, out, 182, &n) == DL_CHR_SCAN && n == 132);
    memset(&scan, 0, sizeof(scan));
    memcpy(&scan, out, n);
    CHECK(scan.bin_deg == 3 && scan.count == 120 && scan.sequence == before + 3);
    CHECK(scan.bin[0] == 99 || scan.bin[0] == 100);
    CHECK(dl_link_to_phone(&L, now, out, 191, &n) == DL_CHR_RANGES);

    /* with ranging switched off the phone gets nothing */
    const dl_op_ranging_t off = {0, 0, 0, 0};
    CHECK(config(DL_OP_RANGING, 0, &off, sizeof(off), now) == DL_RESULT_OK);
    while (dl_link_to_phone(&L, now, out, 244, &n) != DL_CHR_NONE) {
    }
    now = run_lidar(now, 300, 1000, &wall, 1);
    CHECK(dl_link_to_phone(&L, now, out, 244, &n) == DL_CHR_NONE);
    CHECK(!dl_link_lidar_port(&L).power); /* and the LiDAR rests */
}

/* New filter values work at once, damaged packets are counted. */
static void test_lidar_settings(void)
{
    const sim_thing_t post = {5, 0, 0, 0, 0.1, 25}; /* dim and three points wide */
    dl_status_t s;
    setup(0);
    fc_heartbeat(1, false, 0);
    CHECK(set_lidar(DL_LIDAR_LD19, -70, 0) == DL_RESULT_OK);
    dev = sim_ld19();
    uint32_t now = run_lidar(wait_lidar(), 600, 0, &post, 1);
    dl_link_get_status(&L, &s, now);
    CHECK(s.lidar_points > 0 && s.lidar_noise == 0);
    const dl_op_lidar_filter_t strict = {0, 0, 0, 0, 5, 0};
    CHECK(config(DL_OP_LIDAR_FILTER, 0, &strict, sizeof(strict), now) == DL_RESULT_OK);
    CHECK(dl_link_lidar_port(&L).power); /* no need to restart it for that */
    now = run_lidar(now, 600, 0, &post, 1);
    CHECK(dl_link_lidar_port(&L).power);
    dl_link_get_status(&L, &s, now);
    CHECK(s.lidar_points == 0 && s.lidar_noise > 0 && (s.flags & DL_FLAG_CONFIG_UNSAVED));

    uint8_t p[47];
    for (int i = 0; i < 5; i++) {
        sim_packet(&dev, &post, 1, p);
        p[20] ^= 0x10;
        dl_link_from_lidar(&L, p, sizeof(p), now);
        sim_packet(&dev, &post, 1, p);
        dl_link_from_lidar(&L, p, sizeof(p), now);
    }
    dl_link_get_status(&L, &s, now);
    CHECK(s.lidar_errors == 5);
    CHECK(set_lidar(DL_LIDAR_LD19, -70, now) == DL_RESULT_OK);
    dl_link_get_status(&L, &s, now);
    CHECK(s.lidar_errors == 5 && L.lidar.packets == 0 && !dl_link_lidar_port(&L).power);
}

/* ---- the servo's supply ---- */

/* The phone hears of every overload within one tick of the clock, however short it
 * was, and sees it in every STATUS until two seconds after its end. */
static void test_servo_fault(void)
{
    uint8_t out[256];
    size_t n;
    dl_status_t s;
    dl_board_state_t b = {.sensor_power = true};
    uint32_t begin = 0; /* of the next overload */
    uint32_t end = 0;
    uint32_t last_low = 0;
    uint32_t last_status = 0;
    unsigned faults = 0;
    unsigned at_once = 0;
    bool latched = false;
    setup(0);
    fc_heartbeat(1, true, 0);
    dl_link_phone(&L, DL_CHR_STATUS);
    rnd_seed(11);
    for (uint32_t now = 0; now < 900000; now += 10) {
        if (now == end) {
            begin = now + 10 * (1 + rnd_below(rnd_below(2) ? 30 : 900));
            end = begin + 10 * (1 + rnd_below(rnd_below(3) ? 3 : 700));
        }
        const bool low = now >= begin;
        const bool began = low && !b.servo_rail_fault;
        b.servo_rail_fault = low;
        faults += began;
        last_low = low ? now : last_low;
        latched = latched && now - last_low < 2000;
        if (now % 100 == 0) {
            all_grids(1000, now);
        }
        dl_link_set_board(&L, &b, now);
        dl_link_poll(&L, now);
        bool sent = false;
        while (dl_link_to_phone(&L, now, out, 244, &n) == DL_CHR_STATUS) {
            memcpy(&s, out, n);
            const bool expect = latched || low;
            CHECK(((s.flags & DL_FLAG_SERVO_FAULT) != 0) == expect);
            CHECK(s.fault_code == (expect ? 8 : 0) && s.servo_faults == faults);
            sent = true;
        }
        if (began && !latched) {
            CHECK(sent);
            at_once++;
        }
        last_status = sent ? now : last_status;
        CHECK(now - last_status < DL_STATUS_MS);
        latched = latched || low;
    }
    CHECK(faults > 100 && at_once > 50 && at_once < faults);
    printf("servo: %u overloads, %u reported outside the usual rhythm\n", faults, at_once);

    /* a stalled servo keeps the LiDAR from starting */
    setup(0);
    CHECK(set_lidar(DL_LIDAR_STL27L, -70, 0) == DL_RESULT_OK);
    b.servo_rail_fault = true;
    for (uint32_t now = 0; now <= 12000; now += 10) {
        b.servo_rail_fault = now < 10000;
        dl_link_set_board(&L, &b, now);
        dl_link_poll(&L, now);
        CHECK(dl_link_lidar_port(&L).power == (now >= 9990 + DL_SERVO_LATCH_MS));
    }
}

/* ---- laptop on Wi-Fi ---- */

static unsigned tapped;

static void tap(void *ctx, const uint8_t *frame, uint16_t len)
{
    CHECK(ctx == &tapped && frame[0] == 0xFD && len > 12);
    tapped++;
}

static void test_monitor(void)
{
    setup(0);
    uint8_t d[128];
    size_t n = heartbeat(d, 254, 190, 8, false);
    n += heartbeat(d + n, 255, 190, 8, false); /* a laptop with the wrong id */
    n += heartbeat(d + n, 254, 190, 8, false);
    dl_link_from_monitor(&L, d, n, 1000);
    tx_len = 0;
    drain_uart();
    CHECK(tx_len == 2 && tx[0].sysid == 254 && tx[1].sysid == 254);
    for (uint32_t now = 1000; now < 9000; now += 100) {
        dl_status_t s;
        const bool told = now < 1000 + DL_LAPTOP_ID_MS;
        dl_link_get_status(&L, &s, now);
        CHECK(((s.flags & DL_FLAG_LAPTOP_ID) != 0) == told);
        const dl_monitor_t m = dl_link_monitor(&L, now);
        CHECK(m.passed == 2 && m.dropped == 1 && m.as_phone == told);
    }
    dl_link_set_tap(&L, tap, &tapped);
    fc_heartbeat(1, false, 0);
    CHECK(tapped == 1);
    dl_link_set_tap(&L, NULL, NULL);
    fc_heartbeat(1, false, 0);
    CHECK(tapped == 1);
}

/* Does one frame from a laptop reach the flight controller? */
static bool passes(uint32_t msgid, const uint8_t *payload, uint8_t len, uint8_t sysid, bool v1)
{
    static uint32_t now = 100000;
    uint8_t f[300];
    size_t n = fc_frame(f, sysid, 190, msgid, payload, len);
    if (v1) {
        const uint8_t head[6] = {0xFE, len, f[4], sysid, 190, (uint8_t)msgid};
        memmove(f + 6, f + 10, len);
        memcpy(f, head, 6);
        uint16_t crc = dl_crc_update(DL_CRC_INIT, f + 1, len + 5u);
        crc = dl_crc_update(crc, &dl_msg_find(msgid)->crc_extra, 1);
        f[6 + len] = (uint8_t)crc;
        f[7 + len] = (uint8_t)(crc >> 8);
        n = len + 8u;
    }
    now += DL_LAPTOP_WINDOW_MS;
    const dl_monitor_t before = dl_link_monitor(&L, now);
    dl_link_from_monitor(&L, f, n, now);
    const dl_monitor_t after = dl_link_monitor(&L, now);
    tx_len = 0;
    drain_uart();
    CHECK(tx_len <= 1 && after.passed == before.passed + tx_len);
    CHECK(after.dropped == before.dropped + 1 - tx_len);
    if (tx_len == 1) {
        CHECK(tx[0].msgid == msgid && tx[0].sysid == sysid);
        CHECK(memcmp(tx[0].payload, payload, tx[0].len) == 0);
    }
    return tx_len == 1;
}

static bool command_passes(uint32_t msgid, float base, float mode, uint16_t command, bool v1)
{
    uint8_t p[35] = {0};
    memcpy(p, &base, 4);
    memcpy(p + 4, &mode, 4);
    p[28] = (uint8_t)command;
    p[29] = (uint8_t)(command >> 8);
    p[30] = p[31] = 1; /* addressed to the flight controller */
    return passes(msgid, p, msgid == 75 ? 35 : 33, 254, v1);
}

static bool set_mode_passes(uint8_t base, uint32_t mode, bool v1)
{
    const uint8_t p[6] = {(uint8_t)mode, (uint8_t)(mode >> 8), (uint8_t)(mode >> 16),
                          (uint8_t)(mode >> 24), 1, base};
    return passes(11, p, 6, 254, v1);
}

/* What a laptop may send to a flying drone: ArduPilot would obey anything. */
static void test_monitor_filter(void)
{
    enum { HEART = 0, SET_MODE = 11, PARAM_READ = 20, PARAM_LIST = 21, STREAM = 66,
           CMD_INT = 75, CMD_LONG = 76, ARM_DISARM = 400, DO_SET_MODE = 176, INTERVAL = 511 };
    uint8_t p[255];
    for (int phone = 0; phone < 2; phone++) {
        setup(0);
        if (phone) {
            uint8_t f[32];
            dl_link_from_phone(&L, f, heartbeat(f, 255, 190, 8, false), 0);
            drain_uart();
        }
        /* every message there is, with random contents and every kind of sender */
        unsigned passed = 0;
        for (uint16_t i = 0; i < dl_msg_table_len; i++) {
            const uint32_t id = dl_msg_table[i].id;
            for (int k = 0; k < 4; k++) {
                for (size_t b = 0; b < sizeof(p); b++) {
                    p[b] = (uint8_t)rnd_below(256);
                }
                const uint8_t len = id == HEART        ? 9
                                    : id == PARAM_READ ? 20
                                    : id == PARAM_LIST ? 2
                                    : id == STREAM || id == SET_MODE ? 6
                                    : id == CMD_INT    ? 35
                                    : id == CMD_LONG   ? 33
                                                       : (uint8_t)(1 + rnd_below(255));
                if (id == CMD_INT || id == CMD_LONG) {
                    p[28] = (uint8_t)ARM_DISARM;
                    p[29] = ARM_DISARM >> 8;
                }
                if (id == SET_MODE) {
                    p[0] = 4; /* GUIDED */
                    p[1] = p[2] = p[3] = 0;
                }
                const bool good = id == HEART || id == PARAM_READ || id == PARAM_LIST ||
                                  (id == STREAM && !phone);
                CHECK(passes(id, p, len, 254, false) == good);
                CHECK(passes(id, p, len, 77, false) == good);
                CHECK(!passes(id, p, len, 255, false));
                CHECK(!passes(id, p, 200, 254, false)); /* far longer than it can be */
                passed += good;
            }
        }
        CHECK(passed == (phone ? 12 : 16));
        for (int v1 = 0; v1 < 2; v1++) {
            /* modes: only LAND and BRAKE, and only as ArduPilot's own mode numbers */
            for (uint32_t mode = 0; mode < 600; mode++) {
                const bool calm = mode == 9 || mode == 17;
                CHECK(set_mode_passes(1, mode, v1) == calm);
                CHECK(set_mode_passes(0x81, mode, v1) == calm);
                CHECK(!set_mode_passes(0x80, mode, v1)); /* 128 with mode 1 stops the motors */
                CHECK(command_passes(CMD_LONG, 1, (float)mode, DO_SET_MODE, v1) == calm);
                CHECK(command_passes(CMD_INT, 1, (float)mode, DO_SET_MODE, v1) == calm);
                CHECK(!command_passes(CMD_LONG, 128, (float)mode, DO_SET_MODE, v1));
            }
            CHECK(!set_mode_passes(1, 9u << 8, v1) && !set_mode_passes(1, 9u | 1u << 31, v1));
            const float odd[] = {NAN, INFINITY, -INFINITY, -9.0f, 9.5f, 8.99f, 265.0f, 1e30f, -0.5f};
            for (size_t i = 0; i < sizeof(odd) / sizeof(odd[0]); i++) {
                CHECK(!command_passes(CMD_LONG, 1, odd[i], DO_SET_MODE, v1));
                CHECK(odd[i] == 9.5f || odd[i] == 8.99f || odd[i] == 265.0f || /* these are odd */
                      !command_passes(CMD_LONG, odd[i], 9, DO_SET_MODE, v1));
            }
            /* no other command at all; 21196 is the number that forces a disarm */
            unsigned commands = 0;
            for (uint32_t c = 0; c < 65536; c += c < 700 ? 1 : 61) {
                commands += command_passes(c & 1 ? CMD_LONG : CMD_INT, 1, 9, (uint16_t)c, v1);
            }
            CHECK(commands == (phone ? 1u : 2u));
            CHECK(!command_passes(CMD_LONG, 0, 21196, ARM_DISARM, v1));
            CHECK(command_passes(CMD_LONG, 30, 40000, INTERVAL, v1) == !phone);
            CHECK(command_passes(CMD_INT, 30, 40000, INTERVAL, v1) == !phone);
        }
    }
    /* a message this version does not know */
    setup(0);
    uint8_t f[32];
    size_t n = heartbeat(f, 254, 190, 8, false);
    f[8] = 0xEE;
    f[9] = 0xEE;
    dl_link_from_monitor(&L, f, n, 0);
    tx_len = 0;
    drain_uart();
    CHECK(tx_len == 0 && dl_link_monitor(&L, 0).passed == 0);
}

/* A laptop that sends as fast as Wi-Fi allows must not delay anything else. */
static void test_monitor_flood(void)
{
    setup(0);
    uint8_t burst[1400];
    size_t n = 0;
    unsigned in_burst = 0;
    while (n + 21 <= sizeof(burst)) {
        n += heartbeat(burst + n, 254, 190, 8, false);
        in_burst++;
    }
    tx_len = 0;
    uint32_t sent = 0;
    for (uint32_t now = 0; now < 5000; now++) {
        dl_link_from_monitor(&L, burst, n, now);
        sent += in_burst;
        if (now % 10 == 0) {
            if (now % 100 == 0) {
                all_grids(1500, now);
            }
            dl_link_poll(&L, now);
        }
        uint8_t out[DL_MAV_MAX_FRAME];
        const size_t len = dl_link_to_fc(&L, out, sizeof(out)); /* one frame per ms = 1000/s */
        if (len > 0) {
            dl_parser_t ps;
            dl_parser_init(&ps);
            dl_parser_feed(&ps, out, len, 0, on_tx, NULL);
        }
    }
    unsigned laptop = 0;
    unsigned obstacle = 0;
    unsigned bridge = 0;
    for (unsigned i = 0; i < tx_len; i++) {
        laptop += tx[i].sysid == 254;
        bridge += tx[i].msgid == 0 && tx[i].sysid != 254;
        obstacle += tx[i].msgid == DL_MSGID_OBSTACLE_DISTANCE_3D;
    }
    CHECK(laptop <= 5000 / DL_LAPTOP_WINDOW_MS * DL_LAPTOP_BURST && laptop > 200);
    CHECK(bridge == 5 && L.obstacle_unsent == 0 && obstacle >= L.obstacle_sets * 6);
    CHECK(L.obstacle_sets >= 100);
    const dl_monitor_t m = dl_link_monitor(&L, 5000);
    CHECK(m.passed + m.dropped == sent);
    printf("flood: %u of %u laptop frames passed in 5 s, %u obstacle frames, none late\n", laptop,
           (unsigned)sent, obstacle);
}

/* ---- LED ---- */

static void test_led(void)
{
    const uint16_t ready = DL_FLAG_PHONE_READY | DL_FLAG_FC_HEARD;
    for (uint32_t t = 0; t < 5000; t += 10) {
        CHECK(dl_led_rgb(ready, 0, t) == DL_LED_GREEN);
        CHECK(dl_led_rgb(DL_FLAG_PHONE_READY, 0, t) == (DL_LED_RED | DL_LED_GREEN));
        CHECK(dl_led_single(ready, 0, t));
    }
    /* count the flashes in ten seconds: slow and fast blue */
    unsigned slow = 0;
    unsigned fast = 0;
    unsigned slow1 = 0;
    for (uint32_t t = 0; t < 10000; t += 10) {
        slow += dl_led_rgb(0, 0, t) == DL_LED_BLUE && (t == 0 || dl_led_rgb(0, 0, t - 10) == 0);
        fast += dl_led_rgb(DL_FLAG_PAIRING_OPEN, 0, t) == DL_LED_BLUE &&
                (t == 0 || dl_led_rgb(DL_FLAG_PAIRING_OPEN, 0, t - 10) == 0);
        slow1 += dl_led_single(0, 0, t) && (t == 0 || !dl_led_single(0, 0, t - 10));
    }
    CHECK(slow == 10 && fast == 50 && slow1 == 10);
    /* n red flashes per round, in between the normal colour */
    for (uint8_t code = 1; code <= 11; code++) {
        const uint32_t round = code * 500u + 3000u;
        const uint32_t round1 = code * 500u + 2500u;
        unsigned red = 0;
        unsigned green = 0;
        unsigned flashes = 0;
        unsigned longest = 0;
        unsigned on = 0;
        for (uint32_t t = 0; t < round; t += 10) {
            const uint8_t c = dl_led_rgb(ready, code, t);
            red += c == DL_LED_RED && dl_led_rgb(ready, code, t - 10u) != DL_LED_RED && t > 0;
            green += c == DL_LED_GREEN;
        }
        for (uint32_t t = 0; t < round1; t += 10) {
            on = dl_led_single(ready, code, t) ? on + 1 : 0;
            flashes += on == 1;
            longest = on > longest ? on : longest;
        }
        CHECK(red == code && green == 200);
        CHECK(flashes == code + 1u && longest == 100); /* one long flash, then the count */
    }
}

static void test_fault_codes(void)
{
    const struct {
        bool rail5, rail3;
        uint8_t dead; /* sensor that never answers, 255 = none */
        uint8_t code;
    } cases[] = {{false, false, 255, 0}, {true, true, 2, 8}, {false, true, 2, 9},
                 {false, false, 0, 1},   {false, false, 3, 4}, {false, false, 6, 7},
                 {false, false, 7, 10}};
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        dl_status_t s;
        setup(0);
        const dl_op_mount_t m = {7, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 0, 0, 0, 0, 0, 0};
        CHECK(config(DL_OP_MOUNT, 0, &m, sizeof(m), 0) == DL_RESULT_OK);
        const dl_board_state_t b = {.pairing_open = true, .sensor_power = true,
                                    .sensor_rail_fault = cases[i].rail3,
                                    .servo_rail_fault = cases[i].rail5, .wifi_on = true,
                                    .ble_phy = 2, .ble_payload = 182, .ble_interval = 12};
        const uint32_t now = DL_SENSOR_START_MS + 100;
        dl_link_set_board(&L, &b, now);
        for (uint8_t k = 0; k < 8; k++) {
            if (k != cases[i].dead) {
                grid(k, 1000, now);
            }
        }
        dl_link_get_status(&L, &s, now);
        CHECK(s.fault_code == cases[i].code);
        CHECK((s.flags & DL_FLAG_PAIRING_OPEN) && (s.flags & DL_FLAG_WIFI_ON));
        CHECK(s.ble_payload == 182 && s.ble_interval == 12 && s.ble_phy == 2);
    }
}

int main(void)
{
    test_heartbeat_rule();
    test_injection();
    test_taking_turns();
    test_set_frames();
    test_set_rhythm();
    test_ground_points();
    test_hold_until_all_sensors_work();
    test_cycle_timing();
    test_phone_side();
    test_false_start_from_phone();
    test_config();
    test_learning_and_saving();
    test_without_lidar();
    test_lidar_frames();
    test_full_sets();
    test_hold_for_lidar();
    test_no_ring();
    test_lidar_below_the_centre();
    test_scan();
    test_lidar_settings();
    test_servo_fault();
    test_monitor();
    test_monitor_filter();
    test_monitor_flood();
    test_led();
    test_fault_codes();
    return test_result("test_link");
}
