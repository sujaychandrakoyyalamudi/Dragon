/* Settings: storage round trips and every CONFIG command. */
#include "dl_config.h"
#include "test.h"

static dl_config_t cfg;
static dl_config_action_t act;

static size_t build(uint8_t *out, uint8_t op, uint8_t flags, const void *payload, uint8_t len)
{
    out[0] = op;
    out[1] = 42;
    out[2] = flags;
    out[3] = len;
    if (len > 0) {
        memcpy(out + 4, payload, len);
    }
    return 4u + len;
}

static uint8_t run_full(uint8_t op, uint8_t flags, const void *payload, uint8_t len, bool armed,
                        bool wifi)
{
    uint8_t cmd[64];
    const size_t n = build(cmd, op, flags, payload, len);
    return dl_config_command(&cfg, cmd, n, armed, wifi, &act);
}

static uint8_t run(uint8_t op, const void *payload, uint8_t len)
{
    return run_full(op, 0, payload, len, false, true);
}

static void test_storage(void)
{
    uint8_t blob[DL_CONFIG_BLOB_SIZE];
    dl_config_defaults(&cfg, DL_AIRFRAME_L);
    CHECK(dl_config_valid(&cfg));
    cfg.rate_hz = 7;
    cfg.mount[3].yaw_cdeg = -12345;
    cfg.mount[5].mask[2] = 0xA5;
    cfg.lidar = (dl_lidar_setup_t){DL_LIDAR_LD19, DL_LIDAR_INVERTED, 1, -2, 3, -4, 210, 9000, 100, 20, 4, 1};
    cfg.custom_layout = cfg.custom_lidar = 1;
    cfg.ring = 0;
    CHECK(dl_config_pack(&cfg, blob, sizeof(blob)) == sizeof(blob));
    CHECK(dl_config_pack(&cfg, blob, sizeof(blob) - 1) == 0);
    dl_config_t back;
    dl_config_defaults(&back, DL_AIRFRAME_S);
    CHECK(dl_config_unpack(&back, blob, sizeof(blob)));
    CHECK(memcmp(&back, &cfg, sizeof(cfg)) == 0);

    /* any damaged byte is noticed and leaves the settings alone */
    dl_config_t before;
    dl_config_defaults(&before, DL_AIRFRAME_S);
    for (size_t i = 0; i < sizeof(blob); i++) {
        for (int bit = 0; bit < 8; bit++) {
            blob[i] ^= (uint8_t)(1u << bit);
            back = before;
            CHECK(!dl_config_unpack(&back, blob, sizeof(blob)));
            CHECK(memcmp(&back, &before, sizeof(back)) == 0);
            blob[i] ^= (uint8_t)(1u << bit);
        }
    }
    CHECK(!dl_config_unpack(&back, blob, sizeof(blob) - 1));
    CHECK(!dl_config_unpack(&back, blob, 0));

    /* a correct checksum over impossible values is refused as well */
    cfg.rate_hz = 99;
    CHECK(dl_config_pack(&cfg, blob, sizeof(blob)) == sizeof(blob));
    CHECK(!dl_config_unpack(&back, blob, sizeof(blob)));
}

/* An update may bring other positions, because the airframe has changed. They must reach
 * boards with saved settings, except where somebody has entered his own. */
static void test_update(void)
{
    uint8_t blob[DL_CONFIG_BLOB_SIZE];
    dl_config_t now;
    dl_config_t back;
    dl_config_defaults(&now, DL_AIRFRAME_L);
    dl_config_defaults(&back, DL_AIRFRAME_S);
    for (int custom = 0; custom < 4; custom++) {
        cfg = now; /* what an older program with other positions has stored */
        cfg.ring = 0;
        cfg.custom_layout = custom & 1;
        cfg.custom_lidar = (uint8_t)(custom >> 1);
        for (int s = 0; s < 7; s++) {
            cfg.mount[s].x_mm++;
            cfg.mount[s].roll_cdeg = -4500;
            cfg.mount[s].flags = DL_MOUNT_UP;
            cfg.mount[s].mask[s] = 0x5A;
        }
        cfg.lidar.type = DL_LIDAR_LD19;
        cfg.lidar.bright = 77;
        cfg.lidar.z_mm++;
        cfg.lidar.yaw_cdeg = 9000;
        CHECK(dl_config_pack(&cfg, blob, sizeof(blob)) == sizeof(blob));
        CHECK(dl_config_unpack(&back, blob, sizeof(blob)));
        const dl_config_t *mounts = custom & 1 ? &cfg : &now;
        const dl_config_t *lidar = custom >> 1 ? &cfg : &now;
        for (int s = 0; s < 8; s++) {
            CHECK(memcmp(&back.mount[s], &mounts->mount[s], offsetof(dl_sensor_mount_t, mask)) == 0);
            CHECK(memcmp(back.mount[s].mask, cfg.mount[s].mask, 8) == 0);
        }
        CHECK(back.lidar.z_mm == lidar->lidar.z_mm && back.lidar.yaw_cdeg == lidar->lidar.yaw_cdeg);
        CHECK(back.lidar.type == DL_LIDAR_LD19 && back.lidar.bright == 77 && back.ring == 0);
        CHECK(back.custom_layout == cfg.custom_layout && back.custom_lidar == cfg.custom_lidar);
        CHECK(back.airframe == DL_AIRFRAME_L);
    }
}

/* The LiDAR is standard on both drones, the ring an option. */
static void test_what_is_fitted(void)
{
    const uint8_t airframes[2] = {DL_AIRFRAME_S, DL_AIRFRAME_L};
    for (int k = 0; k < 2; k++) {
        dl_config_defaults(&cfg, airframes[k]);
        const dl_config_t fresh = cfg;
        CHECK(cfg.ring == 1 && dl_config_fitted(&cfg) == 0x7F && cfg.lidar.type == DL_LIDAR_AUTO);
        cfg.mount[2].flags = 0;
        CHECK(dl_config_fitted(&cfg) == 0x7B);
        cfg = fresh;

        /* no ring: nothing counts as fitted, the layout stays */
        dl_op_ring_t ring = {0};
        CHECK(run(DL_OP_RING, &ring, 1) == DL_RESULT_OK && act.reload && !act.restart_lidar);
        CHECK(cfg.ring == 0 && dl_config_fitted(&cfg) == 0);
        CHECK(memcmp(cfg.mount, fresh.mount, sizeof(cfg.mount)) == 0);
        CHECK(memcmp(&cfg.lidar, &fresh.lidar, sizeof(cfg.lidar)) == 0);
        const dl_op_learn_t learn = {1, 5, 300}; /* there is nothing to learn or to start */
        CHECK(run(DL_OP_LEARN_MASKS, &learn, sizeof(learn)) == DL_RESULT_FAILED && !act.learn_start);
        const dl_op_sensors_t all = {0xFF};
        CHECK(run(DL_OP_RESTART_SENSORS, &all, 1) == DL_RESULT_FAILED && act.restart_sensors == 0);

        /* another airframe does not bring a ring along, but its LiDAR */
        const dl_op_airframe_t other = {airframes[1 - k]};
        CHECK(run(DL_OP_AIRFRAME, &other, 1) == DL_RESULT_OK && !act.restart_lidar);
        CHECK(cfg.ring == 0 && dl_config_fitted(&cfg) == 0 && cfg.lidar.type == DL_LIDAR_AUTO);
        dl_op_lidar_t li = {DL_LIDAR_NONE, 0, 1, 2, 3, 4};
        CHECK(run(DL_OP_LIDAR, &li, sizeof(li)) == DL_RESULT_OK && cfg.custom_lidar == 1);
        const dl_op_airframe_t same = {airframes[k]};
        CHECK(run(DL_OP_AIRFRAME, &same, 1) == DL_RESULT_OK && act.restart_lidar);
        CHECK(cfg.lidar.type == DL_LIDAR_AUTO && cfg.custom_lidar == 0);
        CHECK(memcmp(&cfg.lidar, &fresh.lidar, sizeof(cfg.lidar)) == 0);
        /* the type that somebody has entered stays; the built-in place is not "changed" */
        li = (dl_op_lidar_t){DL_LIDAR_LD19, fresh.lidar.flags, fresh.lidar.x_mm, fresh.lidar.y_mm,
                             fresh.lidar.z_mm, fresh.lidar.yaw_cdeg};
        CHECK(run(DL_OP_LIDAR, &li, sizeof(li)) == DL_RESULT_OK && cfg.custom_lidar == 0);
        CHECK(run(DL_OP_AIRFRAME, &same, 1) == DL_RESULT_OK && !act.restart_lidar);
        CHECK(cfg.lidar.type == DL_LIDAR_LD19 && cfg.ring == 0);

        ring.fitted = 2;
        CHECK(run(DL_OP_RING, &ring, 1) == DL_RESULT_BAD_VALUE && cfg.ring == 0);
        CHECK(run(DL_OP_RING, NULL, 0) == DL_RESULT_BAD_LENGTH && cfg.ring == 0);
        ring.fitted = 1;
        CHECK(run(DL_OP_RING, &ring, 1) == DL_RESULT_OK && act.reload);
        cfg.lidar.type = DL_LIDAR_AUTO;
        CHECK(memcmp(&cfg, &fresh, sizeof(cfg)) == 0);
    }
}

static void test_commands(void)
{
    dl_config_defaults(&cfg, DL_AIRFRAME_S);
    const dl_config_t original = cfg;

    CHECK(run(DL_OP_NOP, NULL, 0) == DL_RESULT_OK && !act.reload && !act.save);
    CHECK(run(DL_OP_SAVE, NULL, 0) == DL_RESULT_OK && act.save);
    CHECK(run_full(DL_OP_NOP, DL_CMD_SAVE, NULL, 0, false, true) == DL_RESULT_OK && act.save);

    /* wrong sizes and codes */
    uint8_t cmd[64] = {DL_OP_NOP, 1, 0, 0};
    CHECK(dl_config_command(&cfg, cmd, 0, false, true, &act) == DL_RESULT_BAD_LENGTH);
    CHECK(dl_config_command(&cfg, cmd, 3, false, true, &act) == DL_RESULT_BAD_LENGTH);
    CHECK(dl_config_command(&cfg, cmd, 5, false, true, &act) == DL_RESULT_BAD_LENGTH);
    CHECK(dl_config_command(&cfg, cmd, 64, false, true, &act) == DL_RESULT_BAD_LENGTH);
    cmd[3] = 1;
    CHECK(dl_config_command(&cfg, cmd, 4, false, true, &act) == DL_RESULT_BAD_LENGTH);
    CHECK(run(99, NULL, 0) == DL_RESULT_UNKNOWN_OP);

    /* RANGING */
    dl_op_ranging_t r = {1, 15, 150, 3000};
    CHECK(run(DL_OP_RANGING, &r, sizeof(r)) == DL_RESULT_OK && act.reload);
    CHECK(cfg.ranging_on == 1 && cfg.rate_hz == 15 && cfg.min_mm == 150 && cfg.max_mm == 3000);
    r = (dl_op_ranging_t){0, 0, 0, 0}; /* zeros keep the old values */
    CHECK(run(DL_OP_RANGING, &r, sizeof(r)) == DL_RESULT_OK);
    CHECK(cfg.ranging_on == 0 && cfg.rate_hz == 15 && cfg.min_mm == 150 && cfg.max_mm == 3000);
    const dl_op_ranging_t bad_ranging[] = {{2, 10, 0, 0}, {1, 16, 0, 0}, {1, 10, 10, 0},
                                           {1, 10, 0, 5000}, {1, 10, 900, 600}};
    for (size_t i = 0; i < 5; i++) {
        const dl_config_t was = cfg;
        CHECK(run(DL_OP_RANGING, &bad_ranging[i], sizeof(r)) == DL_RESULT_BAD_VALUE);
        CHECK(memcmp(&was, &cfg, sizeof(was)) == 0);
    }

    /* MOUNT and MASK */
    dl_op_mount_t m = {3, DL_MOUNT_ENABLED | DL_MOUNT_FACES | DL_MOUNT_MIRROR, 10, -20, 30, -9000, 1500, 100};
    CHECK(run(DL_OP_MOUNT, &m, sizeof(m)) == DL_RESULT_OK && act.reload);
    CHECK(cfg.mount[3].x_mm == 10 && cfg.mount[3].y_mm == -20 && cfg.mount[3].z_mm == 30);
    CHECK(cfg.mount[3].yaw_cdeg == -9000 && cfg.mount[3].pitch_cdeg == 1500 &&
          cfg.mount[3].roll_cdeg == 100 && cfg.mount[3].flags == m.flags);
    CHECK(cfg.custom_layout == 1);
    dl_op_mount_t bad = m;
    bad.sensor = 8;
    CHECK(run(DL_OP_MOUNT, &bad, sizeof(bad)) == DL_RESULT_BAD_VALUE);
    bad = m;
    bad.flags = 0x80;
    CHECK(run(DL_OP_MOUNT, &bad, sizeof(bad)) == DL_RESULT_BAD_VALUE);
    bad = m;
    bad.yaw_cdeg = 18001;
    CHECK(run(DL_OP_MOUNT, &bad, sizeof(bad)) == DL_RESULT_BAD_VALUE);
    bad = m;
    bad.pitch_cdeg = -9001;
    CHECK(run(DL_OP_MOUNT, &bad, sizeof(bad)) == DL_RESULT_BAD_VALUE);
    bad = m;
    bad.z_mm = 1001;
    CHECK(run(DL_OP_MOUNT, &bad, sizeof(bad)) == DL_RESULT_BAD_VALUE);

    dl_op_mask_t k = {5, 0, {1, 2, 3, 4, 5, 6, 7, 8}};
    CHECK(run(DL_OP_MASK, &k, sizeof(k)) == DL_RESULT_OK);
    CHECK(memcmp(cfg.mount[5].mask, k.mask, 8) == 0);
    k.sensor = 200;
    CHECK(run(DL_OP_MASK, &k, sizeof(k)) == DL_RESULT_BAD_VALUE);

    /* AIRFRAME puts the built-in layout back */
    dl_op_airframe_t a = {'S'};
    CHECK(run(DL_OP_AIRFRAME, &a, 1) == DL_RESULT_OK && cfg.custom_layout == 0);
    CHECK(memcmp(cfg.mount, original.mount, sizeof(cfg.mount)) == 0);
    a.airframe = 'L';
    CHECK(run(DL_OP_AIRFRAME, &a, 1) == DL_RESULT_OK && cfg.airframe == 'L');
    a.airframe = 'X';
    CHECK(run(DL_OP_AIRFRAME, &a, 1) == DL_RESULT_BAD_VALUE && cfg.airframe == 'L');

    /* LEARN */
    dl_op_learn_t l = {1, 5, 300};
    CHECK(run(DL_OP_LEARN_MASKS, &l, sizeof(l)) == DL_RESULT_FAILED); /* ranging is off */
    cfg.ranging_on = 1;
    CHECK(run(DL_OP_LEARN_MASKS, &l, sizeof(l)) == DL_RESULT_OK);
    CHECK(act.learn_start && !act.learn_cancel && act.learn_seconds == 5 && act.learn_near_mm == 300);
    l.start = 0;
    CHECK(run(DL_OP_LEARN_MASKS, &l, sizeof(l)) == DL_RESULT_OK && act.learn_cancel && !act.learn_start);
    l = (dl_op_learn_t){1, 61, 300};
    CHECK(run(DL_OP_LEARN_MASKS, &l, sizeof(l)) == DL_RESULT_BAD_VALUE);
    l = (dl_op_learn_t){1, 5, 2000};
    CHECK(run(DL_OP_LEARN_MASKS, &l, sizeof(l)) == DL_RESULT_BAD_VALUE);

    /* LIDAR: which one and where */
    dl_op_lidar_t li = {DL_LIDAR_AUTO, DL_LIDAR_INVERTED, 10, -20, -70, -9000};
    CHECK(run(DL_OP_LIDAR, &li, sizeof(li)) == DL_RESULT_OK && act.restart_lidar && !act.reload);
    CHECK(cfg.lidar.type == DL_LIDAR_AUTO && cfg.lidar.flags == DL_LIDAR_INVERTED);
    CHECK(cfg.lidar.x_mm == 10 && cfg.lidar.y_mm == -20 && cfg.lidar.z_mm == -70 &&
          cfg.lidar.yaw_cdeg == -9000 && cfg.custom_layout == 0 && cfg.custom_lidar == 1);
    const dl_op_lidar_t bad_lidar[] = {{4, 0, 0, 0, 0, 0}, {1, 2, 0, 0, 0, 0}, {1, 0, 1001, 0, 0, 0},
                                       {1, 0, 0, -1001, 0, 0}, {1, 0, 0, 0, 1001, 0},
                                       {1, 0, 0, 0, 0, 18001}};
    for (size_t i = 0; i < 6; i++) {
        const dl_config_t was = cfg;
        CHECK(run(DL_OP_LIDAR, &bad_lidar[i], sizeof(li)) == DL_RESULT_BAD_VALUE);
        CHECK(!act.restart_lidar && memcmp(&was, &cfg, sizeof(was)) == 0);
    }

    /* LIDAR_FILTER: zeros select the built-in values, which depend on the LiDAR
     * and the drone */
    dl_op_lidar_filter_t f = {250, 6000, 99, 9, 4, 1};
    CHECK(run(DL_OP_LIDAR_FILTER, &f, sizeof(f)) == DL_RESULT_OK && !act.restart_lidar);
    dl_lidar_setup_t full = dl_config_lidar(&cfg, DL_LIDAR_STL27L);
    CHECK(full.min_mm == 250 && full.max_mm == 6000 && full.bright == 99 && full.dark == 9 &&
          full.min_points == 4 && full.turns == 1 && full.x_mm == 10 && full.type == DL_LIDAR_AUTO);
    f = (dl_op_lidar_filter_t){0, 0, 0, 0, 0, 0};
    CHECK(run(DL_OP_LIDAR_FILTER, &f, sizeof(f)) == DL_RESULT_OK && cfg.lidar.max_mm == 0);
    cfg.airframe = DL_AIRFRAME_S;
    full = dl_config_lidar(&cfg, DL_LIDAR_STL27L);
    CHECK(full.min_mm == 200 && full.max_mm == 25000 && full.bright == 30 && full.dark == 10 &&
          full.min_points == 3 && full.turns == 2);
    full = dl_config_lidar(&cfg, DL_LIDAR_LD19);
    CHECK(full.min_mm == 200 && full.max_mm == 12000 && full.bright == 220 && full.dark == 15 &&
          full.min_points == 2 && full.turns == 2);
    cfg.airframe = DL_AIRFRAME_L;
    CHECK(dl_config_lidar(&cfg, DL_LIDAR_LD19).min_mm == 320);
    const dl_op_lidar_filter_t bad_filter[] = {{19, 0, 0, 0, 0, 0},  {2001, 0, 0, 0, 0, 0},
                                               {0, 2499, 0, 0, 0, 0}, {0, 40001, 0, 0, 0, 0},
                                               {0, 0, 0, 0, 16, 0},  {0, 0, 0, 0, 0, 3}};
    for (size_t i = 0; i < 6; i++) {
        CHECK(run(DL_OP_LIDAR_FILTER, &bad_filter[i], sizeof(f)) == DL_RESULT_BAD_VALUE);
    }

    /* another airframe: the LiDAR goes to its built-in place, all else stays */
    f = (dl_op_lidar_filter_t){0, 0, 50, 0, 0, 0};
    CHECK(run(DL_OP_LIDAR_FILTER, &f, sizeof(f)) == DL_RESULT_OK);
    a.airframe = 'S';
    CHECK(run(DL_OP_AIRFRAME, &a, 1) == DL_RESULT_OK);
    CHECK(cfg.lidar.type == DL_LIDAR_AUTO && cfg.lidar.bright == 50);
    CHECK(cfg.lidar.flags == original.lidar.flags && cfg.lidar.x_mm == original.lidar.x_mm &&
          cfg.lidar.z_mm == original.lidar.z_mm && cfg.lidar.yaw_cdeg == original.lidar.yaw_cdeg);

    /* RESTART, WIFI */
    dl_op_sensors_t s = {0x05};
    CHECK(run(DL_OP_RESTART_SENSORS, &s, 1) == DL_RESULT_OK && act.restart_sensors == 0x05);
    dl_op_wifi_t w = {1};
    CHECK(run(DL_OP_WIFI, &w, 1) == DL_RESULT_OK && act.wifi_change && act.wifi_on);
    CHECK(run_full(DL_OP_WIFI, 0, &w, 1, false, false) == DL_RESULT_UNSUPPORTED && !act.wifi_change);
    w.enable = 7;
    CHECK(run(DL_OP_WIFI, &w, 1) == DL_RESULT_BAD_VALUE);
}

/* With the motors armed nothing may blind the sensors, write flash or start the
 * second radio. */
static void test_armed(void)
{
    dl_config_defaults(&cfg, DL_AIRFRAME_S);
    const dl_config_t before = cfg;
    const dl_op_ranging_t off = {0, 0, 0, 0};
    const dl_op_mount_t m = {0, 0, 0, 0, 0, 0, 0, 0};
    const dl_op_mask_t k = {0, 0, {255, 255, 255, 255, 255, 255, 255, 255}};
    const dl_op_airframe_t a = {'L'};
    const dl_op_learn_t learn = {1, 5, 0};
    const dl_op_learn_t stop = {0, 0, 0};
    const dl_op_sensors_t s = {0x7F};
    const dl_op_wifi_t on = {1};
    const dl_op_wifi_t wifi_off = {0};
    const dl_op_lidar_t li = {DL_LIDAR_NONE, 0, 0, 0, 0, 0};
    const dl_op_lidar_filter_t f = {0, 3000, 255, 255, 15, 2};
    const dl_op_ring_t no_ring = {0};
    CHECK(run_full(DL_OP_RING, 0, &no_ring, sizeof(no_ring), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_RANGING, 0, &off, sizeof(off), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_MOUNT, 0, &m, sizeof(m), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_MASK, 0, &k, sizeof(k), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_AIRFRAME, 0, &a, sizeof(a), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_LEARN_MASKS, 0, &learn, sizeof(learn), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_RESTART_SENSORS, 0, &s, sizeof(s), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_WIFI, 0, &on, sizeof(on), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_LIDAR, 0, &li, sizeof(li), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_LIDAR_FILTER, 0, &f, sizeof(f), true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_SAVE, 0, NULL, 0, true, true) == DL_RESULT_ARMED);
    CHECK(run_full(DL_OP_NOP, DL_CMD_SAVE, NULL, 0, true, true) == DL_RESULT_ARMED);
    CHECK(!act.save && !act.reload && !act.wifi_change && act.restart_sensors == 0 && !act.restart_lidar);
    CHECK(memcmp(&before, &cfg, sizeof(cfg)) == 0);
    CHECK(run_full(DL_OP_NOP, 0, NULL, 0, true, true) == DL_RESULT_OK);
    CHECK(run_full(DL_OP_WIFI, 0, &wifi_off, sizeof(wifi_off), true, true) == DL_RESULT_OK);
    CHECK(run_full(DL_OP_LEARN_MASKS, 0, &stop, sizeof(stop), true, true) == DL_RESULT_OK);
}

/* Random bytes: settings stay valid, a refused command changes nothing. */
static void test_fuzz(void)
{
    dl_config_defaults(&cfg, DL_AIRFRAME_S);
    unsigned accepted = 0;
    for (uint32_t i = 0; i < 300000; i++) {
        uint8_t cmd[24];
        rnd_seed(i + 1);
        for (size_t k = 0; k < sizeof(cmd); k++) {
            cmd[k] = (uint8_t)(rnd_below(3) ? rnd_below(16) : rnd());
        }
        size_t len = rnd_below(sizeof(cmd) + 1);
        if (rnd_below(4) != 0) { /* mostly well-formed headers */
            const uint8_t sizes[12] = {0, 0, 6, 1, 14, 10, 4, 1, 1, 10, 8, 1};
            cmd[0] = (uint8_t)rnd_below(12);
            cmd[3] = sizes[cmd[0]];
            len = 4u + cmd[3];
        }
        const dl_config_t was = cfg;
        const bool armed = rnd_below(2) != 0;
        const uint8_t result = dl_config_command(&cfg, cmd, len, armed, true, &act);
        CHECK(result <= DL_RESULT_FAILED);
        CHECK(dl_config_valid(&cfg));
        if (result != DL_RESULT_OK || armed) {
            CHECK(memcmp(&was, &cfg, sizeof(was)) == 0);
        }
        if (result != DL_RESULT_OK) {
            CHECK(!act.reload && !act.save && !act.learn_start && !act.wifi_change && !act.restart_lidar);
        }
        accepted += result == DL_RESULT_OK;
    }
    CHECK(accepted > 10000);
}

int main(void)
{
    test_storage();
    test_update();
    test_what_is_fitted();
    test_commands();
    test_armed();
    test_fuzz();
    return test_result("test_config");
}
