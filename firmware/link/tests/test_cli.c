/* The console's text commands: what they change, what they print, what they refuse. */
#include "dl_cli.h"
#include "lidar_sim.h"
#include "test.h"

#include <math.h>

static dl_link_t L;
static char text[8192]; /* what the last command printed */

static void setup(void)
{
    static const dl_identity_t identity = {DL_BOARD_HOST, true, false, {0xAB, 0xCD}, "test"};
    dl_config_t cfg;
    dl_config_defaults(&cfg, DL_AIRFRAME_S);
    dl_link_init(&L, &cfg, &identity, NULL, 0);
}

static dl_cli_result_t run_at(uint32_t now, const char *line)
{
    char copy[256];
    char *argv[24];
    int argc = 0;
    snprintf(copy, sizeof(copy), "%s", line);
    for (char *w = strtok(copy, " "); w != NULL && argc < 24; w = strtok(NULL, " ")) {
        argv[argc++] = w;
    }
    memset(text, 0, sizeof(text));
    FILE *out = fmemopen(text, sizeof(text) - 1, "w");
    const dl_cli_result_t r = dl_cli_run(&L, argc, argv, now, out);
    fclose(out);
    return r;
}

static dl_cli_result_t run(const char *line)
{
    return run_at(1000, line);
}

static bool prints(const char *part)
{
    const bool found = strstr(text, part) != NULL;
    if (!found) {
        printf("missing \"%s\" in:\n%s\n", part, text);
    }
    return found;
}

static dl_config_t config(void)
{
    dl_config_t c;
    dl_link_get_config(&L, &c);
    return c;
}

static void test_settings(void)
{
    setup();
    CHECK(run("ranging off") == DL_CLI_OK && !config().ranging_on && prints("save"));
    CHECK(run("ranging on") == DL_CLI_OK && config().ranging_on);
    CHECK(run("ranging rate 12") == DL_CLI_OK && config().rate_hz == 12);
    CHECK(run("ranging limits 60 3000") == DL_CLI_OK && config().min_mm == 60 &&
          config().max_mm == 3000 && config().rate_hz == 12 && config().ranging_on);
    CHECK(run("ranging") == DL_CLI_OK && prints("on, 12 per second, from 60 to 3000 mm"));
    CHECK(run("ranging restart") == DL_CLI_OK && dl_link_take_todo(&L).restart_sensors == 0xFF);
    CHECK(run("ranging restart 3") == DL_CLI_OK && dl_link_take_todo(&L).restart_sensors == 8);

    CHECK(run("layout l") == DL_CLI_OK && config().airframe == 'L' && !config().custom_layout);
    CHECK(run("layout") == DL_CLI_OK && prints("airframe L, built-in table\n"));
    CHECK(strstr(text, "upside down") == NULL);
    CHECK(run("layout s") == DL_CLI_OK && run("layout") == DL_CLI_OK &&
          prints(" 5  ring    82  -103   -16     -60.0    0.0    0.0"));
    CHECK(run("layout turn 5 off") == DL_CLI_OK && !(config().mount[5].flags & DL_MOUNT_TURNED));
    CHECK(run("layout turn 5 on") == DL_CLI_OK && (config().mount[5].flags & DL_MOUNT_TURNED));
    CHECK(run("layout use 5 up") == DL_CLI_OK && /* the board still hangs the same way */
          config().mount[5].flags == (DL_MOUNT_ENABLED | DL_MOUNT_UP | DL_MOUNT_TURNED));
    CHECK(run("layout") == DL_CLI_OK && prints("0000000000000000  upside down\n"));
    CHECK(run("layout l") == DL_CLI_OK);
    CHECK(run("layout set 2 -10 20 -30 240 -5.25 90") == DL_CLI_OK);
    dl_sensor_mount_t m = config().mount[2];
    CHECK(m.x_mm == -10 && m.y_mm == 20 && m.z_mm == -30 && m.yaw_cdeg == -12000 &&
          m.pitch_cdeg == -525 && m.roll_cdeg == 9000 && config().custom_layout);
    CHECK(m.flags == (DL_MOUNT_ENABLED | DL_MOUNT_FACES));
    CHECK(run("layout set 2 1 2 3 45") == DL_CLI_OK && config().mount[2].pitch_cdeg == 0);
    CHECK(run("layout use 2 up") == DL_CLI_OK &&
          config().mount[2].flags == (DL_MOUNT_ENABLED | DL_MOUNT_UP));
    CHECK(run("layout mirror 2 on") == DL_CLI_OK && (config().mount[2].flags & DL_MOUNT_MIRROR));
    CHECK(run("layout use 2 ring") == DL_CLI_OK && config().mount[2].x_mm == 1 &&
          config().mount[2].flags == (DL_MOUNT_ENABLED | DL_MOUNT_FACES | DL_MOUNT_MIRROR));
    CHECK(run("layout") == DL_CLI_OK && prints("mirrored") && prints("changed table"));
    CHECK(run("layout mirror 2 off") == DL_CLI_OK && !(config().mount[2].flags & DL_MOUNT_MIRROR));
    CHECK(run("layout use 2 off") == DL_CLI_OK && config().mount[2].flags == 0);
    CHECK(run("layout") == DL_CLI_OK && prints(" 2  off"));
    CHECK(run("layout mask 5 0102030405060708") == DL_CLI_OK && config().mount[5].mask[0] == 1 &&
          config().mount[5].mask[7] == 8);
    CHECK(run("layout") == DL_CLI_OK && prints("0102030405060708"));
    CHECK(run("layout mask 5 none") == DL_CLI_OK && config().mount[5].mask[7] == 0);
    dl_status_t s;
    CHECK(run("layout learn 5") == DL_CLI_OK);
    dl_link_get_status(&L, &s, 1000);
    CHECK(s.learn_state == DL_LEARN_RUNNING);
    CHECK(run("layout learn stop") == DL_CLI_OK);
    dl_link_get_status(&L, &s, 1000);
    CHECK(s.learn_state == DL_LEARN_CANCELLED);
    CHECK(run("layout learn") == DL_CLI_OK);

    CHECK(run("lidar") == DL_CLI_OK && prints("none configured"));
    CHECK(run("lidar stl27l") == DL_CLI_OK && config().lidar.type == DL_LIDAR_STL27L);
    CHECK(run("lidar at 5 -6 -70 300") == DL_CLI_OK && config().lidar.x_mm == 5 &&
          config().lidar.y_mm == -6 && config().lidar.z_mm == -70 &&
          config().lidar.yaw_cdeg == -6000 && config().lidar.type == DL_LIDAR_STL27L);
    CHECK(run("lidar inverted on") == DL_CLI_OK && config().lidar.flags == DL_LIDAR_INVERTED);
    CHECK(run("lidar filter 40 0 2 1") == DL_CLI_OK && config().lidar.bright == 40 &&
          config().lidar.min_points == 2 && config().lidar.turns == 1);
    CHECK(run("lidar limits 250 9000") == DL_CLI_OK && config().lidar.min_mm == 250 &&
          config().lidar.max_mm == 9000 && config().lidar.bright == 40);
    CHECK(run("lidar") == DL_CLI_OK && prints("upside down") && prints("from 250 to 9000 mm") &&
          prints("bright 40, dark 10, points 2, turns 1")); /* dark: built-in value */
    CHECK(run("lidar inverted off") == DL_CLI_OK && config().lidar.flags == 0);
    CHECK(run("lidar ld19") == DL_CLI_OK && config().lidar.type == DL_LIDAR_LD19);
    CHECK(run("lidar auto") == DL_CLI_OK && config().lidar.type == DL_LIDAR_AUTO);
    CHECK(run("lidar off") == DL_CLI_OK && config().lidar.type == DL_LIDAR_NONE);

    (void)dl_link_take_todo(&L);
    CHECK(run("wifi on") == DL_CLI_OK);
    dl_todo_t todo = dl_link_take_todo(&L);
    CHECK(todo.wifi_change && todo.wifi_on && !todo.save_config);
    CHECK(run("wifi off") == DL_CLI_OK);
    todo = dl_link_take_todo(&L);
    CHECK(todo.wifi_change && !todo.wifi_on);
    CHECK(run("save") == DL_CLI_OK && dl_link_take_todo(&L).save_config);
}

static void test_mistakes(void)
{
    static const char *const usage[] = {
        "status now", "ranging maybe", "ranging rate", "ranging rate 0", "ranging rate 16",
        "ranging rate 10x", "ranging rate ten", "ranging limits 100", "ranging limits 1 -5",
        "ranging restart 8", "ranging restart 1 2", "ranging show", "ranging show 8", "layout x",
        "layout set", "layout set 1 2 3 4", "layout set 9 0 0 0 0", "layout set 1 0 0 0 361",
        "layout set 1 0 0 0 nan", "layout set 1 0 0 0 0 inf", "layout set 1 5000 0 0 0",
        "layout set 1 0 0 0 0 0 0 0", "layout set 1 1.5 0 0 0", "layout use 1", "layout use 1 down",
        "layout use 1 on", "layout mask 1 00", "layout mask 1 010203040506070g",
        "layout mask 1 01020304050607080", "layout mirror 1", "layout turn 1", "layout turn 1 180", "layout learn 61", "layout learn no",
        "lidar on", "lidar at 1 2 3", "lidar at 1 2 3 x", "lidar filter 1 2 3", "lidar filter 1 2 3 256",
        "lidar limits 1", "lidar inverted", "lidar inverted 1", "wifi", "wifi 1", "save all"};
    setup();
    const dl_config_t before = config();
    for (size_t i = 0; i < sizeof(usage) / sizeof(usage[0]); i++) {
        const bool ok = run(usage[i]) == DL_CLI_USAGE && strlen(text) > 10;
        if (!ok) {
            printf("accepted: %s\n", usage[i]);
        }
        CHECK(ok);
    }
    CHECK(run("passkey") == DL_CLI_UNKNOWN && text[0] == '\0');
    CHECK(run("") == DL_CLI_UNKNOWN);
    /* understood, but the values do not go together */
    CHECK(run("ranging limits 3000 100") == DL_CLI_REFUSED && prints("out of range"));
    CHECK(run("layout set 1 0 0 0 0 100") == DL_CLI_REFUSED);
    CHECK(run("lidar filter 1 1 200 1") == DL_CLI_REFUSED);
    CHECK(run("ranging show 1") == DL_CLI_REFUSED);
    dl_config_t after = config();
    CHECK(memcmp(&before, &after, sizeof(after)) == 0);

    /* in flight */
    const uint8_t heart[] = {0xFD, 9, 0, 0, 0, 1, 1, 0, 0, 0, 4, 0, 0, 0, 2, 3, 0x81, 4, 3};
    uint8_t f[21];
    memcpy(f, heart, 19);
    uint16_t crc = dl_crc_update(DL_CRC_INIT, f + 1, 18);
    crc = dl_crc_update(crc, &dl_msg_find(0)->crc_extra, 1);
    f[19] = (uint8_t)crc;
    f[20] = (uint8_t)(crc >> 8);
    dl_link_from_fc(&L, f, sizeof(f), 1000);
    CHECK(run("ranging off") == DL_CLI_REFUSED && prints("armed"));
    CHECK(run("save") == DL_CLI_REFUSED);
    CHECK(run("status") == DL_CLI_OK && prints("system 1, ARMED"));
    after = config();
    CHECK(memcmp(&before, &after, sizeof(after)) == 0);
}

static void test_status(void)
{
    static const struct {
        uint8_t code;
        const char *says;
    } faults[] = {{8, "servo's 5 V"}, {9, "sensors' 3.3 V"}, {1, "channel 0"}};
    for (size_t i = 0; i < sizeof(faults) / sizeof(faults[0]); i++) {
        setup();
        const uint32_t now = 40000;
        const dl_board_state_t b = {.sensor_power = true, .servo_rail_fault = faults[i].code == 8,
                                    .sensor_rail_fault = faults[i].code == 9, .wifi_on = true,
                                    .pairing_open = true};
        dl_link_set_board(&L, &b, now);
        dl_link_poll(&L, now);
        CHECK(run_at(now, "status") == DL_CLI_OK && prints(faults[i].says) && prints("0:00:40"));
        CHECK(prints("may pair now") && prints("SILENT, last heard never") && prints("Wi-Fi"));
        CHECK(prints("HELD BACK")); /* no sensor delivers */
    }
    /* the grid as a picture */
    setup();
    int16_t mm[64];
    uint8_t st[64];
    uint8_t nb[64];
    for (int z = 0; z < 64; z++) {
        mm[z] = (int16_t)(100 + 40 * z);
        st[z] = z == 9 ? 255 : 5;
        nb[z] = z != 9;
    }
    CHECK(run("layout mask 0 0100000000000000") == DL_CLI_OK);
    dl_link_grid(&L, 0, mm, st, nb, 990);
    CHECK(run("ranging show 0") == DL_CLI_OK && prints("sensor 0, 10 ms old"));
    CHECK(prints("  ###   14   18   22   26   30   34   38\n   42  ---   50"));
}

/* The check on the bench: a hand in front of the nose, then to the right of the drone. */
static void test_lidar_direction(void)
{
    static const struct {
        const char *layout;
        double x, y, yaw; /* the LiDAR's axis, and where its zero points */
    } drones[] = {{"layout s", 0.0295, 0.0039, 0}, {"layout l", 0.0149, 0, -90}};
    static const sim_thing_t hands[] = {{0.5, 0, 0, 0, 0.05, 200}, {0, 0.5, 0, 0, 0.05, 200}};
    for (int d = 0; d < 2; d++) {
        for (int h = 0; h < 2; h++) {
            setup();
            sim_lidar_t dev = sim_stl27l();
            dev.sigma_m = 0;
            dev.x_m = drones[d].x;
            dev.y_m = drones[d].y;
            dev.yaw_deg = drones[d].yaw;
            CHECK(run(drones[d].layout) == DL_CLI_OK && run("lidar stl27l") == DL_CLI_OK);
            uint32_t now = 0;
            for (; now < 4000; now += 10) {
                for (double until = dev.time_ms + 10; dev.time_ms < until;) {
                    uint8_t p[47];
                    sim_packet(&dev, &hands[h], 1, p);
                    dl_link_from_lidar(&L, p, sizeof(p), now);
                }
                dl_link_poll(&L, now);
            }
            CHECK(run_at(now, "lidar") == DL_CLI_OK && prints("nearest 0.46 m at "));
            const char *at = strstr(text, " m at ");
            const long deg = at != NULL ? strtol(at + 6, NULL, 10) : -1;
            CHECK(deg >= 0 && deg < 360 && labs((deg - 90 * h + 180) % 360 - 180) <= 2);
        }
    }
    CHECK(run_at(9000, "lidar") == DL_CLI_OK && prints("silent") && strstr(text, "nearest") == NULL);
}

/* Any words in any order: no crash, and the settings always stay valid. */
static void test_random_words(void)
{
    static const char *const words[] = {
        "status", "ranging", "layout", "lidar", "wifi", "save", "on", "off", "rate", "limits",
        "restart", "show", "set", "use", "ring", "up", "mirror", "turn", "mask", "none", "learn", "stop",
        "at", "inverted", "filter", "auto", "stl27l", "ld19", "s", "l", "0", "1", "7", "8", "-1",
        "100", "255", "3500", "65000", "99999999999999999999", "-0", "1e9", "nan", "0x10", "",
        "%s%n", "ffffffffffffffff", "90", "-90", "359.99", "-180", "180.001"};
    enum { WORDS = sizeof(words) / sizeof(words[0]) };
    unsigned done = 0;
    setup();
    for (int i = 0; i < 200000; i++) {
        char *argv[10];
        const int argc = 1 + (int)rnd_below(9);
        for (int k = 0; k < argc; k++) {
            argv[k] = (char *)(uintptr_t)words[k == 0 ? rnd_below(6) : rnd_below(WORDS)];
        }
        memset(text, 0, 64);
        FILE *out = fmemopen(text, sizeof(text) - 1, "w");
        const dl_cli_result_t r = dl_cli_run(&L, argc, argv, (uint32_t)i, out);
        fclose(out);
        const dl_config_t c = config();
        CHECK(r != DL_CLI_UNKNOWN && dl_config_valid(&c));
        done += r == DL_CLI_OK;
    }
    CHECK(done > 1000);
    /* every command has a help text, and every line of it fits a terminal */
    for (const dl_cli_command_t *k = dl_cli_commands; k->name != NULL; k++) {
        const char *line = k->help;
        while (*line != '\0') {
            const char *end = strchr(line, '\n');
            CHECK(end != NULL && end - line <= 80);
            line = end + 1;
        }
    }
}

int main(void)
{
    test_settings();
    test_mistakes();
    test_status();
    test_lidar_direction();
    test_random_words();
    return test_result("test_cli");
}
