#include "dl_cli.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NOT_SAVED "ok, active now. \"save\" keeps it over a restart.\n"

const dl_cli_command_t dl_cli_commands[] = {
    {"status", "status                         everything at a glance\n"},
    {"ranging",
     "ranging                        obstacle sensors: settings and state\n"
     "ranging on | off               switch all of them on or off\n"
     "ranging rate <1..15>           measurements per second (10 is a good value)\n"
     "ranging limits <min> <max>     ignore everything nearer or farther, in mm\n"
     "ranging restart [<0..7>]       start all sensors, or one, from scratch\n"
     "ranging show <0..7>            picture of one sensor, distances in cm\n"},
    {"ring",
     "ring                           does this drone have the ring of small sensors?\n"
     "ring on | off                  it does, or it flies without: then nothing waits\n"
     "                               for them and nothing reports them missing\n"},
    {"layout",
     "layout                         where the sensors sit and look\n"
     "layout s | l                   load the built-in table for Dragon-S or Dragon-L,\n"
     "                               its LiDAR included\n"
     "layout set <0..7> <x> <y> <z> <yaw> [<pitch> [<roll>]]\n"
     "                               one sensor: mm forward, right, down; degrees\n"
     "layout use <0..7> off | ring | up\n"
     "                               not fitted, looks around, or looks up\n"
     "layout roll <0..7> <degrees>   its board is turned about its line of sight,\n"
     "                               clockwise looking out; counter-clockwise: minus\n"
     "layout turn <0..7> on | off    its board hangs upside down (cable socket down)\n"
     "layout mirror <0..7> on | off  swap left and right of its picture\n"
     "layout mask <0..7> <16 hex digits> | none\n"
     "                               ignore zones: two digits per row of the picture\n"
     "                               from the top, lowest bit = left column\n"
     "layout learn [<seconds>]       find the zones that see the drone itself; hang it\n"
     "                               up with 1 m of free space all round first\n"
     "layout learn stop\n"},
    {"lidar",
     "lidar                          scanning LiDAR: settings and state\n"
     "lidar off | auto | stl27l | ld19\n"
     "                               which one is connected (auto tries both speeds)\n"
     "lidar at <x> <y> <z> <yaw>     its place: mm forward, right, down; degrees\n"
     "lidar inverted on | off        mounted upside down\n"
     "lidar limits <min> <max>       ignore everything nearer or farther, in mm;\n"
     "                               0 = built-in value\n"
     "lidar filter <bright> <dark> <points> <turns>\n"
     "                               noise filter, 0 = built-in value (see README)\n"},
    {"wifi", "wifi on | off                  link for a laptop, off after every power-up\n"},
    {"save", "save                           keep the current settings over a restart\n"},
    {NULL, NULL}};

/* ---- reading arguments ------------------------------------------------------- */

static bool number(const char *text, long lowest, long highest, long *value)
{
    char *end;
    const long v = strtol(text, &end, 10);
    if (end == text || *end != '\0' || v < lowest || v > highest) {
        return false;
    }
    *value = v;
    return true;
}

/* Degrees with decimals to hundredths of a degree. */
static bool angle(const char *text, int16_t *cdeg)
{
    char *end;
    const float v = strtof(text, &end);
    if (end == text || *end != '\0' || !(v >= -320.0f && v <= 320.0f)) {
        return false;
    }
    *cdeg = (int16_t)lroundf(v * 100.0f);
    return true;
}

/* A direction: 240 degrees and -120 degrees are the same. */
static bool heading(const char *text, int16_t *cdeg)
{
    char *end;
    const float v = strtof(text, &end);
    if (end == text || *end != '\0' || !(v >= -180.0f && v <= 360.0f)) {
        return false;
    }
    *cdeg = (int16_t)lroundf((v > 180.0f ? v - 360.0f : v) * 100.0f);
    return true;
}

static bool on_off(const char *text, bool *on)
{
    *on = strcmp(text, "on") == 0;
    return *on || strcmp(text, "off") == 0;
}

static bool is(const char *text, const char *word)
{
    return strcmp(text, word) == 0;
}

/* ---- sending a command --------------------------------------------------------- */

typedef struct cli {
    dl_link_t *l;
    uint32_t now_ms;
    FILE *out;
} cli_t;

static dl_cli_result_t say_result(const cli_t *c, uint8_t result, const char *good)
{
    static const char *const text[] = {
        [DL_RESULT_BAD_LENGTH] = "refused: internal error (length)",
        [DL_RESULT_UNKNOWN_OP] = "refused: this version does not know that",
        [DL_RESULT_BAD_VALUE] = "refused: a value is out of range",
        [DL_RESULT_ARMED] = "refused: not while the motors are armed",
        [DL_RESULT_UNSUPPORTED] = "refused: this board or program version cannot do it",
        [DL_RESULT_FAILED] = "failed"};
    if (result == DL_RESULT_OK) {
        fputs(good, c->out);
        return DL_CLI_OK;
    }
    fprintf(c->out, "%s\n",
            result < sizeof(text) / sizeof(text[0]) ? text[result] : "refused");
    return DL_CLI_REFUSED;
}

static dl_cli_result_t send(const cli_t *c, uint8_t opcode, const void *payload, size_t len,
                            const char *good)
{
    dl_config_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.opcode = opcode;
    cmd.length = (uint8_t)len;
    if (len > 0) {
        memcpy(&cmd.payload, payload, len);
    }
    return say_result(c,
                      dl_link_config_write(c->l, (const uint8_t *)&cmd,
                                           offsetof(dl_config_cmd_t, payload) + len, c->now_ms),
                      good);
}

/* ---- printing -------------------------------------------------------------------- */

static void print_distance(FILE *out, uint16_t mm)
{
    if (mm == 0xFFFFu) {
        fputs("nothing in range", out);
    } else {
        fprintf(out, "%.2f m", (double)mm / 1000.0);
    }
}

static void print_age(FILE *out, uint16_t ms)
{
    if (ms == 0xFFFFu) {
        fputs("never or more than a minute ago", out);
    } else {
        fprintf(out, "%u ms ago", ms);
    }
}

static const char *lidar_name(uint8_t type)
{
    return type == DL_LIDAR_STL27L ? "STL-27L" : type == DL_LIDAR_LD19 ? "LD19 or STL-19P"
         : type == DL_LIDAR_AUTO   ? "automatic, none heard yet"
                                   : "none";
}

static void print_fault(FILE *out, uint8_t code)
{
    fprintf(out, "  FAULT %u: ", code);
    if (code >= 1 && code <= 7) {
        fprintf(out, "the sensor on channel %u does not answer\n", code - 1u);
    } else if (code == 8) {
        fputs("the servo's 5 V supply is overloaded: is the cradle blocked?\n", out);
    } else if (code == 9) {
        fputs("the sensors' 3.3 V supply is overloaded: is a cable shorted?\n", out);
    } else if (code == 10) {
        fputs("the sensor on the spare channel 7 does not answer\n", out);
    } else {
        fputs("the LiDAR sends nothing (it needs the flight battery, USB does not feed it)\n", out);
    }
}

static void print_lidar(FILE *out, const dl_status_t *s)
{
    if (s->lidar_type == DL_LIDAR_NONE) {
        fputs("none configured\n", out);
        return;
    }
    fprintf(out, "%s, supply %s, ", lidar_name(s->lidar_type),
            s->flags & DL_FLAG_LIDAR_POWER ? "on" : "off");
    if (s->flags & DL_FLAG_LIDAR_OK) {
        fprintf(out, "%.1f turns/s, %u points, %u dropped as noise", s->lidar_turns / 100.0,
                s->lidar_points, s->lidar_noise);
    } else {
        fputs("silent", out);
    }
    fprintf(out, ", %lu damaged packets\n", (unsigned long)s->lidar_errors);
}

static unsigned bits(uint8_t v)
{
    unsigned n = 0;
    for (; v != 0; v = (uint8_t)(v & (v - 1u))) {
        n++;
    }
    return n;
}

static void print_sensors(FILE *out, const dl_status_t *s)
{
    if (!(s->flags & DL_FLAG_RANGING_ON)) {
        fputs("switched off\n", out);
        return;
    }
    if (s->sensors_fitted == 0) {
        fputs("no ring fitted; nearest ", out);
    } else {
        fprintf(out, "%u of %u work; nearest ", bits(s->sensors_ok & s->sensors_fitted),
                bits(s->sensors_fitted));
    }
    print_distance(out, s->nearest_mm);
    if (s->nearest_mm != 0xFFFFu) {
        fprintf(out, " at %u deg", s->nearest_deg);
    }
    if (s->sensors_fitted != 0) {
        fputs("; above ", out);
        print_distance(out, s->up_mm);
    }
    fputc('\n', out);
}

static dl_cli_result_t cmd_status(const cli_t *c)
{
    dl_status_t s;
    dl_info_t info;
    FILE *out = c->out;
    dl_link_get_status(c->l, &s, c->now_ms);
    dl_link_get_info(c->l, &info);
    const uint32_t sec = s.uptime_ms / 1000u;
    fprintf(out, "Dragon Link %u.%u.%u (%.16s), airframe %c, running for %lu:%02lu:%02lu\n",
            info.fw_major, info.fw_minor, info.fw_patch, info.build, info.airframe,
            (unsigned long)(sec / 3600u), (unsigned long)(sec / 60u % 60u),
            (unsigned long)(sec % 60u));
    if (s.fault_code != 0) {
        print_fault(out, s.fault_code);
    }
    fputs("  flight controller  ", out);
    if (s.flags & DL_FLAG_FC_HEARD) {
        fprintf(out, "connected, system %u, %s", s.fc_sysid,
                s.flags & DL_FLAG_FC_ARMED ? "ARMED" : "disarmed");
    } else {
        fputs("SILENT, last heard ", out);
        print_age(out, s.fc_age_ms);
    }
    fprintf(out, "; %lu damaged frames\n", (unsigned long)s.fc_rx_errors);

    fputs("  phone              ", out);
    if (s.flags & DL_FLAG_PHONE_READY) {
        fprintf(out, "connected, %u bytes every %.2f ms, %s; last frame ", s.ble_payload,
                s.ble_interval * 1.25, s.ble_phy == 2 ? "2M" : "1M");
        print_age(out, s.phone_age_ms);
        fputc('\n', out);
    } else {
        fprintf(out, "not connected%s\n",
                s.flags & DL_FLAG_PAIRING_OPEN ? ", a new one may pair now" : "");
    }
    fprintf(out, "                     to it %lu frames, %lu replaced by newer ones, %lu lost\n",
            (unsigned long)s.to_phone_frames, (unsigned long)s.telemetry_skipped,
            (unsigned long)s.important_lost);
    fprintf(out, "                     from it %lu frames, %lu lost, %lu damaged\n",
            (unsigned long)s.to_fc_frames, (unsigned long)s.to_fc_lost,
            (unsigned long)s.phone_rx_errors);
    fputs("  sensors            ", out);
    print_sensors(out, &s);
    fprintf(out, "                     %lu obstacle messages to the flight controller%s\n",
            (unsigned long)s.obstacle_frames,
            s.flags & DL_FLAG_PRX_HELD
                ? ", now HELD BACK: a sensor or the LiDAR is missing, so it will not arm"
            : s.sensors_fitted == 0 && s.lidar_type == DL_LIDAR_NONE
                ? "; NO SENSOR is configured, so it will not arm"
                : "");
    fputs("  LiDAR              ", out);
    print_lidar(out, &s);
    fprintf(out, "  servo supply       %u overload%s since power-up\n", s.servo_faults,
            s.servo_faults == 1 ? "" : "s");
    if (s.flags & DL_FLAG_WIFI_ON) {
        const dl_monitor_t m = dl_link_monitor(c->l, c->now_ms);
        fprintf(out, "  Wi-Fi              on; from the laptop %lu frames, %lu of them dropped\n",
                (unsigned long)(m.passed + m.dropped), (unsigned long)m.dropped);
        if (m.as_phone) {
            fputs("                     THE LAPTOP USES THE PHONE'S SYSTEM ID 255. Set it to 254 in\n"
                  "                     QGroundControl (MAVLink settings); until then all it sends\n"
                  "                     is dropped.\n",
                  out);
        }
    }
    if (s.flags & DL_FLAG_CONFIG_UNSAVED) {
        fputs("  settings           changed but not saved (\"save\" keeps them)\n", out);
    }
    return DL_CLI_OK;
}

static dl_cli_result_t show_grid(const cli_t *c, uint8_t sensor)
{
    /* what points up on a board turned clockwise by 0, 45, 90 ... degrees */
    static const char *const highest[8] = {
        "top edge",    "top left corner",     "left edge",  "bottom left corner",
        "bottom edge", "bottom right corner", "right edge", "top right corner"};
    dl_config_t cfg;
    dl_ranges_t r;
    dl_link_get_config(c->l, &cfg);
    if (!dl_link_get_ranges(c->l, sensor, &r)) {
        fprintf(c->out, "sensor %u has not delivered anything\n", sensor);
        return DL_CLI_REFUSED;
    }
    fprintf(c->out,
            "sensor %u, %lu ms old, as seen from the drone; cm, --- nothing, ??? unsure, ### masked\n",
            sensor, (unsigned long)(c->now_ms - r.time_ms));
    for (int row = 0; row < DL_ZONE_ROWS; row++) {
        for (int col = 0; col < DL_ZONE_COLS; col++) {
            const uint16_t mm = r.mm[row * DL_ZONE_COLS + col];
            if (mm == DL_MM_NO_TARGET) {
                fputs("  ---", c->out);
            } else if (mm == DL_MM_INVALID) {
                fputs("  ???", c->out);
            } else if (mm == DL_MM_MASKED) {
                fputs("  ###", c->out);
            } else {
                fprintf(c->out, "  %3u", (mm + 5u) / 10u);
            }
        }
        fputc('\n', c->out);
    }
    const dl_sensor_mount_t *m = &cfg.mount[sensor];
    const int roll = m->flags & DL_MOUNT_MIRROR ? -m->roll_cdeg : m->roll_cdeg;
    const int eighths = (roll + 36000 + 2250) / 4500 % 8;
    if (eighths != 0 && !(m->flags & DL_MOUNT_UP)) {
        fprintf(c->out, "its board is turned: the %s of this picture is the highest\n", highest[eighths]);
    }
    return DL_CLI_OK;
}

/* ---- commands ------------------------------------------------------------------------ */

static dl_cli_result_t cmd_ranging(const cli_t *c, int argc, char *const argv[])
{
    dl_config_t cfg;
    dl_link_get_config(c->l, &cfg);
    dl_op_ranging_t p = {cfg.ranging_on, 0, 0, 0};
    bool on;
    long a;
    long b;
    if (argc == 1) {
        dl_status_t s;
        dl_link_get_status(c->l, &s, c->now_ms);
        fprintf(c->out, "%s, %u per second, from %u to %u mm\n", cfg.ranging_on ? "on" : "off",
                cfg.rate_hz, cfg.min_mm, cfg.max_mm);
        print_sensors(c->out, &s);
        return DL_CLI_OK;
    }
    if (argc == 2 && on_off(argv[1], &on)) {
        p.enable = on;
    } else if (argc == 3 && is(argv[1], "rate") && number(argv[2], 1, DL_RATE_MAX_HZ, &a)) {
        p.rate_hz = (uint8_t)a;
    } else if (argc == 4 && is(argv[1], "limits") && number(argv[2], 1, 65000, &a) &&
               number(argv[3], 1, 65000, &b)) {
        p.range_min_mm = (uint16_t)a;
        p.range_max_mm = (uint16_t)b;
    } else if (argc <= 3 && is(argv[1], "restart") &&
               (argc == 2 || number(argv[2], 0, DL_SENSOR_COUNT - 1, &a))) {
        const dl_op_sensors_t r = {(uint8_t)(argc == 2 ? 0xFFu : 1u << a)};
        return send(c, DL_OP_RESTART_SENSORS, &r, sizeof(r),
                    "starting; a sensor needs about 3 s, all together about 20 s\n");
    } else if (argc == 3 && is(argv[1], "show") && number(argv[2], 0, DL_SENSOR_COUNT - 1, &a)) {
        return show_grid(c, (uint8_t)a);
    } else {
        return DL_CLI_USAGE;
    }
    return send(c, DL_OP_RANGING, &p, sizeof(p), NOT_SAVED);
}

static dl_cli_result_t cmd_ring(const cli_t *c, int argc, char *const argv[])
{
    bool on;
    if (argc == 1) {
        dl_config_t cfg;
        dl_link_get_config(c->l, &cfg);
        fputs(cfg.ring ? "fitted\n" : "not fitted\n", c->out);
        return DL_CLI_OK;
    }
    if (argc != 2 || !on_off(argv[1], &on)) {
        return DL_CLI_USAGE;
    }
    const dl_op_ring_t p = {on};
    return send(c, DL_OP_RING, &p, sizeof(p), NOT_SAVED);
}

static void print_layout(const cli_t *c, const dl_config_t *cfg)
{
    fprintf(c->out, "airframe %c, %s table%s\n", cfg->airframe,
            cfg->custom_layout ? "changed" : "built-in",
            !cfg->custom_layout && dl_layout_provisional(cfg->airframe)
                ? " (PROVISIONAL: check it against your drone)"
                : "");
    if (!cfg->ring) {
        fputs("NOT IN USE: no ring fitted (\"ring on\" if there is one)\n", c->out);
    }
    fputs(" n  use     x     y     z mm     yaw  pitch   roll deg  ignored zones\n", c->out);
    for (unsigned s = 0; s < DL_SENSOR_COUNT; s++) {
        const dl_sensor_mount_t *m = &cfg->mount[s];
        if (!(m->flags & DL_MOUNT_ENABLED)) {
            fprintf(c->out, " %u  off\n", s);
            continue;
        }
        fprintf(c->out, " %u  %-4s %5d %5d %5d     %5.1f  %5.1f  %5.1f      ", s,
                m->flags & DL_MOUNT_UP ? "up" : "ring", m->x_mm, m->y_mm, m->z_mm,
                m->yaw_cdeg / 100.0, m->pitch_cdeg / 100.0, m->roll_cdeg / 100.0);
        for (int row = 0; row < DL_ZONE_ROWS; row++) {
            fprintf(c->out, "%02x", m->mask[row]);
        }
        fputs(m->flags & DL_MOUNT_TURNED ? "  upside down" : "", c->out);
        fputs(m->flags & DL_MOUNT_MIRROR ? "  mirrored\n" : "\n", c->out);
    }
}

static bool hex_mask(const char *text, uint8_t mask[DL_ZONE_ROWS])
{
    if (is(text, "none")) {
        memset(mask, 0, DL_ZONE_ROWS);
        return true;
    }
    if (strlen(text) != 2u * DL_ZONE_ROWS ||
        strspn(text, "0123456789abcdefABCDEF") != 2u * DL_ZONE_ROWS) {
        return false;
    }
    for (int row = 0; row < DL_ZONE_ROWS; row++) {
        const char two[3] = {text[2 * row], text[2 * row + 1], '\0'};
        mask[row] = (uint8_t)strtoul(two, NULL, 16);
    }
    return true;
}

static dl_cli_result_t cmd_layout(const cli_t *c, int argc, char *const argv[])
{
    dl_config_t cfg;
    dl_link_get_config(c->l, &cfg);
    if (argc == 1) {
        print_layout(c, &cfg);
        return DL_CLI_OK;
    }
    if (argc == 2 && (is(argv[1], "s") || is(argv[1], "l"))) {
        const dl_op_airframe_t p = {is(argv[1], "s") ? DL_AIRFRAME_S : DL_AIRFRAME_L};
        return send(c, DL_OP_AIRFRAME, &p, sizeof(p), NOT_SAVED);
    }
    long v;
    if (is(argv[1], "learn") && argc <= 3) {
        if (argc == 3 && is(argv[2], "stop")) {
            const dl_op_learn_t p = {0, 0, 0};
            return send(c, DL_OP_LEARN_MASKS, &p, sizeof(p), "stopped\n");
        }
        if (argc == 3 && !number(argv[2], 1, 60, &v)) {
            return DL_CLI_USAGE;
        }
        const dl_op_learn_t p = {1, argc == 3 ? (uint8_t)v : 0u, 0};
        return send(c, DL_OP_LEARN_MASKS, &p, sizeof(p),
                    "learning; keep hands and everything else away, then look at \"layout\"\n");
    }
    if (argc < 4 || !number(argv[2], 0, DL_SENSOR_COUNT - 1, &v)) {
        return DL_CLI_USAGE;
    }
    const dl_sensor_mount_t *m = &cfg.mount[v];
    dl_op_mount_t p = {(uint8_t)v, m->flags,     m->x_mm,       m->y_mm,
                       m->z_mm,    m->yaw_cdeg, m->pitch_cdeg, m->roll_cdeg};
    if (is(argv[1], "mask") && argc == 4) {
        dl_op_mask_t mask = {(uint8_t)v, 0, {0}};
        if (!hex_mask(argv[3], mask.mask)) {
            return DL_CLI_USAGE;
        }
        return send(c, DL_OP_MASK, &mask, sizeof(mask), NOT_SAVED);
    }
    if (is(argv[1], "roll") && argc == 4 && angle(argv[3], &p.roll_cdeg)) {
        return send(c, DL_OP_MOUNT, &p, sizeof(p), NOT_SAVED);
    }
    if (is(argv[1], "use") && argc == 4) {
        const uint8_t way = m->flags & (DL_MOUNT_MIRROR | DL_MOUNT_TURNED);
        if (is(argv[3], "off")) {
            p.flags = way;
        } else if (is(argv[3], "ring")) {
            p.flags = way | DL_MOUNT_ENABLED | DL_MOUNT_FACES;
        } else if (is(argv[3], "up")) {
            p.flags = way | DL_MOUNT_ENABLED | DL_MOUNT_UP;
        } else {
            return DL_CLI_USAGE;
        }
        return send(c, DL_OP_MOUNT, &p, sizeof(p), NOT_SAVED);
    }
    bool on;
    const uint8_t way = is(argv[1], "mirror") ? DL_MOUNT_MIRROR
                      : is(argv[1], "turn")   ? DL_MOUNT_TURNED
                                              : 0;
    if (way != 0 && argc == 4 && on_off(argv[3], &on)) {
        p.flags = (uint8_t)((m->flags & ~way) | (on ? way : 0));
        return send(c, DL_OP_MOUNT, &p, sizeof(p), NOT_SAVED);
    }
    long x;
    long y;
    long z;
    if (is(argv[1], "set") && argc >= 7 && argc <= 9 && number(argv[3], -1000, 1000, &x) &&
        number(argv[4], -1000, 1000, &y) && number(argv[5], -1000, 1000, &z)) {
        p.x_mm = (int16_t)x;
        p.y_mm = (int16_t)y;
        p.z_mm = (int16_t)z;
        p.pitch_cdeg = 0;
        p.roll_cdeg = 0;
        if (heading(argv[6], &p.yaw_cdeg) && (argc < 8 || angle(argv[7], &p.pitch_cdeg)) &&
            (argc < 9 || angle(argv[8], &p.roll_cdeg))) {
            return send(c, DL_OP_MOUNT, &p, sizeof(p), NOT_SAVED);
        }
    }
    return DL_CLI_USAGE;
}

/* Lets one check on the bench which way the LiDAR's zero points. */
static void print_lidar_nearest(const cli_t *c)
{
    dl_scene_t scene;
    dl_link_get_scene(c->l, &scene);
    int at = -1;
    for (int k = 0; k < DL_SECTORS; k++) {
        if (scene.lidar_m[k] > 0.0f && (at < 0 || scene.lidar_m[k] < scene.lidar_m[at])) {
            at = k;
        }
    }
    if (at < 0) {
        fputs("nearest: nothing in range\n", c->out);
        return;
    }
    const double deg = atan2((double)scene.lidar[at].y, (double)scene.lidar[at].x) * 57.29577951;
    fprintf(c->out, "nearest %.2f m at %ld deg (0 = nose, 90 = right)\n", (double)scene.lidar_m[at],
            (lround(deg) + 360) % 360);
}

static dl_cli_result_t cmd_lidar(const cli_t *c, int argc, char *const argv[])
{
    dl_config_t cfg;
    dl_info_t info;
    dl_link_get_config(c->l, &cfg);
    dl_link_get_info(c->l, &info);
    if (argc == 1) {
        dl_status_t s;
        dl_link_get_status(c->l, &s, c->now_ms);
        print_lidar(c->out, &s);
        if (cfg.lidar.type != DL_LIDAR_NONE) {
            const dl_lidar_setup_t *e = &info.lidar; /* with the built-in values filled in */
            fprintf(c->out,
                    "place %d %d %d mm, yaw %.1f deg%s; from %u to %u mm\n"
                    "filter: bright %u, dark %u, points %u, turns %u\n",
                    e->x_mm, e->y_mm, e->z_mm, e->yaw_cdeg / 100.0,
                    e->flags & DL_LIDAR_INVERTED ? ", upside down" : "", e->min_mm, e->max_mm,
                    e->bright, e->dark, e->min_points, e->turns);
            if (s.flags & DL_FLAG_LIDAR_OK) {
                print_lidar_nearest(c);
            }
        }
        return DL_CLI_OK;
    }
    dl_op_lidar_t p = {cfg.lidar.type, cfg.lidar.flags, cfg.lidar.x_mm,
                       cfg.lidar.y_mm, cfg.lidar.z_mm,  cfg.lidar.yaw_cdeg};
    dl_op_lidar_filter_t f = {cfg.lidar.min_mm, cfg.lidar.max_mm,     cfg.lidar.bright,
                              cfg.lidar.dark,   cfg.lidar.min_points, cfg.lidar.turns};
    long n[4];
    bool on;
    if (argc == 2) {
        if (is(argv[1], "off")) {
            p.type = DL_LIDAR_NONE;
        } else if (is(argv[1], "auto")) {
            p.type = DL_LIDAR_AUTO;
        } else if (is(argv[1], "stl27l")) {
            p.type = DL_LIDAR_STL27L;
        } else if (is(argv[1], "ld19")) {
            p.type = DL_LIDAR_LD19;
        } else {
            return DL_CLI_USAGE;
        }
    } else if (argc == 3 && is(argv[1], "inverted") && on_off(argv[2], &on)) {
        p.flags = (uint8_t)((p.flags & ~DL_LIDAR_INVERTED) | (on ? DL_LIDAR_INVERTED : 0));
    } else if (argc == 6 && is(argv[1], "at") && number(argv[2], -1000, 1000, &n[0]) &&
               number(argv[3], -1000, 1000, &n[1]) && number(argv[4], -1000, 1000, &n[2]) &&
               heading(argv[5], &p.yaw_cdeg)) {
        p.x_mm = (int16_t)n[0];
        p.y_mm = (int16_t)n[1];
        p.z_mm = (int16_t)n[2];
    } else if (argc == 4 && is(argv[1], "limits") && number(argv[2], 0, 65000, &n[0]) &&
               number(argv[3], 0, 65000, &n[1])) {
        f.min_mm = (uint16_t)n[0];
        f.max_mm = (uint16_t)n[1];
        return send(c, DL_OP_LIDAR_FILTER, &f, sizeof(f), NOT_SAVED);
    } else if (argc == 6 && is(argv[1], "filter") && number(argv[2], 0, 255, &n[0]) &&
               number(argv[3], 0, 255, &n[1]) && number(argv[4], 0, 255, &n[2]) &&
               number(argv[5], 0, 255, &n[3])) {
        f.bright = (uint8_t)n[0];
        f.dark = (uint8_t)n[1];
        f.min_points = (uint8_t)n[2];
        f.turns = (uint8_t)n[3];
        return send(c, DL_OP_LIDAR_FILTER, &f, sizeof(f), NOT_SAVED);
    } else {
        return DL_CLI_USAGE;
    }
    return send(c, DL_OP_LIDAR, &p, sizeof(p), NOT_SAVED);
}

static const dl_cli_command_t *find(const char *name)
{
    for (const dl_cli_command_t *k = dl_cli_commands; k->name != NULL; k++) {
        if (is(k->name, name)) {
            return k;
        }
    }
    return NULL;
}

dl_cli_result_t dl_cli_run(dl_link_t *l, int argc, char *const argv[], uint32_t now_ms, FILE *out)
{
    const cli_t c = {l, now_ms, out};
    const dl_cli_command_t *k = argc > 0 ? find(argv[0]) : NULL;
    if (k == NULL) {
        return DL_CLI_UNKNOWN;
    }
    dl_cli_result_t r = DL_CLI_USAGE;
    bool on;
    if (is(k->name, "status") && argc == 1) {
        r = cmd_status(&c);
    } else if (is(k->name, "ranging")) {
        r = cmd_ranging(&c, argc, argv);
    } else if (is(k->name, "ring")) {
        r = cmd_ring(&c, argc, argv);
    } else if (is(k->name, "layout")) {
        r = cmd_layout(&c, argc, argv);
    } else if (is(k->name, "lidar")) {
        r = cmd_lidar(&c, argc, argv);
    } else if (is(k->name, "wifi") && argc == 2 && on_off(argv[1], &on)) {
        const dl_op_wifi_t p = {on};
        r = send(&c, DL_OP_WIFI, &p, sizeof(p), on ? "switching on\n" : "switching off\n");
    } else if (is(k->name, "save") && argc == 1) {
        r = send(&c, DL_OP_SAVE, NULL, 0, "saving\n");
    }
    if (r == DL_CLI_USAGE) {
        fputs(k->help, out);
    }
    return r;
}
