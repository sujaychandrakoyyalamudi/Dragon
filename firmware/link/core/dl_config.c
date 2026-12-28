#include "dl_config.h"

#include <string.h>

#include "../layouts/dragon_l.h"
#include "../layouts/dragon_s.h"
#include "dl_lidar.h"
#include "dl_mavlink.h" /* checksum */

#define BLOB_MAGIC_0 'D'
#define BLOB_MAGIC_1 'L'
#define BLOB_VERSION 3u

#define MOUNT_FLAGS                                                                          \
    (DL_MOUNT_ENABLED | DL_MOUNT_FACES | DL_MOUNT_UP | DL_MOUNT_MIRROR | DL_MOUNT_TURNED)

static const dl_lidar_setup_t *built_in_lidar(uint8_t airframe)
{
    return airframe == DL_AIRFRAME_L ? &dl_lidar_dragon_l : &dl_lidar_dragon_s;
}

static void load_mounts(dl_config_t *c)
{
    memcpy(c->mount, c->airframe == DL_AIRFRAME_L ? dl_layout_dragon_l : dl_layout_dragon_s,
           sizeof(c->mount));
    c->custom_layout = 0;
}

static void load_lidar_place(dl_config_t *c)
{
    const dl_lidar_setup_t *b = built_in_lidar(c->airframe);
    c->lidar.flags = b->flags;
    c->lidar.x_mm = b->x_mm;
    c->lidar.y_mm = b->y_mm;
    c->lidar.z_mm = b->z_mm;
    c->lidar.yaw_cdeg = b->yaw_cdeg;
    c->custom_lidar = 0;
}

static bool lidar_moved(const dl_config_t *c)
{
    const dl_lidar_setup_t *b = built_in_lidar(c->airframe);
    const dl_lidar_setup_t *s = &c->lidar;
    return s->flags != b->flags || s->x_mm != b->x_mm || s->y_mm != b->y_mm ||
           s->z_mm != b->z_mm || s->yaw_cdeg != b->yaw_cdeg;
}

/* Sets where things are on this drone, and that it has its LiDAR. Which LiDAR that
 * is, how it is filtered and whether there is a ring stays as it was. */
static void load_layout(dl_config_t *c, uint8_t airframe)
{
    c->airframe = airframe;
    load_mounts(c);
    load_lidar_place(c);
    if (c->lidar.type == DL_LIDAR_NONE) {
        c->lidar.type = built_in_lidar(airframe)->type;
    }
}

uint8_t dl_config_fitted(const dl_config_t *c)
{
    uint8_t bits = 0;
    for (uint8_t s = 0; s < DL_SENSOR_COUNT && c->ring; s++) {
        if (c->mount[s].flags & DL_MOUNT_ENABLED) {
            bits |= (uint8_t)(1u << s);
        }
    }
    return bits;
}

dl_lidar_setup_t dl_config_lidar(const dl_config_t *c, uint8_t type)
{
    dl_lidar_setup_t s = c->lidar;
    dl_lidar_fill_defaults(&s, type, built_in_lidar(c->airframe)->min_mm);
    return s;
}

void dl_config_defaults(dl_config_t *c, uint8_t airframe)
{
    memset(c, 0, sizeof(*c));
    load_layout(c, airframe);
    c->ranging_on = 1;
    c->ring = 1;
    c->rate_hz = 10;
    c->min_mm = 100;
    c->max_mm = 3500;
}

bool dl_layout_provisional(uint8_t airframe)
{
    return airframe == DL_AIRFRAME_L ? DL_LAYOUT_L_PROVISIONAL != 0 : DL_LAYOUT_S_PROVISIONAL != 0;
}

static bool within(int32_t v, int32_t lo, int32_t hi)
{
    return v >= lo && v <= hi;
}

static bool mount_valid(const dl_sensor_mount_t *m)
{
    return (m->flags & (uint8_t)~MOUNT_FLAGS) == 0 && within(m->x_mm, -1000, 1000) &&
           within(m->y_mm, -1000, 1000) && within(m->z_mm, -1000, 1000) &&
           within(m->yaw_cdeg, -18000, 18000) && within(m->pitch_cdeg, -9000, 9000) &&
           within(m->roll_cdeg, -18000, 18000);
}

static bool lidar_valid(const dl_config_t *c)
{
    const dl_lidar_setup_t *s = &c->lidar;
    if (s->type > DL_LIDAR_LD19 || (s->flags & (uint8_t)~DL_LIDAR_INVERTED) != 0 ||
        !within(s->x_mm, -1000, 1000) || !within(s->y_mm, -1000, 1000) ||
        !within(s->z_mm, -1000, 1000) || !within(s->yaw_cdeg, -18000, 18000)) {
        return false;
    }
    const dl_lidar_setup_t full = dl_config_lidar(c, s->type);
    return within(full.min_mm, 20, 2000) && within(full.max_mm, 2500, 40000) &&
           within(full.min_points, 1, DL_LIDAR_SURE - 1) && within(full.turns, 1, 2);
}

bool dl_config_valid(const dl_config_t *c)
{
    if (c->airframe != DL_AIRFRAME_S && c->airframe != DL_AIRFRAME_L) {
        return false;
    }
    if (c->ranging_on > 1 || c->ring > 1 || c->custom_layout > 1 || c->custom_lidar > 1 ||
        !within(c->rate_hz, 1, DL_RATE_MAX_HZ) ||
        !within(c->min_mm, 20, 1000) || !within(c->max_mm, 500, 4000) || c->min_mm >= c->max_mm) {
        return false;
    }
    for (int i = 0; i < DL_SENSOR_COUNT; i++) {
        if (!mount_valid(&c->mount[i])) {
            return false;
        }
    }
    return lidar_valid(c);
}

/* ---- storage ------------------------------------------------------------- */

size_t dl_config_pack(const dl_config_t *c, uint8_t *out, size_t out_size)
{
    if (out_size < DL_CONFIG_BLOB_SIZE) {
        return 0;
    }
    out[0] = BLOB_MAGIC_0;
    out[1] = BLOB_MAGIC_1;
    out[2] = BLOB_VERSION;
    out[3] = (uint8_t)sizeof(*c);
    memcpy(out + 4, c, sizeof(*c));
    const uint16_t crc = dl_crc_update(DL_CRC_INIT, out, 4 + sizeof(*c));
    out[4 + sizeof(*c)] = (uint8_t)(crc & 0xFFu);
    out[5 + sizeof(*c)] = (uint8_t)(crc >> 8);
    return DL_CONFIG_BLOB_SIZE;
}

bool dl_config_unpack(dl_config_t *c, const uint8_t *in, size_t len)
{
    if (len != DL_CONFIG_BLOB_SIZE || in[0] != BLOB_MAGIC_0 || in[1] != BLOB_MAGIC_1 ||
        in[2] != BLOB_VERSION || in[3] != sizeof(*c)) {
        return false;
    }
    const uint16_t crc = dl_crc_update(DL_CRC_INIT, in, 4 + sizeof(*c));
    if (in[4 + sizeof(*c)] != (uint8_t)(crc & 0xFFu) || in[5 + sizeof(*c)] != (uint8_t)(crc >> 8)) {
        return false;
    }
    dl_config_t read;
    memcpy(&read, in + 4, sizeof(read));
    if (!dl_config_valid(&read)) {
        return false;
    }
    if (!read.custom_layout) {
        const dl_config_t stored = read;
        load_mounts(&read);
        for (int s = 0; s < DL_SENSOR_COUNT; s++) {
            memcpy(read.mount[s].mask, stored.mount[s].mask, sizeof(read.mount[s].mask));
        }
    }
    if (!read.custom_lidar) {
        load_lidar_place(&read);
    }
    *c = read;
    return true;
}

/* ---- commands ------------------------------------------------------------ */

/* Payload length of each command, -1 = unknown command. */
static int payload_size(uint8_t opcode)
{
    switch (opcode) {
    case DL_OP_NOP:
    case DL_OP_SAVE:
        return 0;
    case DL_OP_RANGING:
        return (int)sizeof(dl_op_ranging_t);
    case DL_OP_AIRFRAME:
        return (int)sizeof(dl_op_airframe_t);
    case DL_OP_MOUNT:
        return (int)sizeof(dl_op_mount_t);
    case DL_OP_MASK:
        return (int)sizeof(dl_op_mask_t);
    case DL_OP_LEARN_MASKS:
        return (int)sizeof(dl_op_learn_t);
    case DL_OP_RESTART_SENSORS:
        return (int)sizeof(dl_op_sensors_t);
    case DL_OP_WIFI:
        return (int)sizeof(dl_op_wifi_t);
    case DL_OP_LIDAR:
        return (int)sizeof(dl_op_lidar_t);
    case DL_OP_LIDAR_FILTER:
        return (int)sizeof(dl_op_lidar_filter_t);
    case DL_OP_RING:
        return (int)sizeof(dl_op_ring_t);
    default:
        return -1;
    }
}

static bool allowed_while_armed(const dl_config_cmd_t *cmd)
{
    if (cmd->flags & DL_CMD_SAVE) {
        return false;
    }
    switch (cmd->opcode) {
    case DL_OP_NOP:
        return true;
    case DL_OP_WIFI:
        return cmd->payload.wifi.enable == 0;
    case DL_OP_LEARN_MASKS:
        return cmd->payload.learn.start == 0;
    default:
        return false;
    }
}

uint8_t dl_config_command(dl_config_t *c, const uint8_t *data, size_t len, bool armed,
                          bool wifi_supported, dl_config_action_t *action)
{
    memset(action, 0, sizeof(*action));

    dl_config_cmd_t cmd;
    const size_t head = offsetof(dl_config_cmd_t, payload);
    if (len < head || len > sizeof(cmd)) {
        return DL_RESULT_BAD_LENGTH;
    }
    memset(&cmd, 0, sizeof(cmd));
    memcpy(&cmd, data, len);
    const int expected = payload_size(cmd.opcode);
    if (expected < 0) {
        return DL_RESULT_UNKNOWN_OP;
    }
    if (cmd.length != (uint8_t)expected || len != head + (size_t)expected) {
        return DL_RESULT_BAD_LENGTH;
    }
    if (armed && !allowed_while_armed(&cmd)) {
        return DL_RESULT_ARMED;
    }

    dl_config_t next = *c; /* work on a copy: a refused command changes nothing */
    dl_config_action_t act;
    memset(&act, 0, sizeof(act));

    switch (cmd.opcode) {
    case DL_OP_NOP:
        break;
    case DL_OP_SAVE:
        act.save = true;
        break;
    case DL_OP_RANGING: {
        const dl_op_ranging_t *p = &cmd.payload.ranging;
        next.ranging_on = p->enable;
        next.rate_hz = p->rate_hz ? p->rate_hz : c->rate_hz;
        next.min_mm = p->range_min_mm ? p->range_min_mm : c->min_mm;
        next.max_mm = p->range_max_mm ? p->range_max_mm : c->max_mm;
        act.reload = true;
        break;
    }
    case DL_OP_AIRFRAME:
        if (cmd.payload.airframe.airframe != DL_AIRFRAME_S &&
            cmd.payload.airframe.airframe != DL_AIRFRAME_L) {
            return DL_RESULT_BAD_VALUE;
        }
        load_layout(&next, cmd.payload.airframe.airframe);
        act.reload = true;
        act.restart_lidar = next.lidar.type != c->lidar.type;
        break;
    case DL_OP_MOUNT: {
        const dl_op_mount_t *p = &cmd.payload.mount;
        if (p->sensor >= DL_SENSOR_COUNT) {
            return DL_RESULT_BAD_VALUE;
        }
        dl_sensor_mount_t *m = &next.mount[p->sensor];
        m->flags = p->flags;
        m->x_mm = p->x_mm;
        m->y_mm = p->y_mm;
        m->z_mm = p->z_mm;
        m->yaw_cdeg = p->yaw_cdeg;
        m->pitch_cdeg = p->pitch_cdeg;
        m->roll_cdeg = p->roll_cdeg;
        next.custom_layout = 1;
        act.reload = true;
        break;
    }
    case DL_OP_MASK: {
        const dl_op_mask_t *p = &cmd.payload.mask;
        if (p->sensor >= DL_SENSOR_COUNT) {
            return DL_RESULT_BAD_VALUE;
        }
        memcpy(next.mount[p->sensor].mask, p->mask, sizeof(p->mask));
        act.reload = true;
        break;
    }
    case DL_OP_LEARN_MASKS: {
        const dl_op_learn_t *p = &cmd.payload.learn;
        if (p->start > 1 || p->seconds > 60 ||
            (p->near_mm != 0 && !within(p->near_mm, 50, 1000))) {
            return DL_RESULT_BAD_VALUE;
        }
        if (p->start && (!c->ranging_on || dl_config_fitted(c) == 0)) {
            return DL_RESULT_FAILED;
        }
        act.learn_start = p->start != 0;
        act.learn_cancel = p->start == 0;
        act.learn_seconds = p->seconds;
        act.learn_near_mm = p->near_mm;
        break;
    }
    case DL_OP_RESTART_SENSORS:
        act.restart_sensors = cmd.payload.restart.sensors & dl_config_fitted(c);
        if (act.restart_sensors == 0) {
            return DL_RESULT_FAILED;
        }
        break;
    case DL_OP_WIFI:
        if (cmd.payload.wifi.enable > 1) {
            return DL_RESULT_BAD_VALUE;
        }
        if (!wifi_supported) {
            return DL_RESULT_UNSUPPORTED;
        }
        act.wifi_change = true;
        act.wifi_on = cmd.payload.wifi.enable != 0;
        break;
    case DL_OP_LIDAR: {
        const dl_op_lidar_t *p = &cmd.payload.lidar;
        next.lidar.type = p->type;
        next.lidar.flags = p->flags;
        next.lidar.x_mm = p->x_mm;
        next.lidar.y_mm = p->y_mm;
        next.lidar.z_mm = p->z_mm;
        next.lidar.yaw_cdeg = p->yaw_cdeg;
        next.custom_lidar = lidar_moved(&next);
        act.restart_lidar = true;
        break;
    }
    case DL_OP_LIDAR_FILTER: {
        const dl_op_lidar_filter_t *p = &cmd.payload.lidar_filter;
        next.lidar.min_mm = p->min_mm;
        next.lidar.max_mm = p->max_mm;
        next.lidar.bright = p->bright;
        next.lidar.dark = p->dark;
        next.lidar.min_points = p->min_points;
        next.lidar.turns = p->turns;
        break;
    }
    case DL_OP_RING:
        next.ring = cmd.payload.ring.fitted;
        act.reload = true;
        break;
    default:
        return DL_RESULT_UNKNOWN_OP;
    }

    if (!dl_config_valid(&next)) {
        return DL_RESULT_BAD_VALUE;
    }
    if (cmd.flags & DL_CMD_SAVE) {
        act.save = true;
    }
    *c = next;
    *action = act;
    return DL_RESULT_OK;
}
