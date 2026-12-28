#include "dl_link.h"

#include <string.h>

/* Every face, a second point for the middle layer, the LiDAR, the end of the
 * set and the upward distance; 40 bytes and 2 bytes of queue head each. */
DL_STATIC_ASSERT(DL_OBSTACLE_FIFO >= (DL_FACES + 2 * DL_SECTORS + 2) * 42,
                 obstacle_fifo_holds_one_set);

static void no_lock(void *ctx, int which)
{
    (void)ctx;
    (void)which;
}

static void take(dl_link_t *l, int which)
{
    l->lock.take(l->lock.ctx, which);
}

static void give(dl_link_t *l, int which)
{
    l->lock.give(l->lock.ctx, which);
}

static uint16_t age16(bool seen, uint32_t now_ms, uint32_t then_ms)
{
    const uint32_t age = (uint32_t)(now_ms - then_ms);
    return (!seen || age > 0xFFFFu) ? 0xFFFFu : (uint16_t)age;
}

static uint16_t to_mm16(float m)
{
    if (m <= 0.0f || m >= 65.0f) {
        return 0xFFFFu;
    }
    return (uint16_t)(m * 1000.0f + 0.5f);
}

/* DL_LOCK_RANGING is held (or nobody else is there yet). */
static void lidar_reset(dl_link_t *l, uint8_t type)
{
    const dl_lidar_setup_t setup = dl_config_lidar(&l->config, type);
    dl_lidar_init(&l->lidar, &setup);
    l->lidar_type = type;
    l->scan_new = false;
}

/* Same here. From now on l->ranging.mount is the table that counts: without a ring
 * every port in it is empty. */
static void ranging_reset(dl_link_t *l)
{
    dl_sensor_mount_t mount[DL_SENSOR_COUNT];
    const uint8_t fitted = dl_config_fitted(&l->config);
    memcpy(mount, l->config.mount, sizeof(mount));
    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        if (!(fitted & (1u << s))) {
            mount[s].flags &= (uint8_t)~DL_MOUNT_ENABLED;
        }
    }
    dl_ranging_init(&l->ranging, mount, l->config.min_mm, l->config.max_mm);
}

void dl_link_init(dl_link_t *l, const dl_config_t *config, const dl_identity_t *identity,
                  const dl_lock_t *lock, uint32_t now_ms)
{
    memset(l, 0, sizeof(*l));
    l->identity = *identity;
    if (lock != NULL) {
        l->lock = *lock;
    } else {
        l->lock.take = no_lock;
        l->lock.give = no_lock;
    }
    dl_parser_init(&l->fc_parser);
    dl_parser_init(&l->phone_parser);
    dl_downq_init(&l->downq);
    dl_fifo_init(&l->phone_fifo, l->phone_buf, sizeof(l->phone_buf));
    dl_fifo_init(&l->own_fifo, l->own_buf, sizeof(l->own_buf));
    dl_fifo_init(&l->obstacle_fifo, l->obstacle_buf, sizeof(l->obstacle_buf));
    l->ident.sysid = DL_SYSID_FC_DEFAULT;
    l->ident.compid = DL_COMPID_LINK;
    l->config = *config;
    ranging_reset(l);
    lidar_reset(l, config->lidar.type);
    dl_lidar_supply_init(&l->supply, identity->lidar_always_on, now_ms);
    l->sensors_since_ms = now_ms;
    l->status_sent_ms = now_ms;
    l->heartbeat_ms = now_ms - DL_HEARTBEAT_MS; /* first one at once */
    l->cycle_due_ms = now_ms;
    l->cycle_last_ms = now_ms;
    l->obstacle_due_ms = now_ms;
}

size_t dl_link_size(void)
{
    return sizeof(dl_link_t);
}

/* ---- flight controller to phone ------------------------------------------ */

typedef struct rx_ctx {
    dl_link_t *l;
    uint32_t now_ms;
} rx_ctx_t;

/* DL_LOCK_DOWN is held. */
static void on_fc_frame(void *ctx, const dl_frame_t *f)
{
    dl_link_t *l = ((rx_ctx_t *)ctx)->l;
    const uint32_t now_ms = ((rx_ctx_t *)ctx)->now_ms;
    l->fc_seen = true;
    l->fc_last_ms = now_ms;
    /* The autopilot's own heartbeat: autopilot type (byte 5) is not "invalid". */
    if (f->msgid == DL_MSGID_HEARTBEAT && f->compid == DL_COMPID_FC && dl_frame_byte(f, 5) != 8 &&
        dl_mav_sysid_allowed(f->sysid)) {
        l->fc_sysid = f->sysid;
        l->fc_armed = (dl_frame_byte(f, 6) & 0x80u) != 0; /* MAV_MODE_FLAG_SAFETY_ARMED */
    }
    if (l->subscribed & DL_CHR_NUS_TX) {
        dl_downq_push(&l->downq, f, now_ms);
    }
    if (l->tap != NULL) {
        l->tap(l->tap_ctx, f->data, f->len);
    }
}

void dl_link_from_fc(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms)
{
    rx_ctx_t ctx = {l, now_ms};
    take(l, DL_LOCK_DOWN);
    dl_parser_feed(&l->fc_parser, data, len, now_ms, on_fc_frame, &ctx);
    give(l, DL_LOCK_DOWN);
}

typedef struct fc_state {
    uint8_t sysid;
    bool armed;
} fc_state_t;

static fc_state_t fc_state(dl_link_t *l)
{
    take(l, DL_LOCK_DOWN);
    const fc_state_t s = {l->fc_sysid, l->fc_armed};
    give(l, DL_LOCK_DOWN);
    return s;
}

bool dl_link_fc_armed(dl_link_t *l)
{
    return fc_state(l).armed;
}

void dl_link_set_tap(dl_link_t *l, dl_tap_fn tap, void *ctx)
{
    take(l, DL_LOCK_DOWN);
    l->tap = tap;
    l->tap_ctx = ctx;
    give(l, DL_LOCK_DOWN);
}

/* ---- phone and bridge to flight controller -------------------------------- */

/* DL_LOCK_UP is held. */
static void on_phone_frame(void *ctx, const dl_frame_t *f)
{
    dl_link_t *l = ((rx_ctx_t *)ctx)->l;
    l->phone_seen = true;
    l->phone_last_ms = ((rx_ctx_t *)ctx)->now_ms;
    if (!dl_fifo_push(&l->phone_fifo, f->data, f->len)) {
        l->to_fc_lost++;
    }
}

void dl_link_from_phone(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms)
{
    rx_ctx_t ctx = {l, now_ms};
    take(l, DL_LOCK_UP);
    dl_parser_feed(&l->phone_parser, data, len, now_ms, on_phone_frame, &ctx);
    give(l, DL_LOCK_UP);
}

static uint32_t frame_u32(const dl_frame_t *f, uint8_t offset)
{
    return (uint32_t)dl_frame_byte(f, offset) | (uint32_t)dl_frame_byte(f, offset + 1) << 8 |
           (uint32_t)dl_frame_byte(f, offset + 2) << 16 | (uint32_t)dl_frame_byte(f, offset + 3) << 24;
}

static float frame_float(const dl_frame_t *f, uint8_t offset)
{
    const uint32_t bits = frame_u32(f, offset);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/* The two flight modes with which a laptop may end a flight. */
static bool calm_mode(uint32_t mode)
{
    return mode == 9 /* LAND */ || mode == 17 /* BRAKE */;
}

static bool monitor_may_send(const dl_frame_t *f, bool phone_seen)
{
    switch (f->msgid) {
    case 0:  /* HEARTBEAT */
    case 20: /* PARAM_REQUEST_READ */
    case 21: /* PARAM_REQUEST_LIST */
        return true;
    case 66: /* REQUEST_DATA_STREAM */
        return !phone_seen;
    case 11: /* SET_MODE: custom_mode, target_system, base_mode */
        return (dl_frame_byte(f, 5) & 1u) != 0 && calm_mode(frame_u32(f, 0));
    case 75:   /* COMMAND_INT and ... */
    case 76: { /* ... COMMAND_LONG: param1, param2, ... with the command at byte 28 */
        const uint32_t command = frame_u32(f, 28) & 0xFFFFu;
        const float base = frame_float(f, 0);
        const float mode = frame_float(f, 4);
        if (command == 511) { /* SET_MESSAGE_INTERVAL */
            return !phone_seen;
        }
        return command == 176 /* DO_SET_MODE */ && base >= 0.0f && base < 256.0f &&
               ((uint32_t)base & 1u) != 0 && mode >= 0.0f && mode < 256.0f &&
               mode == (float)(uint32_t)mode && calm_mode((uint32_t)mode);
    }
    default:
        return false;
    }
}

static bool monitor_in_time(dl_link_t *l, uint32_t now_ms)
{
    if ((uint32_t)(now_ms - l->monitor_window_ms) >= DL_LAPTOP_WINDOW_MS) {
        l->monitor_window_ms = now_ms;
        l->monitor_in_window = 0;
    }
    if (l->monitor_in_window >= DL_LAPTOP_BURST) {
        return false;
    }
    l->monitor_in_window++;
    return true;
}

/* DL_LOCK_UP is held. */
static void on_monitor_frame(void *ctx, const dl_frame_t *f)
{
    dl_link_t *l = ((rx_ctx_t *)ctx)->l;
    const uint32_t now_ms = ((rx_ctx_t *)ctx)->now_ms;
    if (f->sysid == DL_SYSID_PHONE) {
        l->monitor_as_phone = true;
        l->monitor_as_phone_ms = now_ms;
    } else if (f->len <= DL_LAPTOP_FRAME_MAX && monitor_may_send(f, l->phone_seen) &&
               monitor_in_time(l, now_ms) &&
               dl_fifo_push(&l->own_fifo, f->data, f->len)) {
        l->monitor_passed++;
        return;
    }
    l->monitor_dropped++;
}

dl_monitor_t dl_link_monitor(dl_link_t *l, uint32_t now_ms)
{
    take(l, DL_LOCK_UP);
    if ((uint32_t)(now_ms - l->monitor_as_phone_ms) >= DL_LAPTOP_ID_MS) {
        l->monitor_as_phone = false;
    }
    const dl_monitor_t m = {l->monitor_passed, l->monitor_dropped, l->monitor_as_phone};
    give(l, DL_LOCK_UP);
    return m;
}

void dl_link_from_monitor(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms)
{
    rx_ctx_t ctx = {l, now_ms};
    dl_parser_t parser; /* a datagram holds whole frames, so nothing carries over */
    dl_parser_init(&parser);
    take(l, DL_LOCK_UP);
    dl_parser_feed(&parser, data, len, now_ms, on_monitor_frame, &ctx);
    dl_parser_poll(&parser, now_ms, 0, on_monitor_frame, &ctx);
    give(l, DL_LOCK_UP);
}

size_t dl_link_to_fc(dl_link_t *l, uint8_t *out, size_t max)
{
    const uint16_t room = max > 0xFFFFu ? 0xFFFFu : (uint16_t)max;
    size_t n = 0;
    take(l, DL_LOCK_UP);
    const bool phone = l->phone_fifo.frames > 0;
    const bool own = l->own_fifo.frames > 0;
    const bool obstacle = l->obstacle_fifo.frames > 0;
    if (phone && !(l->phone_went_last && (own || obstacle))) {
        n = dl_fifo_pop(&l->phone_fifo, out, room);
        l->phone_went_last = true;
        l->to_fc_frames++;
    } else if (own) {
        n = dl_fifo_pop(&l->own_fifo, out, room);
        l->phone_went_last = false;
    } else if (obstacle) {
        n = dl_fifo_pop(&l->obstacle_fifo, out, room);
        l->phone_went_last = false;
        l->obstacle_frames++;
    }
    give(l, DL_LOCK_UP);
    return n;
}

/* Use the flight controller's system id; before it is heard, the usual one. */
static void set_ident(dl_link_t *l, uint8_t fc_sysid)
{
    l->ident.sysid = fc_sysid != 0 ? fc_sysid : (uint8_t)DL_SYSID_FC_DEFAULT;
}

void dl_link_log_to_fc(dl_link_t *l, uint8_t severity, const char *text)
{
    uint8_t frame[DL_MAV_MAX_FRAME];
    const fc_state_t fc = fc_state(l);
    take(l, DL_LOCK_UP);
    set_ident(l, fc.sysid);
    const size_t n = dl_mav_statustext(&l->ident, severity, text, frame, sizeof(frame));
    (void)dl_fifo_push(&l->own_fifo, frame, (uint16_t)n);
    give(l, DL_LOCK_UP);
}

static void send_heartbeat(dl_link_t *l)
{
    uint8_t frame[DL_MAV_MAX_FRAME];
    const fc_state_t fc = fc_state(l);
    take(l, DL_LOCK_UP);
    set_ident(l, fc.sysid);
    const size_t n = dl_mav_heartbeat(&l->ident, frame, sizeof(frame));
    (void)dl_fifo_push(&l->own_fifo, frame, (uint16_t)n);
    give(l, DL_LOCK_UP);
}

/* ---- ranging -------------------------------------------------------------- */

void dl_link_grid(dl_link_t *l, uint8_t sensor, const int16_t mm[DL_ZONE_COUNT],
                  const uint8_t status[DL_ZONE_COUNT], const uint8_t targets[DL_ZONE_COUNT],
                  uint32_t now_ms)
{
    take(l, DL_LOCK_RANGING);
    dl_ranging_grid(&l->ranging, sensor, mm, status, targets, now_ms);
    if (sensor < DL_SENSOR_COUNT) {
        l->ranges_new[sensor] = l->config.ranging_on != 0;
    }
    give(l, DL_LOCK_RANGING);
}

void dl_link_sensor_lost(dl_link_t *l, uint8_t sensor)
{
    take(l, DL_LOCK_RANGING);
    dl_ranging_forget(&l->ranging, sensor);
    give(l, DL_LOCK_RANGING);
}

void dl_link_from_lidar(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms)
{
    take(l, DL_LOCK_RANGING);
    if (l->config.lidar.type != DL_LIDAR_NONE &&
        dl_lidar_feed(&l->lidar, data, len, now_ms)) {
        l->scan_new = l->config.ranging_on != 0;
    }
    give(l, DL_LOCK_RANGING);
}

dl_lidar_port_t dl_link_lidar_port(dl_link_t *l)
{
    take(l, DL_LOCK_RANGING);
    const dl_lidar_port_t port = {
        l->supply.on, l->supply.listen == DL_LIDAR_LD19 ? DL_LIDAR_BAUD_SLOW : DL_LIDAR_BAUD_FAST};
    give(l, DL_LOCK_RANGING);
    return port;
}

void dl_link_get_scene(dl_link_t *l, dl_scene_t *out)
{
    take(l, DL_LOCK_RANGING);
    *out = l->scene;
    give(l, DL_LOCK_RANGING);
}

static void fill_ranges(const dl_link_t *l, uint8_t sensor, dl_ranges_t *out)
{
    const dl_grid_t *g = &l->ranging.grid[sensor];
    memset(out, 0, sizeof(*out));
    out->sensor = sensor;
    out->cycle = l->cycle;
    out->time_ms = g->time_ms;
    memcpy(out->mm, g->mm, sizeof(out->mm));
}

bool dl_link_get_ranges(dl_link_t *l, uint8_t sensor, dl_ranges_t *out)
{
    bool ok = false;
    take(l, DL_LOCK_RANGING);
    if (sensor < DL_SENSOR_COUNT && l->ranging.grid[sensor].valid) {
        fill_ranges(l, sensor, out);
        ok = true;
    }
    give(l, DL_LOCK_RANGING);
    return ok;
}

/* Puts one frame of the current set into the obstacle queue. DL_LOCK_UP held. */
static void queue_obstacle(dl_link_t *l, const uint8_t *frame, size_t len)
{
    if (len > 0) {
        (void)dl_fifo_push(&l->obstacle_fifo, frame, (uint16_t)len);
    }
}

static void queue_point(dl_link_t *l, uint32_t time_ms, dl_vec3_t p, float min_m, float max_m)
{
    uint8_t frame[DL_MAV_MAX_FRAME];
    queue_obstacle(l, frame,
                   dl_mav_obstacle_3d(&l->ident, time_ms, p.x, p.y, p.z, min_m, max_m, frame,
                                      sizeof(frame)));
}

/* Adds the LiDAR's nearest return of each sector to the scene. */
static void add_lidar(const dl_lidar_t *lidar, bool standing, dl_scene_t *scene)
{
    for (uint8_t sector = 0; sector < DL_SECTORS; sector++) {
        dl_vec3_t p;
        const float dist = dl_lidar_nearest(lidar, sector, &p);
        if (dist > 0.0f && !(standing && p.z > 0.0f)) {
            scene->lidar_m[sector] = dist;
            scene->lidar[sector] = p;
            dl_scene_nearest(scene, p, dist);
        }
    }
}

/* Sends the flight controller all that is known about obstacles now, from the newest
 * grid of each sensor and the last turn of the LiDAR. The sensors measure on clocks of
 * their own, so this happens more often than they deliver: a new grid does not have to
 * wait long. Returns the number of bytes. */
static size_t send_obstacles(dl_link_t *l, uint32_t now_ms)
{
    const fc_state_t fc = fc_state(l);

    take(l, DL_LOCK_RANGING);
    /* Disarmed means standing on the ground; once armed, ArduPilot sorts the
     * ground out itself with its height sensor (PRX_IGN_GND). */
    dl_ranging_reduce(&l->ranging, now_ms, DL_GRID_MAX_AGE_MS, !fc.armed, &l->scene);
    const bool lidar = l->config.lidar.type != DL_LIDAR_NONE;
    const bool lidar_alive = lidar && dl_lidar_alive(&l->lidar, now_ms, DL_SENSOR_DEAD_MS);
    if (lidar && dl_lidar_alive(&l->lidar, now_ms, DL_GRID_MAX_AGE_MS)) {
        add_lidar(&l->lidar, !fc.armed, &l->scene);
    }
    const dl_scene_t scene = l->scene;
    const uint8_t fitted = dl_ranging_fitted(&l->ranging);
    const uint8_t alive = dl_ranging_alive(&l->ranging, now_ms, DL_SENSOR_DEAD_MS);
    float reach_m = l->ranging.reach_m;
    if (lidar_alive && dl_lidar_reach(&l->lidar) > reach_m) {
        reach_m = dl_lidar_reach(&l->lidar);
    }
    const float max_mm = (float)l->config.max_mm;
    /* On the ground every fitted sensor must work, otherwise the flight
     * controller hears nothing and refuses to arm. In the air the remaining
     * sensors keep protecting the drone. */
    l->prx_held = !fc.armed && (alive != fitted || lidar != lidar_alive);
    const bool send = !l->prx_held && (alive != 0 || lidar_alive);
    give(l, DL_LOCK_RANGING);

    uint8_t frame[DL_MAV_MAX_FRAME];
    /* The upper limit is wider than anything the sensors can report, because
     * ArduPilot compares it with the slanted distance from the centre. */
    const float max_m = reach_m + 0.1f;
    const float min_m = 0.05f;

    take(l, DL_LOCK_UP);
    l->obstacle_sets++;
    l->obstacle_unsent += l->obstacle_fifo.frames;
    dl_fifo_clear(&l->obstacle_fifo); /* whatever is left of the last set is outdated */
    if (send) {
        set_ident(l, fc.sysid);
        /* ArduPilot throws away points near the ground, then keeps the nearest one
         * per face of all that carry the same time stamp. */
        for (uint8_t sector = 0; sector < DL_SECTORS; sector++) {
            for (uint8_t layer = 0; layer < DL_LAYERS; layer++) {
                if (scene.face_m[layer][sector] > 0.0f) {
                    queue_point(l, now_ms, scene.face[layer][sector], min_m, max_m);
                }
            }
            if (scene.level_m[sector] > 0.0f) {
                queue_point(l, now_ms, scene.level[sector], min_m, max_m);
            }
            if (scene.lidar_m[sector] > 0.0f) {
                queue_point(l, now_ms, scene.lidar[sector], min_m, max_m);
            }
        }
        /* End of the set. ArduPilot collects the points of one time stamp and uses
         * them only when a frame with another time stamp arrives; without this
         * one it would always be a whole set behind. The point itself lies
         * outside the stated range, so ArduPilot ignores it as an obstacle but
         * still counts the frame as a sign of life. That keeps "PRX1: No Data"
         * away when there is nothing in range. */
        const dl_vec3_t outside = {2.0f * max_m, 0.0f, 0.0f};
        queue_point(l, now_ms + 1u, outside, min_m, max_m);
        if (scene.up_m > 0.0f) {
            queue_obstacle(l, frame,
                           dl_mav_distance_up(&l->ident, now_ms, (uint16_t)(min_m * 100.0f),
                                              (uint16_t)(max_mm * 0.1f),
                                              (uint16_t)(scene.up_m * 100.0f + 0.5f), frame,
                                              sizeof(frame)));
        }
    }
    const size_t bytes = l->obstacle_fifo.used;
    give(l, DL_LOCK_UP);
    return bytes;
}

/* True when it is time; the next time is `period` later, without catching up. */
static bool due(uint32_t *due_ms, uint32_t period, uint32_t now_ms)
{
    if ((int32_t)(now_ms - *due_ms) < 0) {
        return false;
    }
    *due_ms += period;
    if ((int32_t)(now_ms - *due_ms) >= 0) {
        *due_ms = now_ms + period;
    }
    return true;
}

/* ---- periodic work ---------------------------------------------------------- */

void dl_link_poll(dl_link_t *l, uint32_t now_ms)
{
    rx_ctx_t ctx = {l, now_ms};

    take(l, DL_LOCK_DOWN);
    dl_parser_poll(&l->fc_parser, now_ms, DL_UART_GAP_MS, on_fc_frame, &ctx);
    const bool servo_fault = l->servo.fault;
    give(l, DL_LOCK_DOWN);

    take(l, DL_LOCK_UP);
    dl_parser_poll(&l->phone_parser, now_ms, DL_BLE_GAP_MS, on_phone_frame, &ctx);
    give(l, DL_LOCK_UP);

    if ((uint32_t)(now_ms - l->heartbeat_ms) >= DL_HEARTBEAT_MS) {
        l->heartbeat_ms = now_ms;
        send_heartbeat(l);
    }

    take(l, DL_LOCK_RANGING);
    const bool on = l->config.ranging_on != 0;
    const uint32_t period = 1000u / l->config.rate_hz;
    if (dl_learn_poll(&l->ranging, now_ms, l->config.rate_hz)) {
        for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
            memcpy(l->config.mount[s].mask, l->ranging.mount[s].mask,
                   sizeof(l->config.mount[s].mask));
        }
        l->config_unsaved = true;
        l->todo.save_config = l->save_after_learn;
    }
    if (l->ranging.learn.state != DL_LEARN_RUNNING) {
        l->save_after_learn = false;
    }
    if (dl_lidar_supply(&l->supply, on ? l->config.lidar.type : (uint8_t)DL_LIDAR_NONE,
                        l->lidar.packets, servo_fault, now_ms)) {
        lidar_reset(l, l->supply.listen);
    }
    if (!on) {
        l->cycle_due_ms = now_ms;
    } else if (due(&l->cycle_due_ms, period, now_ms)) {
        l->cycle++;
        l->cycle_ms = age16(true, now_ms, l->cycle_last_ms);
        l->cycle_last_ms = now_ms;
    }
    give(l, DL_LOCK_RANGING);

    if (!on) {
        l->obstacle_due_ms = now_ms;
    } else if (due(&l->obstacle_due_ms, DL_OBSTACLE_MS, now_ms)) {
        const uint32_t half_line_ms = (uint32_t)(send_obstacles(l, now_ms) / DL_OBSTACLE_BYTES_PER_MS);
        if (half_line_ms > DL_OBSTACLE_MS) {
            l->obstacle_due_ms = now_ms + half_line_ms;
        }
    }
}

/* ---- phone side --------------------------------------------------------------- */

void dl_link_phone(dl_link_t *l, uint8_t subscribed)
{
    take(l, DL_LOCK_DOWN);
    if (!(subscribed & DL_CHR_NUS_TX) || !(l->subscribed & DL_CHR_NUS_TX)) {
        dl_downq_clear(&l->downq); /* a new listener starts with fresh data */
    }
    l->subscribed = subscribed;
    give(l, DL_LOCK_DOWN);

    if (subscribed == 0) {
        take(l, DL_LOCK_UP);
        l->phone_parser.len = 0; /* half a frame from a lost connection is worthless */
        l->phone_parser.in_sync = false;
        give(l, DL_LOCK_UP);
    }
}

/* Next grid that has not been sent yet. DL_LOCK_RANGING is held. */
static bool next_ranges(dl_link_t *l, uint8_t first, dl_ranges_t *out)
{
    for (uint8_t i = 0; i < DL_SENSOR_COUNT; i++) {
        const uint8_t s = (uint8_t)((first + i) % DL_SENSOR_COUNT);
        if (l->ranges_new[s] && l->ranging.grid[s].valid) {
            fill_ranges(l, s, out);
            l->ranges_new[s] = false;
            return true;
        }
    }
    return false;
}

dl_chr_t dl_link_to_phone(dl_link_t *l, uint32_t now_ms, uint8_t *out, size_t payload_max,
                          size_t *len)
{
    *len = 0;
    if (payload_max == 0) {
        return DL_CHR_NONE;
    }

    take(l, DL_LOCK_DOWN);
    const uint8_t subscribed = l->subscribed;
    const uint8_t turn = l->ranges_turn;
    const bool status_due = (subscribed & DL_CHR_STATUS) && payload_max >= sizeof(dl_status_t) &&
                            (uint32_t)(now_ms - l->status_sent_ms) >= DL_STATUS_MS;
    if (status_due) {
        l->status_sent_ms = now_ms;
    } else if ((subscribed & DL_CHR_NUS_TX) &&
               dl_downq_ready(&l->downq, now_ms, payload_max, DL_HOLD_MS)) {
        *len = dl_downq_pack(&l->downq, out, payload_max);
    }
    give(l, DL_LOCK_DOWN);

    if (status_due) {
        dl_status_t status;
        dl_link_get_status(l, &status, now_ms);
        memcpy(out, &status, sizeof(status));
        *len = sizeof(status);
        return DL_CHR_STATUS;
    }
    if (*len > 0) {
        return DL_CHR_NUS_TX;
    }

    /* 2-degree bins if they fit into one notification, else 3-degree bins */
    const size_t head = offsetof(dl_scan_t, bin);
    const uint8_t bin_deg = payload_max >= head + 180u ? 2 : payload_max >= head + 120u ? 3 : 0;
    if ((subscribed & DL_CHR_SCAN) && bin_deg != 0) {
        dl_scan_t scan;
        size_t n = 0;
        take(l, DL_LOCK_RANGING);
        if (l->scan_new) {
            l->scan_new = false;
            n = dl_lidar_scan(&l->lidar, bin_deg, &scan);
        }
        give(l, DL_LOCK_RANGING);
        if (n > 0) {
            memcpy(out, &scan, n);
            *len = n;
            return DL_CHR_SCAN;
        }
    }

    if ((subscribed & DL_CHR_RANGES) && payload_max >= sizeof(dl_ranges_t)) {
        dl_ranges_t ranges;
        take(l, DL_LOCK_RANGING);
        const bool found = next_ranges(l, turn, &ranges);
        give(l, DL_LOCK_RANGING);
        if (found) {
            take(l, DL_LOCK_DOWN);
            l->ranges_turn = (uint8_t)((ranges.sensor + 1u) % DL_SENSOR_COUNT);
            give(l, DL_LOCK_DOWN);
            memcpy(out, &ranges, sizeof(ranges));
            *len = sizeof(ranges);
            return DL_CHR_RANGES;
        }
    }
    return DL_CHR_NONE;
}

uint8_t dl_link_config_write(dl_link_t *l, const uint8_t *data, size_t len, uint32_t now_ms)
{
    const bool armed = fc_state(l).armed;
    dl_config_action_t act;

    take(l, DL_LOCK_RANGING);
    const dl_config_t before = l->config;
    const uint8_t result =
        dl_config_command(&l->config, data, len, armed, l->identity.wifi_supported, &act);
    if (len >= 2) {
        l->last_cmd_seq = data[1];
    }
    l->last_cmd_result = result;
    if (result == DL_RESULT_OK) {
        if (act.reload) {
            const uint8_t was = dl_ranging_fitted(&l->ranging);
            ranging_reset(l);
            memset(l->ranges_new, 0, sizeof(l->ranges_new)); /* measured with the old settings */
            l->scan_new = l->scan_new && l->config.ranging_on;
            if ((dl_ranging_fitted(&l->ranging) & (uint8_t)~was) != 0 ||
                (l->config.ranging_on && !before.ranging_on)) {
                l->sensors_since_ms = now_ms;
            }
        }
        if (memcmp(&before, &l->config, sizeof(before)) != 0) {
            l->config_unsaved = true;
        }
        if (act.restart_lidar) {
            lidar_reset(l, l->config.lidar.type);
            dl_lidar_supply_again(&l->supply, now_ms);
            l->sensors_since_ms = now_ms;
        } else if (l->config.airframe != before.airframe ||
                   memcmp(&before.lidar, &l->config.lidar, sizeof(before.lidar)) != 0) {
            lidar_reset(l, l->lidar_type); /* same LiDAR, new numbers */
        }
        if (act.learn_start) {
            dl_learn_start(&l->ranging, now_ms, act.learn_seconds, act.learn_near_mm);
            l->save_after_learn = act.save; /* save the result, not the old masks */
            act.save = false;
        }
        if (act.learn_cancel) {
            dl_learn_cancel(&l->ranging);
        }
        if (act.restart_sensors != 0) {
            l->todo.restart_sensors |= act.restart_sensors;
            l->sensors_since_ms = now_ms;
        }
        if (act.save) {
            l->todo.save_config = true;
        }
        if (act.wifi_change) {
            l->todo.wifi_change = true;
            l->todo.wifi_on = act.wifi_on;
        }
    }
    give(l, DL_LOCK_RANGING);
    return result;
}

/* What the red LED should show. */
static uint8_t fault_code(bool servo_fault, bool sensor_rail_fault, uint8_t sensors_failed,
                          bool lidar_failed)
{
    if (servo_fault) {
        return 8;
    }
    if (sensor_rail_fault) {
        return 9;
    }
    for (uint8_t s = 0; s < DL_SENSOR_COUNT; s++) {
        if (sensors_failed & (1u << s)) {
            return s == 7 ? 10 : (uint8_t)(s + 1);
        }
    }
    return lidar_failed ? 11 : 0;
}

void dl_link_get_status(dl_link_t *l, dl_status_t *out, uint32_t now_ms)
{
    memset(out, 0, sizeof(*out));
    out->version = DL_PROTOCOL_VERSION;
    out->uptime_ms = now_ms;

    take(l, DL_LOCK_DOWN);
    const dl_board_state_t board = l->board;
    const bool servo_fault = l->servo.fault;
    out->servo_faults = l->servo.count;
    if (l->fc_seen && (uint32_t)(now_ms - l->fc_last_ms) < DL_FC_SILENT_MS) {
        out->flags |= DL_FLAG_FC_HEARD;
    }
    if (l->fc_armed) {
        out->flags |= DL_FLAG_FC_ARMED;
    }
    if (l->subscribed & DL_CHR_NUS_TX) {
        out->flags |= DL_FLAG_PHONE_READY;
    }
    out->fc_sysid = l->fc_sysid;
    out->fc_age_ms = age16(l->fc_seen, now_ms, l->fc_last_ms);
    out->to_phone_frames = l->downq.sent;
    out->telemetry_skipped = l->downq.skipped;
    out->important_lost = l->downq.lost;
    out->fc_rx_errors = l->fc_parser.errors;
    out->queue_percent = (uint8_t)(l->downq.count * 100u / DL_DOWNQ_SLOTS);
    give(l, DL_LOCK_DOWN);

    take(l, DL_LOCK_UP);
    out->phone_age_ms = age16(l->phone_seen, now_ms, l->phone_last_ms);
    out->to_fc_frames = l->to_fc_frames;
    out->to_fc_lost = l->to_fc_lost;
    out->obstacle_frames = l->obstacle_frames;
    out->phone_rx_errors = l->phone_parser.errors;
    give(l, DL_LOCK_UP);
    if (dl_link_monitor(l, now_ms).as_phone) {
        out->flags |= DL_FLAG_LAPTOP_ID;
    }

    take(l, DL_LOCK_RANGING);
    const bool on = l->config.ranging_on != 0;
    const bool starting = (uint32_t)(now_ms - l->sensors_since_ms) < DL_SENSOR_START_MS;
    out->sensors_fitted = dl_ranging_fitted(&l->ranging);
    out->sensors_ok = on ? dl_ranging_alive(&l->ranging, now_ms, DL_SENSOR_DEAD_MS) : 0;
    out->ranging_hz = l->config.rate_hz;
    out->nearest_mm = to_mm16(on ? l->scene.nearest_m : 0.0f);
    out->nearest_deg = (uint16_t)(l->scene.nearest_deg + 0.5f) % 360u;
    out->up_mm = to_mm16(on ? l->scene.up_m : 0.0f);
    out->cycle_ms = l->cycle_ms;
    out->last_cmd_seq = l->last_cmd_seq;
    out->last_cmd_result = l->last_cmd_result;
    out->learn_state = l->ranging.learn.state;
    out->learn_percent = dl_learn_percent(&l->ranging, now_ms);
    if (on) {
        out->flags |= DL_FLAG_RANGING_ON;
    }
    if (l->config_unsaved) {
        out->flags |= DL_FLAG_CONFIG_UNSAVED;
    }
    if (on && l->prx_held) {
        out->flags |= DL_FLAG_PRX_HELD;
    }
    const bool lidar = l->config.lidar.type != DL_LIDAR_NONE;
    const bool lidar_alive = lidar && dl_lidar_alive(&l->lidar, now_ms, DL_SENSOR_DEAD_MS);
    if (lidar) {
        out->lidar_type = l->lidar.packets > 0 ? l->lidar_type : l->config.lidar.type;
        out->lidar_errors = l->lidar.errors;
    }
    if (lidar_alive) {
        out->flags |= DL_FLAG_LIDAR_OK;
        out->lidar_turns = dl_lidar_turns(&l->lidar);
        out->lidar_points = l->lidar.turn.used;
        out->lidar_noise = l->lidar.turn.noise;
    }
    if (l->supply.on) {
        out->flags |= DL_FLAG_LIDAR_POWER;
    }
    const bool lidar_failed = on && lidar && !lidar_alive && (l->supply.failed || !starting);
    give(l, DL_LOCK_RANGING);

    const uint8_t failed = (uint8_t)(out->sensors_fitted & (uint8_t)~out->sensors_ok);
    out->fault_code = fault_code(servo_fault, board.sensor_rail_fault,
                                 on && !starting ? failed : 0, lidar_failed);
    out->flags |= (uint16_t)((board.pairing_open ? DL_FLAG_PAIRING_OPEN : 0) |
                             (board.sensor_power ? DL_FLAG_SENSOR_POWER : 0) |
                             (board.sensor_rail_fault ? DL_FLAG_SENSOR_FAULT : 0) |
                             (servo_fault ? DL_FLAG_SERVO_FAULT : 0) |
                             (board.wifi_on ? DL_FLAG_WIFI_ON : 0));
    out->ble_payload = board.ble_payload;
    out->ble_interval = board.ble_interval;
    out->ble_phy = board.ble_phy;
}

void dl_link_get_info(dl_link_t *l, dl_info_t *out)
{
    memset(out, 0, sizeof(*out));
    out->version = DL_PROTOCOL_VERSION;
    out->board = l->identity.board;
    out->fw_major = DL_FW_MAJOR;
    out->fw_minor = DL_FW_MINOR;
    out->fw_patch = DL_FW_PATCH;
    memcpy(out->device_id, l->identity.device_id, sizeof(out->device_id));
    memcpy(out->build, l->identity.build, sizeof(out->build));
    out->build[sizeof(out->build) - 1] = '\0';

    take(l, DL_LOCK_RANGING);
    out->airframe = l->config.airframe;
    out->ranging_hz = l->config.rate_hz;
    out->range_min_mm = l->config.min_mm;
    out->range_max_mm = l->config.max_mm;
    memcpy(out->sensors, l->ranging.mount, sizeof(out->sensors));
    out->lidar = dl_config_lidar(&l->config, l->lidar_type);
    out->flags = (uint8_t)((l->identity.wifi_supported ? DL_INFO_WIFI : 0) |
                           (l->config.custom_layout ? DL_INFO_LAYOUT_CUSTOM : 0) |
                           (dl_layout_provisional(l->config.airframe) ? DL_INFO_LAYOUT_PROVISIONAL
                                                                      : 0));
    give(l, DL_LOCK_RANGING);
}

/* ---- hardware side --------------------------------------------------------------- */

void dl_link_set_board(dl_link_t *l, const dl_board_state_t *state, uint32_t now_ms)
{
    take(l, DL_LOCK_DOWN);
    l->board = *state;
    if (dl_servo_watch(&l->servo, state->servo_rail_fault, now_ms)) {
        l->status_sent_ms = now_ms - DL_STATUS_MS; /* tell the phone at once */
    }
    give(l, DL_LOCK_DOWN);
}

dl_todo_t dl_link_take_todo(dl_link_t *l)
{
    take(l, DL_LOCK_RANGING);
    const dl_todo_t todo = l->todo;
    memset(&l->todo, 0, sizeof(l->todo));
    give(l, DL_LOCK_RANGING);
    return todo;
}

void dl_link_get_config(dl_link_t *l, dl_config_t *out)
{
    take(l, DL_LOCK_RANGING);
    *out = l->config;
    give(l, DL_LOCK_RANGING);
}

void dl_link_config_saved(dl_link_t *l, const dl_config_t *saved)
{
    take(l, DL_LOCK_RANGING);
    /* they may have been changed again while they were written */
    l->config_unsaved = memcmp(saved, &l->config, sizeof(*saved)) != 0;
    give(l, DL_LOCK_RANGING);
}

/* ---- status LED --------------------------------------------------------------------- */

static bool blink(uint32_t now_ms, uint32_t period_ms, uint32_t on_ms)
{
    return now_ms % period_ms < on_ms;
}

/* n flashes, a quarter second on and off. */
static bool flashes(uint32_t t_ms, uint8_t n)
{
    return t_ms < (uint32_t)n * 500u && t_ms % 500u < 250u;
}

uint8_t dl_led_rgb(uint16_t flags, uint8_t fault_code, uint32_t now_ms)
{
    if (fault_code != 0) {
        /* pause, count, pause, then two seconds of the normal colour */
        const uint32_t count_ms = (uint32_t)fault_code * 500u;
        const uint32_t t = now_ms % (count_ms + 3000u);
        if (t < 500u) {
            return 0;
        }
        if (t < 500u + count_ms) {
            return flashes(t - 500u, fault_code) ? DL_LED_RED : 0;
        }
        if (t < 1000u + count_ms) {
            return 0;
        }
    }
    if (flags & DL_FLAG_PAIRING_OPEN) {
        return blink(now_ms, 200, 100) ? DL_LED_BLUE : 0;
    }
    if (flags & DL_FLAG_PHONE_READY) {
        return (flags & DL_FLAG_FC_HEARD) ? DL_LED_GREEN : (DL_LED_RED | DL_LED_GREEN);
    }
    return blink(now_ms, 1000, 200) ? DL_LED_BLUE : 0;
}

bool dl_led_single(uint16_t flags, uint8_t fault_code, uint32_t now_ms)
{
    if (fault_code != 0) {
        /* one long flash, then the count */
        const uint32_t count_ms = (uint32_t)fault_code * 500u;
        const uint32_t t = now_ms % (count_ms + 2500u);
        if (t < 1000u) {
            return true;
        }
        return t >= 1500u && flashes(t - 1500u, fault_code);
    }
    if (flags & DL_FLAG_PAIRING_OPEN) {
        return blink(now_ms, 200, 100);
    }
    if (flags & DL_FLAG_PHONE_READY) {
        /* steady; short gaps while the flight controller is silent */
        return (flags & DL_FLAG_FC_HEARD) ? true : blink(now_ms, 1000, 900);
    }
    return blink(now_ms, 1000, 200);
}
