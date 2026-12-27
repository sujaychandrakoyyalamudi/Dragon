#include "dl_power.h"

#include <string.h>

bool dl_servo_watch(dl_servo_watch_t *w, bool low, uint32_t now_ms)
{
    const bool was = w->fault;
    if (low) {
        if (!w->low && w->count < 0xFFFFu) {
            w->count++;
        }
        w->fault = true;
        w->last_ms = now_ms;
    } else if ((uint32_t)(now_ms - w->last_ms) >= DL_SERVO_LATCH_MS) {
        w->fault = false;
    }
    w->low = low;
    return w->fault && !was;
}

void dl_lidar_supply_init(dl_lidar_supply_t *s, bool always_on, uint32_t now_ms)
{
    memset(s, 0, sizeof(*s));
    s->always_on = always_on;
    s->since_ms = now_ms;
}

void dl_lidar_supply_again(dl_lidar_supply_t *s, uint32_t now_ms)
{
    if (s->on) {
        s->on = false;
        s->since_ms = now_ms;
    }
    s->running = false;
    s->failed = false;
    s->retries = 0;
}

static bool tune(dl_lidar_supply_t *s, uint8_t listen, uint32_t now_ms)
{
    s->listen = listen;
    s->tuned_ms = now_ms;
    s->packets = 0;
    return true;
}

static bool start(dl_lidar_supply_t *s, uint32_t now_ms)
{
    s->on = true;
    s->rest = true;
    s->running = false;
    s->since_ms = now_ms;
    return tune(s, s->type == DL_LIDAR_LD19 ? DL_LIDAR_LD19 : DL_LIDAR_STL27L, now_ms);
}

bool dl_lidar_supply(dl_lidar_supply_t *s, uint8_t type, uint32_t packets, bool servo_fault,
                     uint32_t now_ms)
{
    if (type != s->type) {
        s->type = type;
        dl_lidar_supply_again(s, now_ms);
    }
    if (type == DL_LIDAR_NONE) {
        return false;
    }

    const uint32_t since = (uint32_t)(now_ms - s->since_ms);
    if (!s->on) {
        const uint32_t pause = s->rest ? DL_LIDAR_REST_MS : DL_LIDAR_BOOT_MS;
        if (!s->always_on && (s->failed || servo_fault || since < pause)) {
            return false;
        }
        return start(s, now_ms);
    }

    if (packets < s->packets) {
        s->packets = 0; /* somebody else reset the counter */
    }
    if (packets - s->packets >= DL_LIDAR_HEARD) {
        s->packets = packets;
        s->heard_ms = now_ms;
        if (!s->running) {
            s->running = true;
            s->running_ms = now_ms;
            s->failed = false;
        }
    }
    if (s->running) {
        if ((uint32_t)(now_ms - s->running_ms) >= DL_LIDAR_PROVEN_MS) {
            s->retries = 0;
        }
        if ((uint32_t)(now_ms - s->heard_ms) < DL_LIDAR_SILENT_MS) {
            return false;
        }
    } else if (since < DL_LIDAR_START_MS) {
        if (type == DL_LIDAR_AUTO && (uint32_t)(now_ms - s->tuned_ms) >= DL_LIDAR_LISTEN_MS) {
            return tune(s, s->listen == DL_LIDAR_LD19 ? DL_LIDAR_STL27L : DL_LIDAR_LD19, now_ms);
        }
        return false;
    }

    /* Silent for too long. */
    if (s->retries < DL_LIDAR_RETRIES) {
        s->retries++;
    } else {
        s->failed = true;
    }
    if (s->always_on) {
        return start(s, now_ms); /* all it can do is go on listening */
    }
    s->on = false;
    s->running = false;
    s->since_ms = now_ms;
    return false;
}
