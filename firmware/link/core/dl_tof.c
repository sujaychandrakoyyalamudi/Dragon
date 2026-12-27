#include "dl_tof.h"

#include <string.h>

static uint32_t since(uint32_t now_ms, uint32_t then_ms)
{
    return now_ms - then_ms;
}

static bool reached(uint32_t now_ms, uint32_t due_ms)
{
    return (int32_t)(now_ms - due_ms) >= 0;
}

/* Pause before the next try; n = failures in a row, from 1. */
static uint32_t start_pause(uint8_t n)
{
    static const uint16_t pause_ms[] = {1000, 2000, 5000, 10000};
    const uint8_t last = sizeof(pause_ms) / sizeof(pause_ms[0]) - 1u;
    return pause_ms[n > last ? last : (n > 0 ? n - 1u : 0u)];
}

static uint32_t rail_pause(uint8_t n)
{
    static const uint16_t pause_ms[] = {2000, 5000, 10000, 30000};
    const uint8_t last = sizeof(pause_ms) / sizeof(pause_ms[0]) - 1u;
    return pause_ms[n > last ? last : (n > 0 ? n - 1u : 0u)];
}

void dl_tof_init(dl_tof_t *t, bool has_switch, uint32_t now_ms)
{
    memset(t, 0, sizeof(*t));
    t->has_switch = has_switch;
    t->power = !has_switch;
    t->power_ms = now_ms;
}

/* Returns the sensor's bit if it was delivering until now. */
static uint8_t leave(dl_tof_t *t, unsigned s, uint8_t state, uint32_t due_ms)
{
    dl_tof_sensor_t *p = &t->sensor[s];
    const bool was = p->state == DL_TOF_RUNNING && p->delivering;
    p->state = state;
    p->due_ms = due_ms;
    p->delivering = false;
    return (uint8_t)(was ? 1u << s : 0u);
}

static void count_failure(dl_tof_sensor_t *p)
{
    if (p->failures < 0xFFu) {
        p->failures++;
    }
}

static uint8_t switch_off(dl_tof_t *t, uint32_t pause_ms, uint32_t now_ms)
{
    uint8_t lost = 0;
    t->power = false;
    t->power_ms = now_ms;
    t->pause_ms = pause_ms;
    t->fault = false;
    for (unsigned s = 0; s < DL_SENSOR_COUNT; s++) {
        if (t->sensor[s].state != DL_TOF_OFF) {
            lost |= leave(t, s, DL_TOF_WAITING, now_ms);
        }
    }
    return lost;
}

static uint8_t supply(dl_tof_t *t, bool wanted, bool fault, bool armed, uint32_t now_ms)
{
    if (!t->has_switch) {
        return 0;
    }
    if (!t->power) {
        if (wanted && since(now_ms, t->power_ms) >= t->pause_ms) {
            t->power = true;
            t->power_ms = now_ms;
        }
        return 0;
    }
    if (!wanted) {
        t->rail_trips = 0;
        return switch_off(t, DL_TOF_IDLE_MS, now_ms);
    }

    if (fault && !t->fault) {
        t->fault_ms = now_ms;
    }
    t->fault = fault;
    if (fault) {
        if (since(now_ms, t->fault_ms) < DL_TOF_FAULT_MS) {
            return 0;
        }
        if (t->rail_trips < 0xFFu) {
            t->rail_trips++;
        }
        return switch_off(t, rail_pause(t->rail_trips), now_ms);
    }
    if (since(now_ms, t->power_ms) >= DL_TOF_PROVEN_MS) {
        t->rail_trips = 0;
    }

    bool stuck = false;
    bool trouble = false;
    for (unsigned s = 0; s < DL_SENSOR_COUNT; s++) {
        const dl_tof_sensor_t *p = &t->sensor[s];
        if (p->state != DL_TOF_OFF) {
            stuck = stuck || p->failures >= DL_TOF_STUCK;
            trouble = trouble || p->failures > 0 || p->state != DL_TOF_RUNNING ||
                      since(now_ms, p->since_ms) < DL_TOF_PROVEN_MS;
        }
    }
    if (!trouble) {
        t->cycles = 0;
    }
    if (stuck && !armed && t->cycles < DL_TOF_CYCLES) {
        t->cycles++;
        for (unsigned s = 0; s < DL_SENSOR_COUNT; s++) {
            t->sensor[s].failures = 0;
        }
        return switch_off(t, DL_TOF_OFF_MS, now_ms);
    }
    return 0;
}

bool dl_tof_rail_fault(const dl_tof_t *t)
{
    return t->fault || t->rail_trips > 0;
}

uint8_t dl_tof_tick(dl_tof_t *t, uint8_t wanted, uint8_t rate_hz, bool fault, bool armed,
                    uint32_t now_ms)
{
    uint8_t lost = 0;
    if (rate_hz != t->rate_hz) {
        t->rate_hz = rate_hz; /* the sensors take a new rate only before they start */
        lost |= dl_tof_restart(t, 0xFF, now_ms);
    }
    lost |= supply(t, wanted != 0, fault, armed, now_ms);

    for (unsigned s = 0; s < DL_SENSOR_COUNT; s++) {
        dl_tof_sensor_t *p = &t->sensor[s];
        if (!(wanted & (1u << s))) {
            if (p->state != DL_TOF_OFF) {
                lost |= leave(t, s, DL_TOF_OFF, now_ms);
                p->failures = 0;
            }
            continue;
        }
        if (p->state == DL_TOF_OFF) {
            p->state = DL_TOF_WAITING;
            p->due_ms = now_ms;
        }
        if (p->state != DL_TOF_RUNNING) {
            continue;
        }
        if (since(now_ms, p->frame_ms) >= (p->delivering ? DL_TOF_SILENT_MS : DL_TOF_FIRST_MS)) {
            count_failure(p);
            lost |= leave(t, s, DL_TOF_WAITING, now_ms + start_pause(p->failures));
        } else if (since(now_ms, p->since_ms) >= DL_TOF_PROVEN_MS) {
            p->failures = 0;
        }
    }
    return lost;
}

uint8_t dl_tof_restart(dl_tof_t *t, uint8_t sensors, uint32_t now_ms)
{
    uint8_t lost = 0;
    if (sensors != 0) {
        t->cycles = 0;
    }
    for (unsigned s = 0; s < DL_SENSOR_COUNT; s++) {
        if ((sensors & (1u << s)) && t->sensor[s].state != DL_TOF_OFF) {
            lost |= leave(t, s, DL_TOF_WAITING, now_ms);
            t->sensor[s].failures = 0;
        }
    }
    return lost;
}

int dl_tof_look(dl_tof_t *t, uint32_t now_ms)
{
    int best = -1;
    for (int s = 0; s < DL_SENSOR_COUNT; s++) {
        const dl_tof_sensor_t *p = &t->sensor[s];
        if (p->state == DL_TOF_RUNNING && reached(now_ms, p->due_ms) &&
            (best < 0 || (int32_t)(p->due_ms - t->sensor[best].due_ms) < 0)) {
            best = s;
        }
    }
    if (best >= 0) {
        t->sensor[best].reading = true;
        t->sensor[best].look_ms = now_ms;
    }
    return best;
}

void dl_tof_looked(dl_tof_t *t, int sensor, dl_tof_result_t result, uint32_t now_ms)
{
    if (sensor < 0 || sensor >= DL_SENSOR_COUNT) {
        return;
    }
    dl_tof_sensor_t *p = &t->sensor[sensor];
    p->reading = false;
    if (result == DL_TOF_ERROR) {
        p->errors++;
    }
    if (p->state != DL_TOF_RUNNING) {
        return; /* it was stopped in the meantime */
    }
    if (result != DL_TOF_FRAME) {
        p->waited = result == DL_TOF_NOTHING_NEW;
        p->early_ms = p->look_ms;
        p->due_ms = now_ms + DL_TOF_LOOK_MS;
        return;
    }
    /* Each sensor measures on its own clock, so its rhythm has to be found and
     * followed. If the look before this one was too early, the frame has just come and
     * the next one is a period away; 3 % less allow for the clock's error. If the first
     * look found the frame, it may have been waiting for a while: look clearly earlier
     * next time, until a look is too early again. Always count from the looks, never
     * from now, or every delay on the bus would stay for good. */
    const uint32_t period = 1000u / (t->rate_hz > 0 ? t->rate_hz : 1u);
    p->due_ms = p->waited ? p->early_ms + period - period / 32u : p->due_ms + period - period / 8u;
    if (reached(now_ms, p->due_ms)) {
        p->due_ms = now_ms; /* the bus is too slow: the others have waited longer */
    }
    p->waited = false;
    p->frame_ms = now_ms;
    p->delivering = true;
    p->frames++;
}

int dl_tof_start(dl_tof_t *t, uint32_t now_ms)
{
    if (!t->power || since(now_ms, t->power_ms) < DL_TOF_SETTLE_MS) {
        return -1;
    }
    int best = -1;
    for (int s = 0; s < DL_SENSOR_COUNT; s++) {
        const dl_tof_sensor_t *p = &t->sensor[s];
        if (p->state == DL_TOF_WAITING && !p->reading && reached(now_ms, p->due_ms) &&
            (best < 0 || (int32_t)(p->due_ms - t->sensor[best].due_ms) < 0)) {
            best = s;
        }
    }
    if (best >= 0) {
        t->sensor[best].state = DL_TOF_STARTING;
        t->sensor[best].starts++;
    }
    return best;
}

void dl_tof_started(dl_tof_t *t, int sensor, bool ok, uint32_t now_ms)
{
    if (sensor < 0 || sensor >= DL_SENSOR_COUNT ||
        t->sensor[sensor].state != DL_TOF_STARTING) {
        return; /* its supply went off, or it is no longer wanted */
    }
    dl_tof_sensor_t *p = &t->sensor[sensor];
    if (ok) {
        p->state = DL_TOF_RUNNING;
        p->delivering = false;
        p->waited = false;
        p->since_ms = now_ms;
        p->frame_ms = now_ms;
        p->due_ms = now_ms + DL_TOF_LOOK_MS;
        return;
    }
    p->errors++;
    count_failure(p);
    (void)leave(t, (unsigned)sensor, DL_TOF_WAITING, now_ms + start_pause(p->failures));
}
