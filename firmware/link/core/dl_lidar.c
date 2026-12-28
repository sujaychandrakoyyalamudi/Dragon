#include "dl_lidar.h"

#include <math.h>
#include <string.h>

/* Packet: 0x54, 0x2C, speed (deg/s), start angle, 12 x (distance in mm,
 * intensity), end angle, time stamp, checksum. Little-endian, angles in cdeg. */
#define HEAD 0x54u
#define VERLEN 0x2Cu /* packet type 1, 12 points */

#define TURN 36000u /* cdeg */
#define TAIL 18000
#define DEG_PER_RAD 57.295779513f

/*
 * The noise filter
 *
 * In bright light these LiDARs report returns that are not there, mostly near
 * ones. They are single points or a few in a row, while a real thing gives a row
 * of points at nearly the same distance, turn after turn. The maker's filter for
 * the LD06/LD19 groups neighbouring returns and drops small groups unless they
 * are bright; users found that chance groups of three or four still get through
 * for a single turn. ArduPilot would remember each of them for a second. So this
 * filter additionally wants to see a small group twice, unless it is bright.
 *
 *   group    neighbours whose distances differ by at most 3 cm or 3 %
 *   real     more than 15 points, or bright on average
 *   noise    fewer than min_points points, one more within 2 m; or near and dark
 *   the rest real if there was a group in about that place in one of the two
 *            turns before
 *
 * Within 2 m chance groups are the most likely and a real thing covers more
 * points; besides, the sensor ring sees that far. The built-in min_points is 3
 * for the STL-27L, which costs nothing because its points are so dense. The LD19
 * gets 2, or it would miss a 10 cm trunk 4 m away.
 *
 * "About that place" has to allow for the drone's own movement between turns:
 * 10 degrees to either side, 30 cm farther away and 1.5 m nearer per turn, which
 * is 15 m/s at ten turns a second.
 */
#define GROUP_MM 30u
#define GROUP_PERCENT 3u
#define NEAR_MM 2000u
#define SUSPECT_MM 5000u /* the maker's filters, too, look only at nearer returns */
#define PLACE_DEG 10
#define PLACE_FARTHER_MM 300u
#define PLACE_NEARER_MM 1500u

#define SPAN_MAX_CDEG 2000u /* no LiDAR of the family covers more with twelve points */
#define SPEED_MAX 7200u     /* deg/s; the datasheets allow up to 13 turns a second */

#define HOLE_CDEG 9000u /* a turn that misses more than this does not count as alive */
#define JITTER_CDEG 200u /* angles may step back this much without being a new turn */

enum { GROUP_NONE = 0, GROUP_OPEN = 1, GROUP_SURE = 2 };

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

uint8_t dl_lidar_crc(const uint8_t *data, size_t len)
{
    /* four bits at a time */
    static const uint8_t table[16] = {0x00, 0x4D, 0x9A, 0xD7, 0x79, 0x34, 0xE3, 0xAE,
                                      0xF2, 0xBF, 0x68, 0x25, 0x8B, 0xC6, 0x11, 0x5C};
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        crc = (uint8_t)((uint8_t)(crc << 4) ^ table[crc >> 4]);
        crc = (uint8_t)((uint8_t)(crc << 4) ^ table[crc >> 4]);
    }
    return crc;
}

void dl_lidar_fill_defaults(dl_lidar_setup_t *s, uint8_t type, uint16_t min_mm)
{
    const bool ld19 = type == DL_LIDAR_LD19;
    if (s->min_mm == 0) {
        s->min_mm = min_mm;
    }
    if (s->max_mm == 0) {
        s->max_mm = ld19 ? 12000 : 25000;
    }
    if (s->bright == 0) {
        s->bright = ld19 ? 220 : 30;
    }
    if (s->dark == 0) {
        s->dark = ld19 ? 15 : 10;
    }
    if (s->min_points == 0) {
        s->min_points = ld19 ? 2 : 3;
    }
    if (s->turns == 0) {
        s->turns = 2;
    }
}

void dl_lidar_init(dl_lidar_t *l, const dl_lidar_setup_t *setup)
{
    const uint32_t errors = l->errors;
    memset(l, 0, sizeof(*l));
    l->errors = errors;
    l->setup = *setup;
    /* Upright, the beam turns clockwise like bearings do. Upside down it turns
     * the other way: bearing = yaw - angle. Counting in the direction of rotation
     * keeps both cases the same.
     *
     * The count starts at the tail, and so does a turn. A thin thing on the border
     * between two turns is hit just before it in one turn and just after it in the
     * next, so that some turns do not contain it at all. That must not happen
     * straight ahead. */
    const int32_t yaw = setup->yaw_cdeg;
    const int32_t shift = ((setup->flags & DL_LIDAR_INVERTED) ? -yaw : yaw) + TAIL;
    l->shift = (uint16_t)((shift + 2 * (int32_t)TURN) % (int32_t)TURN);
}

/* ---- the turn ------------------------------------------------------------- */

/* A return that counts: moves it from the LiDAR to the centre of the drone. */
static void place(dl_lidar_t *l, dl_lidar_point_t p)
{
    const float sign = (l->setup.flags & DL_LIDAR_INVERTED) ? -1.0f : 1.0f;
    const float a = sign * (float)((int32_t)p.at - TAIL) * (0.01f / DEG_PER_RAD);
    const float x = (float)l->setup.x_mm + (float)p.mm * cosf(a);
    const float y = (float)l->setup.y_mm + (float)p.mm * sinf(a);
    const float r = sqrtf(x * x + y * y);
    float deg = atan2f(y, x) * DEG_PER_RAD;
    if (deg < 0.0f) {
        deg += 360.0f;
    }
    uint32_t n = (uint32_t)(deg * 2.0f);
    if (n >= DL_LIDAR_CELLS) {
        n = 0; /* rounding just below 360 */
    }
    const uint16_t mm = r >= 65535.0f ? 65535u : r < 1.0f ? 1u : (uint16_t)r;
    if (l->cell[n] == 0 || mm < l->cell[n]) {
        l->cell[n] = mm;
    }
    l->used++;
}

static void remember(dl_lidar_t *l, dl_lidar_point_t p)
{
    uint16_t *cell = &l->seen[l->seen_now][p.at / 100u];
    if (*cell == 0 || p.mm < *cell) {
        *cell = p.mm;
    }
}

/* Was there a group in about this place in one of the two turns before? */
static bool seen_before(const dl_lidar_t *l, dl_lidar_point_t p)
{
    for (uint32_t back = 1; back <= 2; back++) {
        const uint16_t *seen = l->seen[(l->seen_now + 3u - back) % 3u];
        const uint32_t farthest = (uint32_t)p.mm + back * PLACE_NEARER_MM;
        for (int32_t o = -PLACE_DEG; o <= PLACE_DEG; o++) {
            const uint32_t mm = seen[((int32_t)(p.at / 100u) + o + 360) % 360];
            if (mm != 0 && mm + PLACE_FARTHER_MM >= p.mm && mm <= farthest) {
                return true;
            }
        }
    }
    return false;
}

/* Decides about the group that just ended. */
static void close_group(dl_lidar_t *l)
{
    if (l->group_state == GROUP_OPEN) {
        const uint32_t n = l->group_len;
        const uint32_t mm = l->group[0].mm;
        const uint32_t needed = l->setup.min_points + (mm < NEAR_MM ? 1u : 0u);
        const bool bright = l->group_light >= l->setup.bright * n;
        const bool noise =
            n < needed || (mm < SUSPECT_MM && l->group_light <= l->setup.dark * n);
        const bool keep =
            bright || (!noise && (l->setup.turns < 2 || seen_before(l, l->group[n / 2u])));
        for (uint32_t i = 0; i < n; i++) {
            if (keep || !noise) {
                remember(l, l->group[i]);
            }
            if (keep) {
                place(l, l->group[i]);
            }
        }
        if (!keep) {
            l->noise = (uint16_t)(l->noise + n);
        }
    }
    l->group_state = GROUP_NONE;
    l->group_len = 0;
    l->group_light = 0;
}

static void add_to_group(dl_lidar_t *l, dl_lidar_point_t p, uint8_t intensity)
{
    l->group_last = p;
    if (l->group_state == GROUP_SURE) {
        remember(l, p);
        place(l, p);
        return;
    }
    l->group_state = GROUP_OPEN;
    l->group[l->group_len++] = p;
    l->group_light += intensity;
    if (l->group_len == DL_LIDAR_SURE) {
        for (uint32_t i = 0; i < DL_LIDAR_SURE; i++) {
            remember(l, l->group[i]);
            place(l, l->group[i]);
        }
        l->group_state = GROUP_SURE;
    }
}

/* Ends the turn once the tail was passed and no undecided group is left. */
static void end_turn(dl_lidar_t *l, uint32_t now_ms)
{
    if (!l->tail_passed || l->group_state == GROUP_OPEN) {
        return;
    }
    if (l->whole) {
        dl_lidar_turn_t *t = &l->turn;
        const uint32_t took = (uint32_t)(now_ms - l->begin_ms);
        memcpy(t->mm, l->cell, sizeof(t->mm));
        t->sequence++;
        t->time_ms = now_ms;
        t->duration_ms = took > 0xFFFFu ? 0xFFFFu : (uint16_t)took;
        t->used = l->used;
        t->noise = l->noise;
        t->missing_cdeg = l->missing;
        if (l->missing <= HOLE_CDEG) {
            l->good = true;
            l->good_ms = now_ms;
        }
    }
    memset(l->cell, 0, sizeof(l->cell));
    l->used = 0;
    l->noise = 0;
    l->missing = l->missing_next;
    l->missing_next = 0;
    l->begin_ms = now_ms;
    l->whole = true;
    l->tail_passed = false;
    l->seen_now = (uint8_t)((l->seen_now + 1u) % 3u);
    memset(l->seen[l->seen_now], 0, sizeof(l->seen[l->seen_now]));
}

static uint32_t turned(uint16_t from, uint16_t to)
{
    return ((uint32_t)to + TURN - from) % TURN;
}

static bool joins(const dl_lidar_t *l, dl_lidar_point_t p)
{
    const uint32_t last = l->group_last.mm;
    const uint32_t percent = last * GROUP_PERCENT / 100u;
    const uint32_t tolerance = percent > GROUP_MM ? percent : GROUP_MM;
    const uint32_t apart = p.mm > last ? p.mm - last : last - p.mm;
    return l->group_state != GROUP_NONE && apart <= tolerance;
}

static void on_point(dl_lidar_t *l, dl_lidar_point_t p, uint8_t intensity, uint32_t now_ms)
{
    if (l->started) {
        uint32_t moved = turned(l->last_at, p.at);
        if (moved > TURN - JITTER_CDEG) {
            moved = 0;
            p.at = l->last_at;
        }
        const bool passed = p.at < l->last_at;
        if (moved > l->max_gap) { /* packets are missing */
            if (passed) {
                l->missing = (uint16_t)(l->missing + (TURN - l->last_at));
                l->missing_next = p.at;
            } else {
                l->missing = (uint16_t)(l->missing + moved);
            }
        }
        if (l->group_state != GROUP_NONE && turned(l->group_last.at, p.at) > l->max_gap) {
            close_group(l);
        }
        l->tail_passed = l->tail_passed || passed;
    }
    l->started = true;
    l->last_at = p.at;

    const bool valid = p.mm >= l->setup.min_mm && p.mm <= l->setup.max_mm;
    if (valid && !joins(l, p)) {
        close_group(l);
    }
    end_turn(l, now_ms);
    if (valid) {
        add_to_group(l, p, intensity);
        end_turn(l, now_ms);
    }
}

/* ---- packets ---------------------------------------------------------------- */

/* Angle covered by the packet in the buffer. */
static uint32_t span_of(const dl_lidar_t *l)
{
    return turned((uint16_t)(rd16(l->buf + 4) % TURN), (uint16_t)(rd16(l->buf + 42) % TURN));
}

/* Eight bits of checksum let one packet in 256 wrong ones through; impossible
 * values catch most of those. */
static bool packet_good(const dl_lidar_t *l)
{
    return dl_lidar_crc(l->buf, DL_LIDAR_PACKET - 1u) == l->buf[DL_LIDAR_PACKET - 1u] &&
           rd16(l->buf + 2) <= SPEED_MAX && span_of(l) <= SPAN_MAX_CDEG;
}

static void on_packet(dl_lidar_t *l, uint32_t now_ms)
{
    const uint32_t start = rd16(l->buf + 4) % TURN;
    const uint32_t span = span_of(l);
    l->packets++;
    l->speed = rd16(l->buf + 2);
    l->max_gap = (uint16_t)(span * 5u / 22u + 1u);
    for (uint32_t i = 0; i < DL_LIDAR_POINTS; i++) {
        const uint8_t *raw = l->buf + 6u + 3u * i;
        const uint32_t at = start + l->shift + span * i / (DL_LIDAR_POINTS - 1u);
        const dl_lidar_point_t p = {(uint16_t)(at % TURN), rd16(raw)};
        on_point(l, p, raw[2], now_ms);
    }
}

/* The buffer does not begin with a good packet: move on to the next place where
 * one could begin. */
static void resync(dl_lidar_t *l)
{
    if (l->in_sync) {
        l->in_sync = false;
        l->errors++;
    }
    uint8_t i = 1;
    while (i < l->len &&
           !(l->buf[i] == HEAD && (i + 1u == l->len || l->buf[i + 1u] == VERLEN))) {
        i++;
    }
    l->len = (uint8_t)(l->len - i);
    memmove(l->buf, l->buf + i, l->len);
}

bool dl_lidar_feed(dl_lidar_t *l, const uint8_t *data, size_t len, uint32_t now_ms)
{
    const uint16_t before = l->turn.sequence;
    for (size_t i = 0; i < len; i++) {
        l->buf[l->len++] = data[i];
        if ((l->len == 1 && l->buf[0] != HEAD) || (l->len == 2 && l->buf[1] != VERLEN)) {
            resync(l);
        } else if (l->len == DL_LIDAR_PACKET) {
            if (packet_good(l)) {
                l->in_sync = true;
                l->len = 0;
                on_packet(l, now_ms);
            } else {
                resync(l);
            }
        }
    }
    return l->turn.sequence != before;
}

/* ---- results ------------------------------------------------------------------ */

bool dl_lidar_alive(const dl_lidar_t *l, uint32_t now_ms, uint32_t max_age_ms)
{
    return l->good && (uint32_t)(now_ms - l->good_ms) <= max_age_ms;
}

uint16_t dl_lidar_turns(const dl_lidar_t *l)
{
    return (uint16_t)(l->speed * 100u / 360u);
}

float dl_lidar_reach(const dl_lidar_t *l)
{
    const float x = (float)l->setup.x_mm;
    const float y = (float)l->setup.y_mm;
    const float z = (float)l->setup.z_mm;
    return 0.001f * ((float)l->setup.max_mm + sqrtf(x * x + y * y + z * z));
}

float dl_lidar_nearest(const dl_lidar_t *l, uint8_t sector, dl_vec3_t *point)
{
    const uint32_t width = DL_LIDAR_CELLS / DL_SECTORS;
    uint32_t best = 0; /* mm */
    uint32_t best_n = 0;
    for (uint32_t i = 0; i < width; i++) {
        const uint32_t n =
            (sector * width + i + DL_LIDAR_CELLS - width / 2u) % DL_LIDAR_CELLS;
        const uint32_t mm = l->turn.mm[n];
        if (mm != 0 && (best == 0 || mm < best)) {
            best = mm;
            best_n = n;
        }
    }
    if (best == 0) {
        return 0.0f;
    }
    const float r = (float)best * 0.001f;
    const float a = ((float)best_n + 0.5f) * (0.5f / DEG_PER_RAD);
    point->x = r * cosf(a);
    point->y = r * sinf(a);
    point->z = (float)l->setup.z_mm * 0.001f;
    return sqrtf(r * r + point->z * point->z);
}

size_t dl_lidar_scan(const dl_lidar_t *l, uint8_t bin_deg, dl_scan_t *out)
{
    const dl_lidar_turn_t *t = &l->turn;
    memset(out, 0, sizeof(*out));
    out->version = DL_PROTOCOL_VERSION;
    out->flags = (uint8_t)((t->missing_cdeg > 100u * bin_deg ? DL_SCAN_PARTIAL : 0) |
                           ((l->setup.flags & DL_LIDAR_INVERTED) ? DL_SCAN_COUNTERCLOCKWISE : 0));
    out->sequence = t->sequence;
    out->time_ms = t->time_ms;
    out->turn_ms = t->duration_ms;
    out->bin_deg = bin_deg;
    out->count = (uint8_t)(360u / bin_deg);
    for (uint32_t b = 0; b < out->count; b++) {
        /* half a bin to either side of b * bin_deg, that is bin_deg cells each way */
        uint32_t best = 0;
        for (uint32_t i = 0; i < 2u * bin_deg; i++) {
            const uint32_t n =
                (2u * b * bin_deg + i + DL_LIDAR_CELLS - bin_deg) % DL_LIDAR_CELLS;
            const uint32_t mm = t->mm[n];
            if (mm != 0 && (best == 0 || mm < best)) {
                best = mm;
            }
        }
        if (best != 0) {
            const uint32_t steps = best / DL_SCAN_STEP_MM;
            out->bin[b] = steps < 1u ? 1u : steps > 255u ? 255u : (uint8_t)steps;
        }
    }
    return offsetof(dl_scan_t, bin) + out->count;
}
