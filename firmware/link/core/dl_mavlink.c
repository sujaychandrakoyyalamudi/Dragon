#include "dl_mavlink.h"

#include <string.h>

#include "dragon_link_protocol.h"

/* ---- message table ------------------------------------------------------- */

const dl_msg_entry_t *dl_msg_find(uint32_t id)
{
    size_t lo = 0;
    size_t hi = dl_msg_table_len;
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2;
        if (dl_msg_table[mid].id < id) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    if (lo < dl_msg_table_len && dl_msg_table[lo].id == id) {
        return &dl_msg_table[lo];
    }
    return NULL;
}

/* ---- checksum ------------------------------------------------------------ */

uint16_t dl_crc_update(uint16_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t t = (uint8_t)(data[i] ^ (uint8_t)(crc & 0xFFu));
        t = (uint8_t)(t ^ (uint8_t)(t << 4));
        crc = (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
    }
    return crc;
}

/* ---- parser -------------------------------------------------------------- */

static bool is_stx(uint8_t b)
{
    return b == DL_MAV_STX_V1 || b == DL_MAV_STX_V2;
}

typedef enum { HEAD_BAD, HEAD_SHORT, HEAD_OK } head_t;

/* Length of the frame that starts at b[0], once enough of it is there. */
static head_t frame_length(const uint8_t *b, uint16_t available, uint16_t *need)
{
    if (b[0] == DL_MAV_STX_V1) {
        if (available < 6) {
            return HEAD_SHORT;
        }
        *need = (uint16_t)(8u + b[1]);
        return HEAD_OK;
    }
    if (available >= 3 && (b[2] & (uint8_t)~DL_MAV_IFLAG_SIGNED) != 0) {
        return HEAD_BAD; /* incompatible flags we do not know: length is unknowable */
    }
    if (available < 10) {
        return HEAD_SHORT;
    }
    *need = (uint16_t)(12u + b[1] + ((b[2] & DL_MAV_IFLAG_SIGNED) ? 13u : 0u));
    return HEAD_OK;
}

static void discard(dl_parser_t *p, uint16_t n)
{
    p->len = (uint16_t)(p->len - n);
    if (p->len > 0) {
        memmove(p->buf, p->buf + n, p->len);
    }
}

/* The byte at the front does not start a frame. */
static void reject(dl_parser_t *p, uint16_t n)
{
    if (p->in_sync) {
        p->errors++;
        p->in_sync = false;
    }
    p->junk_bytes += n;
    discard(p, n);
}

static void describe(const uint8_t *b, uint16_t len, dl_frame_t *f)
{
    f->data = b;
    f->len = len;
    f->payload_len = b[1];
    if (b[0] == DL_MAV_STX_V1) {
        f->sysid = b[3];
        f->compid = b[4];
        f->msgid = b[5];
        f->payload = b + 6;
    } else {
        f->sysid = b[5];
        f->compid = b[6];
        f->msgid = (uint32_t)b[7] | ((uint32_t)b[8] << 8) | ((uint32_t)b[9] << 16);
        f->payload = b + 10;
    }
    f->entry = dl_msg_find(f->msgid);
}

static bool checksum_ok(const dl_frame_t *f)
{
    const size_t covered = (size_t)(f->payload - f->data) + f->payload_len; /* incl. start byte */
    uint16_t crc = dl_crc_update(DL_CRC_INIT, f->data + 1, covered - 1);
    crc = dl_crc_update(crc, &f->entry->crc_extra, 1);
    return f->data[covered] == (uint8_t)(crc & 0xFFu) &&
           f->data[covered + 1] == (uint8_t)(crc >> 8);
}

/* True if a complete frame with a correct checksum lies inside b[1 .. len-1].
 * Then b[0] was not a start byte but junk in front of that frame. */
static bool hides_good_frame(const uint8_t *b, uint16_t len)
{
    for (uint16_t i = 1; i < len; i++) {
        uint16_t need = 0;
        const uint16_t rest = (uint16_t)(len - i);
        if (is_stx(b[i]) && frame_length(b + i, rest, &need) == HEAD_OK && need <= rest) {
            dl_frame_t inner;
            describe(b + i, need, &inner);
            if (inner.entry != NULL && checksum_ok(&inner)) {
                return true;
            }
        }
    }
    return false;
}

/* Takes everything that can be decided out of the buffer. `quiet` means no more
 * bytes are coming for now. Every pass removes at least one byte or returns. */
static void drain(dl_parser_t *p, bool quiet, dl_frame_fn fn, void *ctx)
{
    while (p->len > 0) {
        uint16_t skip = 0;
        while (skip < p->len && !is_stx(p->buf[skip])) {
            skip++;
        }
        if (skip > 0) {
            reject(p, skip);
            continue;
        }

        uint16_t need = 0;
        const head_t head = frame_length(p->buf, p->len, &need);
        if (head == HEAD_BAD) {
            reject(p, 1);
            continue;
        }
        if (head == HEAD_SHORT || p->len < need) {
            if (!quiet) {
                return; /* wait for the rest */
            }
            reject(p, 1);
            continue;
        }

        dl_frame_t frame;
        describe(p->buf, need, &frame);
        if (frame.entry != NULL) {
            if (!checksum_ok(&frame)) {
                reject(p, 1);
                continue;
            }
        } else {
            if (p->len == need && !quiet) {
                return; /* cannot be checked: wait for what follows it */
            }
            if ((p->len > need && !is_stx(p->buf[need])) || hides_good_frame(p->buf, need)) {
                reject(p, 1);
                continue;
            }
        }

        p->frames++;
        p->in_sync = true;
        fn(ctx, &frame);
        discard(p, need);
    }
}

void dl_parser_init(dl_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

void dl_parser_feed(dl_parser_t *p, const uint8_t *data, size_t len, uint32_t now_ms,
                    dl_frame_fn fn, void *ctx)
{
    if (len == 0) {
        return;
    }
    p->last_ms = now_ms;
    for (size_t i = 0; i < len; i++) {
        /* drain() leaves at most one frame here, so there is always room */
        p->buf[p->len++] = data[i];
        drain(p, false, fn, ctx);
    }
}

void dl_parser_poll(dl_parser_t *p, uint32_t now_ms, uint32_t timeout_ms, dl_frame_fn fn, void *ctx)
{
    if (p->len == 0) {
        return;
    }
    const uint32_t quiet_ms = (uint32_t)(now_ms - p->last_ms);
    uint16_t need = 0;
    /* complete, but its id is unknown: only waiting for confirmation */
    const bool unconfirmed = frame_length(p->buf, p->len, &need) == HEAD_OK && p->len == need;
    if (quiet_ms >= timeout_ms || (unconfirmed && quiet_ms >= DL_CONFIRM_MS)) {
        drain(p, true, fn, ctx);
    }
}

uint8_t dl_frame_byte(const dl_frame_t *frame, uint8_t offset)
{
    return offset < frame->payload_len ? frame->payload[offset] : 0;
}

/* ---- encoders ------------------------------------------------------------ */

bool dl_mav_sysid_allowed(uint8_t sysid)
{
    return sysid != 0 && sysid != DL_SYSID_PHONE && sysid != DL_SYSID_MONITOR;
}

size_t dl_mav_encode(dl_mav_ident_t *id, uint32_t msgid, const uint8_t *payload, size_t len,
                     uint8_t *out, size_t out_size)
{
    const dl_msg_entry_t *entry = dl_msg_find(msgid);
    if (!dl_mav_sysid_allowed(id->sysid) || entry == NULL || len == 0 || len > 255) {
        return 0;
    }
    while (len > 1 && payload[len - 1] == 0) {
        len--; /* MAVLink 2 cuts trailing zeros */
    }
    if (out_size < len + 12) {
        return 0;
    }
    out[0] = DL_MAV_STX_V2;
    out[1] = (uint8_t)len;
    out[2] = 0;
    out[3] = 0;
    out[4] = id->seq++;
    out[5] = id->sysid;
    out[6] = id->compid;
    out[7] = (uint8_t)(msgid & 0xFFu);
    out[8] = (uint8_t)((msgid >> 8) & 0xFFu);
    out[9] = (uint8_t)((msgid >> 16) & 0xFFu);
    memcpy(out + 10, payload, len);
    uint16_t crc = dl_crc_update(DL_CRC_INIT, out + 1, len + 9);
    crc = dl_crc_update(crc, &entry->crc_extra, 1);
    out[10 + len] = (uint8_t)(crc & 0xFFu);
    out[11 + len] = (uint8_t)(crc >> 8);
    return len + 12;
}

/* Little-endian field writers. */
static size_t put_u8(uint8_t *p, size_t at, uint8_t v)
{
    p[at] = v;
    return at + 1;
}

static size_t put_u16(uint8_t *p, size_t at, uint16_t v)
{
    p[at] = (uint8_t)(v & 0xFFu);
    p[at + 1] = (uint8_t)(v >> 8);
    return at + 2;
}

static size_t put_u32(uint8_t *p, size_t at, uint32_t v)
{
    at = put_u16(p, at, (uint16_t)(v & 0xFFFFu));
    return put_u16(p, at, (uint16_t)(v >> 16));
}

static size_t put_f32(uint8_t *p, size_t at, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return put_u32(p, at, bits);
}

size_t dl_mav_heartbeat(dl_mav_ident_t *id, uint8_t *out, size_t out_size)
{
    uint8_t p[9];
    size_t n = put_u32(p, 0, 0); /* custom_mode */
    n = put_u8(p, n, 18);        /* type: MAV_TYPE_ONBOARD_CONTROLLER */
    n = put_u8(p, n, 8);         /* autopilot: MAV_AUTOPILOT_INVALID */
    n = put_u8(p, n, 0);         /* base_mode */
    n = put_u8(p, n, 4);         /* system_status: MAV_STATE_ACTIVE */
    n = put_u8(p, n, 3);         /* mavlink_version */
    return dl_mav_encode(id, DL_MSGID_HEARTBEAT, p, n, out, out_size);
}

size_t dl_mav_obstacle_3d(dl_mav_ident_t *id, uint32_t time_ms, float x, float y, float z,
                          float min_m, float max_m, uint8_t *out, size_t out_size)
{
    uint8_t p[28];
    size_t n = put_u32(p, 0, time_ms);
    n = put_f32(p, n, x);
    n = put_f32(p, n, y);
    n = put_f32(p, n, z);
    n = put_f32(p, n, min_m);
    n = put_f32(p, n, max_m);
    n = put_u16(p, n, 0xFFFF); /* obstacle_id: unknown */
    n = put_u8(p, n, 0);       /* sensor_type: MAV_DISTANCE_SENSOR_LASER */
    n = put_u8(p, n, 12);      /* frame: MAV_FRAME_BODY_FRD */
    return dl_mav_encode(id, DL_MSGID_OBSTACLE_DISTANCE_3D, p, n, out, out_size);
}

size_t dl_mav_distance_up(dl_mav_ident_t *id, uint32_t time_ms, uint16_t min_cm, uint16_t max_cm,
                          uint16_t current_cm, uint8_t *out, size_t out_size)
{
    const float fov_rad = 1.0471976f; /* 60 degrees */
    uint8_t p[39];
    memset(p, 0, sizeof(p)); /* quaternion and signal_quality stay 0 = unknown */
    size_t n = put_u32(p, 0, time_ms);
    n = put_u16(p, n, min_cm);
    n = put_u16(p, n, max_cm);
    n = put_u16(p, n, current_cm);
    n = put_u8(p, n, 0);   /* type: MAV_DISTANCE_SENSOR_LASER */
    n = put_u8(p, n, 6);   /* id: mux channel of the sensor that looks up */
    n = put_u8(p, n, 24);  /* orientation: MAV_SENSOR_ROTATION_PITCH_90 = up */
    n = put_u8(p, n, 255); /* covariance: unknown */
    n = put_f32(p, n, fov_rad);
    (void)put_f32(p, n, fov_rad);
    return dl_mav_encode(id, DL_MSGID_DISTANCE_SENSOR, p, sizeof(p), out, out_size);
}

size_t dl_mav_statustext(dl_mav_ident_t *id, uint8_t severity, const char *text, uint8_t *out,
                         size_t out_size)
{
    uint8_t p[54];
    memset(p, 0, sizeof(p)); /* id 0: a single, unchunked text */
    p[0] = severity;
    for (size_t i = 0; i < 50 && text[i] != '\0'; i++) {
        p[1 + i] = (uint8_t)text[i];
    }
    return dl_mav_encode(id, DL_MSGID_STATUSTEXT, p, sizeof(p), out, out_size);
}
