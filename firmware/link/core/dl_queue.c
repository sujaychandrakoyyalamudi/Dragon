#include "dl_queue.h"

#include <string.h>

/* ---- plain FIFO ---------------------------------------------------------- */

void dl_fifo_init(dl_fifo_t *q, uint8_t *storage, uint16_t size)
{
    q->buf = storage;
    q->size = size;
    dl_fifo_clear(q);
}

void dl_fifo_clear(dl_fifo_t *q)
{
    q->head = 0;
    q->used = 0;
    q->frames = 0;
}

static void copy_in(dl_fifo_t *q, const uint8_t *data, uint16_t len)
{
    const uint16_t tail = (uint16_t)(((uint32_t)q->head + q->used) % q->size);
    const uint16_t first = (uint16_t)(q->size - tail);
    if (len <= first) {
        memcpy(q->buf + tail, data, len);
    } else {
        memcpy(q->buf + tail, data, first);
        memcpy(q->buf, data + first, (size_t)(len - first));
    }
    q->used = (uint16_t)(q->used + len);
}

static void copy_out(dl_fifo_t *q, uint8_t *data, uint16_t len)
{
    const uint16_t first = (uint16_t)(q->size - q->head);
    if (data != NULL) {
        if (len <= first) {
            memcpy(data, q->buf + q->head, len);
        } else {
            memcpy(data, q->buf + q->head, first);
            memcpy(data + first, q->buf, (size_t)(len - first));
        }
    }
    q->head = (uint16_t)(((uint32_t)q->head + len) % q->size);
    q->used = (uint16_t)(q->used - len);
}

bool dl_fifo_push(dl_fifo_t *q, const uint8_t *frame, uint16_t len)
{
    if (len == 0 || (uint32_t)q->used + len + 2u > q->size) {
        return false;
    }
    const uint8_t head[2] = {(uint8_t)(len & 0xFFu), (uint8_t)(len >> 8)};
    copy_in(q, head, 2);
    copy_in(q, frame, len);
    q->frames++;
    return true;
}

uint16_t dl_fifo_pop(dl_fifo_t *q, uint8_t *out, uint16_t max)
{
    if (q->frames == 0) {
        return 0;
    }
    uint8_t head[2];
    copy_out(q, head, 2);
    const uint16_t len = (uint16_t)(head[0] | ((uint16_t)head[1] << 8));
    const bool fits = len <= max;
    copy_out(q, fits ? out : NULL, len);
    q->frames--;
    return fits ? len : 0;
}

/* ---- queue towards the phone --------------------------------------------- */

void dl_downq_init(dl_downq_t *q)
{
    memset(q, 0, sizeof(*q));
    dl_downq_clear(q);
}

void dl_downq_clear(dl_downq_t *q)
{
    for (uint8_t i = 0; i < DL_DOWNQ_SLOTS; i++) {
        q->order[i] = i;
    }
    q->count = 0;
    q->bytes = 0;
}

/* Frees the slot at queue position `pos`. */
static void release(dl_downq_t *q, uint8_t pos)
{
    const uint8_t index = q->order[pos];
    q->bytes -= (uint32_t)(q->slot[index].len - q->slot[index].sent);
    memmove(&q->order[pos], &q->order[pos + 1], (size_t)(q->count - pos - 1));
    q->count--;
    q->order[q->count] = index;
}

static void store(dl_downq_t *q, dl_downq_slot_t *s, const dl_frame_t *f)
{
    memcpy(s->data, f->data, f->len);
    s->len = f->len;
    s->sent = 0;
    q->bytes += f->len;
}

void dl_downq_push(dl_downq_t *q, const dl_frame_t *f, uint32_t now_ms)
{
    if (f->len == 0 || f->len > DL_MAV_MAX_FRAME) {
        return;
    }
    const bool latest = f->entry != NULL && (f->entry->flags & DL_MSG_LATEST) != 0;
    uint8_t key[2] = {0, 0};
    if (latest) {
        for (int i = 0; i < 2; i++) {
            if (f->entry->key[i] != 0xFF) {
                key[i] = dl_frame_byte(f, f->entry->key[i]);
            }
        }
        /* A copy that has not started to go out is overwritten where it stands,
         * so the newer data takes the older one's place in the queue. */
        for (uint8_t i = 0; i < q->count; i++) {
            dl_downq_slot_t *s = &q->slot[q->order[i]];
            if (s->latest && s->sent == 0 && s->msgid == f->msgid && s->sysid == f->sysid &&
                s->compid == f->compid && s->key[0] == key[0] && s->key[1] == key[1]) {
                q->bytes -= s->len;
                store(q, s, f);
                q->skipped++;
                return;
            }
        }
    }

    if (q->count == DL_DOWNQ_SLOTS) {
        if (latest) {
            q->skipped++;
            return;
        }
        /* Full: the oldest waiting telemetry frame gives way. */
        uint8_t pos = 0;
        while (pos < q->count &&
               !(q->slot[q->order[pos]].latest && q->slot[q->order[pos]].sent == 0)) {
            pos++;
        }
        if (pos == q->count) {
            q->lost++;
            return;
        }
        release(q, pos);
        q->skipped++;
    }

    dl_downq_slot_t *s = &q->slot[q->order[q->count]];
    q->count++;
    s->since_ms = now_ms;
    s->msgid = f->msgid;
    s->sysid = f->sysid;
    s->compid = f->compid;
    s->key[0] = key[0];
    s->key[1] = key[1];
    s->latest = latest;
    store(q, s, f);
}

bool dl_downq_ready(const dl_downq_t *q, uint32_t now_ms, size_t payload_max, uint32_t hold_ms)
{
    if (q->count == 0) {
        return false;
    }
    return q->bytes >= payload_max ||
           (uint32_t)(now_ms - q->slot[q->order[0]].since_ms) >= hold_ms;
}

size_t dl_downq_pack(dl_downq_t *q, uint8_t *out, size_t payload_max)
{
    size_t n = 0;
    while (q->count > 0 && n < payload_max) {
        dl_downq_slot_t *s = &q->slot[q->order[0]];
        const size_t left = (size_t)(s->len - s->sent);
        const size_t room = payload_max - n;
        if (left <= room) {
            memcpy(out + n, s->data + s->sent, left);
            n += left;
            release(q, 0);
            q->sent++;
            continue;
        }
        if (s->len > payload_max) {
            /* too long for any notification: use up the room that is left */
            memcpy(out + n, s->data + s->sent, room);
            s->sent = (uint16_t)(s->sent + room);
            q->bytes -= (uint32_t)room;
            n += room;
        }
        break;
    }
    return n;
}
