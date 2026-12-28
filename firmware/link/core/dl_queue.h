/*
 * Two bounded queues for MAVLink frames.
 *
 * dl_fifo_t   whole frames in order of arrival (towards the flight controller)
 * dl_downq_t  frames towards the phone, packed into Bluetooth notifications; when
 *             the radio is slow it keeps only the newest copy of each telemetry
 *             message and protects everything else
 */
#ifndef DL_QUEUE_H
#define DL_QUEUE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dl_mavlink.h"

/* ---- plain FIFO ---------------------------------------------------------- */

typedef struct dl_fifo {
    uint8_t *buf;
    uint16_t size;
    uint16_t head; /* position of the oldest byte */
    uint16_t used; /* bytes in use, including 2 bytes of length per frame */
    uint16_t frames;
} dl_fifo_t;

void dl_fifo_init(dl_fifo_t *q, uint8_t *storage, uint16_t size);
void dl_fifo_clear(dl_fifo_t *q);
/* Stores the whole frame or nothing. */
bool dl_fifo_push(dl_fifo_t *q, const uint8_t *frame, uint16_t len);
/* Takes the oldest frame. Returns its length; 0 if empty. A frame longer than
 * `max` is discarded (cannot happen when max >= DL_MAV_MAX_FRAME). */
uint16_t dl_fifo_pop(dl_fifo_t *q, uint8_t *out, uint16_t max);

/* ---- queue towards the phone --------------------------------------------- */

#define DL_DOWNQ_SLOTS 64u

typedef struct dl_downq_slot {
    uint32_t since_ms; /* when the oldest replaced copy was queued */
    uint32_t msgid;
    uint16_t len;
    uint16_t sent; /* bytes already in earlier notifications */
    uint8_t sysid;
    uint8_t compid;
    uint8_t key[2];
    bool latest; /* telemetry: may be replaced or dropped */
    uint8_t data[DL_MAV_MAX_FRAME];
} dl_downq_slot_t;

typedef struct dl_downq {
    dl_downq_slot_t slot[DL_DOWNQ_SLOTS];
    uint8_t order[DL_DOWNQ_SLOTS]; /* first `count` entries: used slots, oldest first;
                                      the rest: free slots */
    uint8_t count;
    uint32_t bytes;     /* bytes still to send */
    uint32_t sent;      /* frames completely handed out */
    uint32_t skipped;   /* telemetry frames replaced by newer ones or dropped */
    uint32_t lost;      /* other frames dropped because nothing else could give way */
} dl_downq_t;

void dl_downq_init(dl_downq_t *q);
/* Forgets everything queued; counters stay. */
void dl_downq_clear(dl_downq_t *q);
void dl_downq_push(dl_downq_t *q, const dl_frame_t *frame, uint32_t now_ms);

/* True when it is worth sending: a full notification is waiting, or something
 * has waited for hold_ms. */
bool dl_downq_ready(const dl_downq_t *q, uint32_t now_ms, size_t payload_max, uint32_t hold_ms);

/* Fills one notification with as many whole frames as fit, oldest first. Only a
 * frame longer than payload_max is split across notifications. Returns the
 * number of bytes written, 0 if nothing is queued. */
size_t dl_downq_pack(dl_downq_t *q, uint8_t *out, size_t payload_max);

#endif /* DL_QUEUE_H */
