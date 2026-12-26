/* The two queues, checked against simple models with random traffic. */
#include "dl_queue.h"
#include "test.h"

/* ---- plain FIFO ---- */

static void test_fifo(void)
{
    static uint8_t storage[1000];
    static uint8_t model[4096][DL_MAV_MAX_FRAME];
    static uint16_t model_len[4096];
    for (uint32_t seed = 1; seed <= 200; seed++) {
        rnd_seed(seed);
        dl_fifo_t q;
        dl_fifo_init(&q, storage, (uint16_t)(300 + rnd_below(701)));
        unsigned head = 0;
        unsigned tail = 0;
        unsigned used = 0;
        for (int step = 0; step < 600; step++) {
            uint8_t frame[DL_MAV_MAX_FRAME];
            if (rnd_below(5) < 3 && tail < 4096) {
                const uint16_t len = (uint16_t)(1 + rnd_below(DL_MAV_MAX_FRAME));
                for (uint16_t i = 0; i < len; i++) {
                    frame[i] = (uint8_t)rnd();
                }
                const bool fits = used + len + 2u <= q.size;
                CHECK(dl_fifo_push(&q, frame, len) == fits);
                if (fits) {
                    memcpy(model[tail], frame, len);
                    model_len[tail++] = len;
                    used += len + 2u;
                }
            } else {
                const uint16_t n = dl_fifo_pop(&q, frame, sizeof(frame));
                if (head == tail) {
                    CHECK(n == 0);
                } else {
                    CHECK(n == model_len[head] && memcmp(frame, model[head], n) == 0);
                    used -= model_len[head++] + 2u;
                }
            }
            CHECK(q.used == used && q.frames == tail - head);
        }
    }
    dl_fifo_t q;
    uint8_t out[8];
    dl_fifo_init(&q, storage, 100);
    CHECK(!dl_fifo_push(&q, storage + 200, 0));
    CHECK(dl_fifo_push(&q, storage + 200, 20) && dl_fifo_push(&q, storage + 200, 5));
    CHECK(dl_fifo_pop(&q, out, sizeof(out)) == 0); /* too long for the caller: dropped ... */
    CHECK(dl_fifo_pop(&q, out, sizeof(out)) == 5); /* ... and the queue is still intact */
}

/* ---- helpers ---- */

static dl_frame_t parsed;
static uint8_t parsed_data[DL_MAV_MAX_FRAME];

static void remember(void *ctx, const dl_frame_t *f)
{
    (void)ctx;
    memcpy(parsed_data, f->data, f->len);
    parsed = *f;
    parsed.data = parsed_data;
    parsed.payload = parsed_data + (f->payload - f->data);
}

static const dl_frame_t *parse(const uint8_t *data, uint16_t len)
{
    dl_parser_t p;
    dl_parser_init(&p);
    dl_parser_feed(&p, data, len, 0, remember, NULL);
    return &parsed;
}

/* A frame that carries a serial number and is `size` payload bytes long. */
static const dl_frame_t *make(uint32_t msgid, uint8_t compid, uint32_t serial, uint8_t size)
{
    uint8_t payload[255];
    uint8_t out[DL_MAV_MAX_FRAME];
    memset(payload, 1, sizeof(payload));
    memcpy(payload, &serial, 4);
    dl_mav_ident_t id = {1, compid, 0};
    const size_t n = dl_mav_encode(&id, msgid, payload, size, out, sizeof(out));
    return parse(out, (uint16_t)n);
}

static uint32_t serial_of(const uint8_t *frame)
{
    uint32_t s;
    memcpy(&s, frame + 10, 4);
    return s;
}

enum { ATTITUDE = 30, GLOBAL_POSITION = 33, COMMAND_ACK = 77, PARAM_VALUE = 22, BATTERY = 147 };

/* ---- queue to the phone ---- */

static dl_downq_t q;

static void test_replace_in_place(void)
{
    uint8_t out[512];
    dl_downq_init(&q);
    dl_downq_push(&q, make(ATTITUDE, 1, 100, 28), 0);
    dl_downq_push(&q, make(COMMAND_ACK, 1, 101, 10), 1);
    dl_downq_push(&q, make(COMMAND_ACK, 1, 102, 10), 2);
    dl_downq_push(&q, make(ATTITUDE, 1, 103, 28), 3); /* replaces 100, keeps its place */
    dl_downq_push(&q, make(ATTITUDE, 2, 104, 28), 4); /* other component: separate */
    CHECK(q.count == 4 && q.skipped == 1 && q.lost == 0);
    CHECK(dl_downq_pack(&q, out, 40) == 40 && serial_of(out) == 103);
    CHECK(dl_downq_pack(&q, out, 512) == 22 + 22 + 40);
    CHECK(serial_of(out) == 101 && serial_of(out + 22) == 102 && serial_of(out + 44) == 104);
    CHECK(q.count == 0 && q.bytes == 0 && q.sent == 4 && dl_downq_pack(&q, out, 512) == 0);

    /* battery 0 and battery 1 are different things (instance number at byte 32) */
    uint8_t payload[54];
    uint8_t frame[DL_MAV_MAX_FRAME];
    dl_mav_ident_t id = {1, 1, 0};
    for (uint8_t copy = 0; copy < 3; copy++) {
        for (uint8_t battery = 0; battery < 2; battery++) {
            memset(payload, 7, sizeof(payload));
            payload[32] = battery;
            const size_t n = dl_mav_encode(&id, BATTERY, payload, sizeof(payload), frame, sizeof(frame));
            dl_downq_push(&q, parse(frame, (uint16_t)n), 0);
        }
    }
    CHECK(q.count == 2);
}

static void test_full_queue(void)
{
    dl_downq_init(&q);
    uint8_t out[256];
    /* 10 telemetry streams, then important frames until the queue is full */
    for (uint32_t i = 0; i < 10; i++) {
        dl_downq_push(&q, make(ATTITUDE, (uint8_t)(10 + i), i, 28), 0);
    }
    for (uint32_t i = 0; i < DL_DOWNQ_SLOTS - 10; i++) {
        dl_downq_push(&q, make(PARAM_VALUE, 1, 1000 + i, 25), 0);
    }
    CHECK(q.count == DL_DOWNQ_SLOTS && q.skipped == 0 && q.lost == 0);
    /* another telemetry stream does not fit */
    dl_downq_push(&q, make(GLOBAL_POSITION, 1, 1, 28), 0);
    CHECK(q.skipped == 1 && q.count == DL_DOWNQ_SLOTS);
    /* important frames push telemetry out, oldest first */
    for (uint32_t i = 0; i < 10; i++) {
        dl_downq_push(&q, make(COMMAND_ACK, 1, 2000 + i, 10), 0);
        CHECK(q.lost == 0 && q.skipped == 2 + i && q.count == DL_DOWNQ_SLOTS);
    }
    /* nothing left to push out: now, and only now, one is lost and counted */
    dl_downq_push(&q, make(COMMAND_ACK, 1, 3000, 10), 0);
    CHECK(q.lost == 1 && q.count == DL_DOWNQ_SLOTS);
    /* the important ones come out complete and in order */
    uint32_t expect = 1000;
    while (dl_downq_pack(&q, out, 37) > 0) {
        const uint32_t s = serial_of(out);
        CHECK(s == expect);
        expect = expect == 1000 + DL_DOWNQ_SLOTS - 11 ? 2000 : expect + 1;
    }
    CHECK(expect == 2010);

    /* a telemetry frame that is half sent is neither replaced nor pushed out */
    dl_downq_init(&q);
    dl_downq_push(&q, make(ATTITUDE, 1, 1, 28), 0);
    CHECK(dl_downq_pack(&q, out, 20) == 20);
    dl_downq_push(&q, make(ATTITUDE, 1, 2, 28), 0);
    CHECK(q.count == 2 && q.skipped == 0);
    for (uint32_t i = 0; i < DL_DOWNQ_SLOTS; i++) {
        dl_downq_push(&q, make(COMMAND_ACK, 1, i, 10), 0);
    }
    CHECK(q.count == DL_DOWNQ_SLOTS && q.skipped == 1 && q.lost == 1);
    uint8_t rest[20];
    CHECK(dl_downq_pack(&q, rest, 20) == 20);
    memcpy(out + 20, rest, 20);
    CHECK(serial_of(out) == 1 && parse(out, 40)->entry != NULL && parsed.len == 40);
}

static void test_ready(void)
{
    dl_downq_init(&q);
    CHECK(!dl_downq_ready(&q, 1000, 182, 4));
    dl_downq_push(&q, make(ATTITUDE, 1, 1, 28), 1000);
    CHECK(!dl_downq_ready(&q, 1003, 182, 4));
    CHECK(dl_downq_ready(&q, 1004, 182, 4));
    CHECK(dl_downq_ready(&q, 1000, 40, 4)); /* a full notification need not wait */
    /* replacing a waiting copy does not restart its clock */
    dl_downq_push(&q, make(ATTITUDE, 1, 2, 28), 1003);
    CHECK(dl_downq_ready(&q, 1004, 182, 4));
}

/* Random traffic, random radio: whatever the phone can reassemble must obey the
 * rules of the contract. */
typedef struct seen {
    uint32_t important_next;
    uint32_t last_serial[8]; /* per telemetry stream */
    unsigned important;
    unsigned telemetry;
} seen_t;

static void on_phone_frame(void *ctx, const dl_frame_t *f)
{
    seen_t *s = ctx;
    uint32_t serial = 0;
    for (uint8_t i = 0; i < 4; i++) { /* trailing zeros are not transmitted */
        serial |= (uint32_t)dl_frame_byte(f, i) << (8 * i);
    }
    CHECK(f->entry != NULL);
    if (f->entry->flags & DL_MSG_LATEST) {
        CHECK(serial > s->last_serial[f->compid]); /* never older than what came before */
        s->last_serial[f->compid] = serial;
        s->telemetry++;
    } else {
        CHECK(serial >= s->important_next); /* in order; gaps only if counted as lost */
        s->important_next = serial + 1;
        s->important++;
    }
}

static void test_random_traffic(void)
{
    for (uint32_t seed = 1; seed <= 300; seed++) {
        rnd_seed(seed);
        dl_downq_init(&q);
        seen_t seen;
        memset(&seen, 0, sizeof(seen));
        dl_parser_t phone;
        dl_parser_init(&phone);
        uint32_t serial = 1;
        uint32_t newest[8] = {0};
        unsigned pushed_important = 0;
        unsigned pushed_telemetry = 0;
        const size_t payload = 20 + rnd_below(225);
        const uint32_t load = 1 + rnd_below(8); /* how much faster than the radio */
        uint8_t out[256];
        for (int step = 0; step < 1500; step++) {
            for (uint32_t k = rnd_below(load + 1); k > 0; k--) {
                const uint8_t size = (uint8_t)(4 + rnd_below(252));
                if (rnd_below(3) == 0) {
                    dl_downq_push(&q, make(COMMAND_ACK, 1, serial++, size), 0);
                    pushed_important++;
                } else {
                    const uint8_t c = (uint8_t)(1 + rnd_below(7));
                    newest[c] = serial;
                    dl_downq_push(&q, make(ATTITUDE, c, serial++, size), 0);
                    pushed_telemetry++;
                }
            }
            const bool full = q.bytes >= payload;
            const uint8_t partly = q.count > 0 && q.slot[q.order[0]].sent > 0;
            const uint16_t first = q.count > 0 ? q.slot[q.order[0]].len : 0;
            const size_t n = dl_downq_pack(&q, out, payload);
            CHECK(n <= payload);
            /* starts with a whole frame, unless the frame can never fit */
            if (!partly && first > 0 && first <= payload) {
                CHECK(n >= first && phone.len == 0);
            }
            CHECK(n > 0 || (q.count == 0 && !full));
            dl_parser_feed(&phone, out, n, 0, on_phone_frame, &seen);
        }
        size_t n;
        while ((n = dl_downq_pack(&q, out, payload)) > 0) {
            dl_parser_feed(&phone, out, n, 0, on_phone_frame, &seen);
        }
        CHECK(phone.len == 0 && phone.errors == 0 && phone.junk_bytes == 0);
        CHECK(seen.important + q.lost == pushed_important);
        CHECK(seen.telemetry + q.skipped == pushed_telemetry);
        CHECK(seen.important + seen.telemetry == q.sent && q.bytes == 0);
        if (q.lost == 0) {
            for (uint8_t c = 1; c < 8; c++) {
                CHECK(seen.last_serial[c] == newest[c] || q.skipped > 0);
            }
        }
    }
}

/* Whole frames per notification: no frame that fits is ever split. */
static void test_no_needless_split(void)
{
    for (uint32_t seed = 1; seed <= 200; seed++) {
        rnd_seed(seed + 77);
        dl_downq_init(&q);
        const size_t payload = 100 + rnd_below(145);
        for (uint32_t i = 0; i < 50; i++) {
            dl_downq_push(&q, make(COMMAND_ACK, 1, i, (uint8_t)(4 + rnd_below((uint32_t)payload - 15))), 0);
        }
        uint8_t out[256];
        size_t n;
        while ((n = dl_downq_pack(&q, out, payload)) > 0) {
            /* every notification parses on its own */
            dl_parser_t p;
            dl_parser_init(&p);
            dl_parser_feed(&p, out, n, 0, remember, NULL);
            CHECK(p.len == 0 && p.junk_bytes == 0 && p.frames >= 1);
            /* and the next frame would not have fitted as well */
            CHECK(q.count == 0 || n + q.slot[q.order[0]].len > payload);
        }
    }
}

int main(void)
{
    test_fifo();
    test_replace_in_place();
    test_full_queue();
    test_ready();
    test_random_traffic();
    test_no_needless_split();
    return test_result("test_queue");
}
