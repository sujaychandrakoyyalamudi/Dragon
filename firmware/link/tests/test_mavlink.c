/* Checksums, encoders against pymavlink, and the parser under abuse. */
#include "dl_mavlink.h"
#include "dragon_link_protocol.h"
#include "encoder_vectors.h"
#include "test.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

/* ---- everything the parser delivered, with its place in the stream ---- */

typedef struct got {
    size_t at; /* offset in the stream */
    uint16_t len;
    bool known;
    uint32_t msgid;
} got_t;

#define STREAM_MAX 262144
static uint8_t stream[STREAM_MAX];
static size_t stream_len;
static got_t got[8192];
static unsigned got_len;
static size_t fed;
static dl_parser_t parser;

static void on_frame(void *ctx, const dl_frame_t *f)
{
    (void)ctx;
    got_t *g = &got[got_len++];
    g->at = fed - parser.len; /* the frame is at the front of the buffer */
    g->len = f->len;
    g->known = f->entry != NULL;
    g->msgid = f->msgid;
    /* what is delivered is exactly what was in the stream */
    CHECK(g->at + f->len <= stream_len && memcmp(stream + g->at, f->data, f->len) == 0);
}

static void start(void)
{
    dl_parser_init(&parser);
    got_len = 0;
    fed = 0;
}

/* Feeds the stream in pieces of 1..max_piece bytes. */
static void feed_all(uint32_t max_piece)
{
    size_t at = 0;
    while (at < stream_len) {
        size_t n = 1 + rnd_below(max_piece);
        if (n > stream_len - at) {
            n = stream_len - at;
        }
        for (size_t i = 0; i < n; i++) { /* byte by byte so that `fed` is exact */
            fed++;
            dl_parser_feed(&parser, stream + at + i, 1, 0, on_frame, NULL);
        }
        at += n;
    }
}

static void add(const uint8_t *data, size_t len)
{
    memcpy(stream + stream_len, data, len);
    stream_len += len;
}

/* ---- tests -------------------------------------------------------------- */

static void test_crc(void)
{
    /* CRC-16/MCRF4XX check value */
    CHECK(dl_crc_update(DL_CRC_INIT, (const uint8_t *)"123456789", 9) == 0x6F91);
    CHECK(dl_msg_find(0) != NULL && dl_msg_find(0)->crc_extra == 50);
    CHECK(dl_msg_find(11037) != NULL && dl_msg_find(11037)->crc_extra == 130);
    CHECK(dl_msg_find(3) == NULL && dl_msg_find(0xFFFFFF) == NULL);
    for (unsigned i = 1; i < dl_msg_table_len; i++) {
        CHECK(dl_msg_table[i - 1].id < dl_msg_table[i].id);
    }
}

/* Every message of the dialect, recorded with pymavlink, passes our checksum
 * test: this checks the whole generated table. */
static void test_whole_dialect(void)
{
    unsigned v2 = 0;
    for (unsigned i = 0; i < corpus_len; i++) {
        stream_len = 0;
        add(corpus[i].data, corpus[i].len);
        start();
        feed_all(300);
        CHECK(got_len == 1 && got[0].len == corpus[i].len && got[0].known);
        CHECK(parser.errors == 0 && parser.junk_bytes == 0 && parser.len == 0);
        v2 += corpus[i].kind == 2;
    }
    CHECK(v2 == dl_msg_table_len);
}

static void test_encoders(void)
{
    uint8_t out[DL_MAV_MAX_FRAME];
    for (size_t i = 0; i < COUNT(heartbeat_vectors); i++) {
        dl_mav_ident_t id = {heartbeat_vectors[i].sysid, heartbeat_vectors[i].compid,
                             heartbeat_vectors[i].seq};
        CHECK(dl_mav_heartbeat(&id, out, sizeof(out)) == heartbeat_vectors[i].len);
        CHECK(memcmp(out, heartbeat_vectors[i].bytes, heartbeat_vectors[i].len) == 0);
        CHECK(id.seq == (uint8_t)(heartbeat_vectors[i].seq + 1));
    }
    for (size_t i = 0; i < COUNT(obstacle_vectors); i++) {
        float v[5];
        const uint32_t raw[5] = {obstacle_vectors[i].x, obstacle_vectors[i].y, obstacle_vectors[i].z,
                                 obstacle_vectors[i].min_m, obstacle_vectors[i].max_m};
        memcpy(v, raw, sizeof(v));
        dl_mav_ident_t id = {obstacle_vectors[i].sysid, 196, obstacle_vectors[i].seq};
        CHECK(dl_mav_obstacle_3d(&id, obstacle_vectors[i].time_ms, v[0], v[1], v[2], v[3], v[4], out,
                                 sizeof(out)) == obstacle_vectors[i].len);
        CHECK(memcmp(out, obstacle_vectors[i].bytes, obstacle_vectors[i].len) == 0);
    }
    for (size_t i = 0; i < COUNT(up_vectors); i++) {
        dl_mav_ident_t id = {up_vectors[i].sysid, 196, up_vectors[i].seq};
        CHECK(dl_mav_distance_up(&id, up_vectors[i].time_ms, up_vectors[i].min_cm,
                                 up_vectors[i].max_cm, up_vectors[i].current_cm, out,
                                 sizeof(out)) == up_vectors[i].len);
        CHECK(memcmp(out, up_vectors[i].bytes, up_vectors[i].len) == 0);
    }
    for (size_t i = 0; i < COUNT(text_vectors); i++) {
        dl_mav_ident_t id = {1, 196, text_vectors[i].seq};
        CHECK(dl_mav_statustext(&id, text_vectors[i].severity, text_vectors[i].text, out,
                                sizeof(out)) == text_vectors[i].len);
        CHECK(memcmp(out, text_vectors[i].bytes, text_vectors[i].len) == 0);
    }
}

/* The heartbeat rule at its root: no encoder produces a ground-station id. */
static void test_encoder_refuses_ground_station_ids(void)
{
    uint8_t out[DL_MAV_MAX_FRAME];
    for (unsigned sysid = 0; sysid < 256; sysid++) {
        const bool allowed = sysid != 0 && sysid != 254 && sysid != 255;
        dl_mav_ident_t id = {(uint8_t)sysid, 196, 9};
        memset(out, 0xAA, sizeof(out));
        const uint8_t payload[4] = {1, 2, 3, 4};
        const size_t n[5] = {
            dl_mav_heartbeat(&id, out, sizeof(out)),
            dl_mav_obstacle_3d(&id, 1, 1, 1, 1, 0, 5, out, sizeof(out)),
            dl_mav_distance_up(&id, 1, 5, 350, 100, out, sizeof(out)),
            dl_mav_statustext(&id, 6, "hello", out, sizeof(out)),
            dl_mav_encode(&id, 4, payload, sizeof(payload), out, sizeof(out)),
        };
        for (int k = 0; k < 5; k++) {
            CHECK((n[k] > 0) == allowed);
        }
        CHECK(dl_mav_sysid_allowed((uint8_t)sysid) == allowed);
        CHECK(id.seq == (allowed ? 14 : 9)); /* a refused frame uses no number */
        if (!allowed) {
            CHECK(out[0] == 0xAA); /* and nothing was written */
        }
    }
    dl_mav_ident_t id = {1, 196, 0};
    const uint8_t payload[4] = {1, 2, 3, 4};
    CHECK(dl_mav_encode(&id, 3, payload, 4, out, sizeof(out)) == 0);  /* unknown message */
    CHECK(dl_mav_encode(&id, 0, payload, 0, out, sizeof(out)) == 0);  /* empty */
    CHECK(dl_mav_encode(&id, 0, payload, 4, out, 15) == 0);           /* does not fit */
    CHECK(dl_mav_encode(&id, 0, payload, 4, out, 16) == 16);
}

typedef struct placed {
    size_t at;
    uint16_t len;
} placed_t;

/* Every undamaged frame must come out, in order, unless it lies inside a frame
 * that junk happened to imitate (unknown id, or a one in 65536 checksum hit). */
static void check_nothing_lost(const placed_t *good, unsigned n, unsigned *excused)
{
    unsigned k = 0;
    for (unsigned i = 0; i < n; i++) {
        while (k < got_len && got[k].at + got[k].len <= good[i].at) {
            k++;
        }
        const bool found = k < got_len && got[k].at == good[i].at && got[k].len == good[i].len;
        const bool covered = k < got_len && got[k].at < good[i].at + good[i].len;
        CHECK(found || covered);
        *excused += !found && covered;
    }
}

/* Frames split at random places; no junk: exactly the same frames come out. */
static void test_random_splits(void)
{
    static placed_t good[256];
    for (uint32_t seed = 1; seed <= 400; seed++) {
        rnd_seed(seed);
        stream_len = 0;
        unsigned n = 0;
        while (n < 60) {
            const test_frame_t *t = &corpus[rnd_below(corpus_len)];
            good[n].at = stream_len;
            good[n++].len = t->len;
            add(t->data, t->len);
        }
        start();
        feed_all(seed % 3 == 0 ? 1 : 1 + rnd_below(400));
        CHECK(got_len == n);
        for (unsigned i = 0; i < n && i < got_len; i++) {
            CHECK(got[i].at == good[i].at && got[i].len == good[i].len && got[i].known);
        }
        CHECK(parser.errors == 0 && parser.junk_bytes == 0);
    }
}

/* Junk between frames, cut frames and flipped bits. */
static void test_garbage(void)
{
    static placed_t good[256];
    unsigned total = 0;
    unsigned excused = 0;
    for (uint32_t seed = 1; seed <= 1500; seed++) {
        rnd_seed(seed + 1000);
        const bool no_start_bytes = seed % 3 == 0;
        stream_len = 0;
        unsigned n = 0;
        while (n < 40) {
            const uint32_t what = rnd_below(10);
            const test_frame_t *t = &corpus[rnd_below(corpus_len)];
            if (what < 6) { /* a good frame */
                good[n].at = stream_len;
                good[n++].len = t->len;
                add(t->data, t->len);
            } else if (what < 8) { /* random bytes */
                uint32_t junk = rnd_below(120);
                while (junk-- > 0) {
                    uint8_t b = (uint8_t)rnd();
                    if (no_start_bytes && (b == 0xFD || b == 0xFE)) {
                        b = 0;
                    } else if (!no_start_bytes && rnd_below(12) == 0) {
                        b = rnd_below(2) ? 0xFD : 0xFE; /* many false starts */
                    }
                    stream[stream_len++] = b;
                }
            } else if (!no_start_bytes && what == 8) { /* the end of a frame is missing */
                add(t->data, 1 + rnd_below(t->len - 1u));
            } else if (!no_start_bytes) { /* one bit wrong */
                const size_t at = stream_len;
                add(t->data, t->len);
                stream[at + rnd_below(t->len)] ^= (uint8_t)(1u << rnd_below(8));
            }
        }
        start();
        feed_all(1 + rnd_below(300));
        dl_parser_poll(&parser, 1000, 30, on_frame, NULL); /* the line goes quiet */
        CHECK(parser.len == 0);
        unsigned missed = 0;
        check_nothing_lost(good, n, &missed);
        if (no_start_bytes) {
            CHECK(missed == 0 && got_len == n);
        }
        excused += missed;
        total += n;
    }
    printf("  junk test: %u good frames, %u hidden inside junk that looked like a frame (%.3f %%)\n",
           total, excused, 100.0 * excused / total);
    CHECK(excused * 100 < total); /* rare even with this much junk */
}

/* A single wrong bit never gets a known message through as good. */
static void test_bit_errors(void)
{
    for (unsigned i = 0; i < corpus_len; i += 7) {
        const test_frame_t *t = &corpus[i];
        for (unsigned bit = 0; bit < (t->len - (t->kind == 3 ? 13u : 0u)) * 8u; bit++) {
            stream_len = 0;
            add(t->data, t->len);
            stream[bit / 8] ^= (uint8_t)(1u << (bit % 8));
            start();
            feed_all(64);
            dl_parser_poll(&parser, 1000, 30, on_frame, NULL);
            for (unsigned k = 0; k < got_len; k++) {
                /* sequence number flips are caught too: the checksum covers it */
                CHECK(!got[k].known || got[k].at != 0);
            }
        }
    }
}

/* Slow traffic must not get stuck behind a false start. */
static void test_false_start_and_silence(void)
{
    uint8_t hb[32];
    dl_mav_ident_t id = {1, 196, 0};
    const uint8_t n = (uint8_t)dl_mav_heartbeat(&id, hb, sizeof(hb));
    const uint8_t lie[10] = {0xFD, 250, 0, 0, 0, 1, 1, 0, 0, 0}; /* claims 250 bytes follow */
    stream_len = 0;
    add(lie, sizeof(lie));
    add(hb, n);
    start();
    feed_all(5);
    CHECK(got_len == 0); /* swallowed for now */
    dl_parser_poll(&parser, 29, 30, on_frame, NULL);
    CHECK(got_len == 0);
    dl_parser_poll(&parser, 30, 30, on_frame, NULL);
    CHECK(got_len == 1 && got[0].at == 10 && got[0].len == n);
    CHECK(parser.len == 0);

    /* half a frame, then silence, then a complete one */
    stream_len = 0;
    add(hb, 9);
    start();
    feed_all(5);
    dl_parser_poll(&parser, 100, 30, on_frame, NULL);
    CHECK(got_len == 0 && parser.len == 0);
    add(hb, n);
    for (size_t i = 9; i < stream_len; i++) {
        fed++;
        dl_parser_feed(&parser, stream + i, 1, 200, on_frame, NULL);
    }
    CHECK(got_len == 1 && got[0].known);
}

/* Messages that are not in the table are passed on by their length. */
static void test_unknown_ids(void)
{
    uint8_t odd[24] = {0xFD, 12, 0, 0, 5, 1, 1, 0x34, 0x12, 0x7F}; /* id 0x7F1234 */
    for (int i = 10; i < 24; i++) {
        odd[i] = (uint8_t)i;
    }
    uint8_t hb[32];
    dl_mav_ident_t id = {1, 196, 0};
    const size_t n = dl_mav_heartbeat(&id, hb, sizeof(hb));
    CHECK(dl_msg_find(0x7F1234) == NULL);

    /* delivered once the next frame starts behind it ... */
    stream_len = 0;
    add(hb, n);
    add(odd, sizeof(odd));
    start();
    feed_all(7);
    CHECK(got_len == 1);
    const uint8_t next = 0xFD;
    add(&next, 1);
    fed++;
    dl_parser_feed(&parser, &next, 1, 0, on_frame, NULL);
    CHECK(got_len == 2 && !got[1].known && got[1].msgid == 0x7F1234 && got[1].len == 24);

    /* ... or the line goes quiet for a moment, well before the time-out */
    stream_len = 0;
    add(odd, sizeof(odd));
    start();
    feed_all(7);
    dl_parser_poll(&parser, DL_CONFIRM_MS - 1, 500, on_frame, NULL);
    CHECK(got_len == 0);
    dl_parser_poll(&parser, DL_CONFIRM_MS, 500, on_frame, NULL);
    CHECK(got_len == 1 && parser.len == 0);

    /* something else behind it: it was not a frame */
    stream_len = 0;
    add(odd, sizeof(odd));
    add(hb + 1, n - 1);
    start();
    feed_all(7);
    dl_parser_poll(&parser, 30, 30, on_frame, NULL);
    CHECK(got_len == 0 && parser.len == 0);

    /* junk that announces an unknown message but swallowed a good frame */
    const uint8_t cover[6] = {0xFE, 40, 0, 1, 1, 13};
    uint8_t rest[30] = {0};
    rest[29] = 0xFD; /* even a start byte in the right place does not help it */
    stream_len = 0;
    add(cover, sizeof(cover));
    add(hb, n);
    add(rest, sizeof(rest));
    start();
    feed_all(7);
    dl_parser_poll(&parser, 30, 30, on_frame, NULL);
    CHECK(got_len == 1 && got[0].at == 6 && got[0].known);

    /* a new version 1 id, and incompatible flags we do not understand */
    const uint8_t v1[9] = {0xFE, 1, 0, 1, 1, 13, 0x55, 1, 2};
    CHECK(dl_msg_find(13) == NULL);
    stream_len = 0;
    add(hb, n);
    add(v1, sizeof(v1));
    uint8_t future[24];
    memcpy(future, odd, sizeof(future));
    future[2] = 0x02;
    add(future, sizeof(future));
    add(hb, n);
    start();
    feed_all(7);
    dl_parser_poll(&parser, 30, 30, on_frame, NULL);
    CHECK(got_len == 3 && got[1].len == 9 && got[2].msgid == 0);
}

int main(void)
{
    load_corpus();
    CHECK(corpus_len > 400);
    test_crc();
    test_whole_dialect();
    test_encoders();
    test_encoder_refuses_ground_station_ids();
    test_random_splits();
    test_garbage();
    test_bit_errors();
    test_false_start_and_silence();
    test_unknown_ids();
    return test_result("test_mavlink");
}
