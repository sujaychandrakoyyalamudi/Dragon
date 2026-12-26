/* Minimal test helpers: count checks, report failures, repeatable random data. */
#ifndef DL_TEST_H
#define DL_TEST_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned long test_checks;
static unsigned long test_failures;

#define CHECK(cond)                                                             \
    do {                                                                        \
        test_checks++;                                                          \
        if (!(cond)) {                                                          \
            if (test_failures++ < 20) {                                         \
                printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
            }                                                                   \
        }                                                                       \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                   \
    do {                                                                        \
        const double va = (double)(a), vb = (double)(b);                        \
        test_checks++;                                                          \
        if (!(va - vb <= (tol) && vb - va <= (tol))) {                          \
            if (test_failures++ < 20) {                                         \
                printf("FAIL %s:%d: %s = %.6f, expected %.6f\n", __FILE__,      \
                       __LINE__, #a, va, vb);                                   \
            }                                                                   \
        }                                                                       \
    } while (0)

static inline int test_result(const char *name)
{
    printf("%s: %lu checks, %lu failed\n", name, test_checks, test_failures);
    return test_failures == 0 ? 0 : 1;
}

/* xorshift32 */
static uint32_t rnd_state = 1;

static inline void rnd_seed(uint32_t seed)
{
    rnd_state = seed * 2654435761u + 1u;
    if (rnd_state == 0) {
        rnd_state = 1;
    }
}

static inline uint32_t rnd(void)
{
    rnd_state ^= rnd_state << 13;
    rnd_state ^= rnd_state >> 17;
    rnd_state ^= rnd_state << 5;
    return rnd_state;
}

/* 0 .. n-1 */
static inline uint32_t rnd_below(uint32_t n)
{
    return rnd() % n;
}

/* ---- frames recorded with pymavlink (tests/data/frames.bin) ---- */

typedef struct test_frame {
    const uint8_t *data;
    uint16_t len;
    uint8_t kind; /* 1 = MAVLink 1, 2 = MAVLink 2, 3 = signed MAVLink 2 */
} test_frame_t;

#ifdef DL_TEST_DATA
static test_frame_t corpus[1024];
static unsigned corpus_len;

static inline void load_corpus(void)
{
    static uint8_t raw[65536];
    FILE *f = fopen(DL_TEST_DATA "/frames.bin", "rb");
    if (f == NULL) {
        printf("cannot open %s/frames.bin\n", DL_TEST_DATA);
        exit(2);
    }
    const size_t n = fread(raw, 1, sizeof(raw), f);
    fclose(f);
    size_t at = 0;
    while (at + 4 <= n) {
        test_frame_t *t = &corpus[corpus_len++];
        t->len = (uint16_t)(raw[at] | (raw[at + 1] << 8));
        t->kind = raw[at + 2];
        t->data = raw + at + 4;
        at += 4u + t->len;
    }
}
#endif /* DL_TEST_DATA */

#endif /* DL_TEST_H */
