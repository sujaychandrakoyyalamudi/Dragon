/* The bridge used from several threads at once, as the firmware's tasks do. Run
 * it under ThreadSanitizer to find missing locks. */
#define _POSIX_C_SOURCE 200809L
#include <pthread.h>
#include <stdatomic.h>
#include <time.h>

#include "dl_link.h"
#include "lidar_sim.h"

static dl_link_t L;
static pthread_mutex_t mutex[DL_LOCK_COUNT];
static _Thread_local int held; /* no function may hold two locks */
static atomic_int nested;
static atomic_bool stop;

static void lock_take(void *ctx, int which)
{
    (void)ctx;
    if (held++ != 0) {
        atomic_fetch_add(&nested, 1);
    }
    pthread_mutex_lock(&mutex[which]);
}

static void lock_give(void *ctx, int which)
{
    (void)ctx;
    pthread_mutex_unlock(&mutex[which]);
    held--;
}

static uint32_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)(t.tv_sec * 1000 + t.tv_nsec / 1000000);
}

static void pause_us(long us)
{
    const struct timespec t = {0, us * 1000};
    nanosleep(&t, NULL);
}

static size_t telemetry(uint8_t *out, uint32_t msgid, uint8_t seq)
{
    uint8_t p[28];
    memset(p, seq | 1, sizeof(p));
    if (msgid == 0) {
        const uint8_t hb[9] = {0, 0, 0, 0, 2, 3, (uint8_t)(seq & 0x40 ? 0x80 : 0), 4, 3};
        memcpy(p, hb, sizeof(hb));
    }
    dl_mav_ident_t id = {1, 1, seq};
    return dl_mav_encode(&id, msgid, p, msgid == 0 ? 9 : 28, out, DL_MAV_MAX_FRAME);
}

static void *uart_rx(void *arg)
{
    (void)arg;
    uint8_t f[DL_MAV_MAX_FRAME];
    for (uint8_t i = 0; !atomic_load(&stop); i++) {
        const uint32_t ids[4] = {30, 33, 77, 0};
        const size_t n = telemetry(f, ids[i % 4], i);
        dl_link_from_fc(&L, f, n / 2, now_ms());
        dl_link_from_fc(&L, f + n / 2, n - n / 2, now_ms());
    }
    return NULL;
}

static unsigned uart_frames;
static unsigned uart_bad;

static void count_frame(void *ctx, const dl_frame_t *f)
{
    *(unsigned *)ctx += f->entry != NULL;
}

static void *uart_tx(void *arg)
{
    (void)arg;
    uint8_t f[DL_MAV_MAX_FRAME];
    dl_parser_t p;
    dl_parser_init(&p);
    while (!atomic_load(&stop)) {
        const size_t n = dl_link_to_fc(&L, f, sizeof(f));
        dl_parser_feed(&p, f, n, 0, count_frame, &uart_frames);
        uart_bad += p.len != 0;
    }
    uart_bad += p.errors;
    return NULL;
}

static void *phone_rx(void *arg)
{
    (void)arg;
    uint8_t f[DL_MAV_MAX_FRAME];
    for (uint32_t i = 0; !atomic_load(&stop); i++) {
        dl_link_from_phone(&L, f, telemetry(f, 76, (uint8_t)i), now_ms());
        pause_us(100);
        if (i % 1024 == 0) { /* discards all grids: not too often */
            dl_op_mask_t k = {(uint8_t)(i / 1024 % 8), 0, {(uint8_t)i, 0, 0, 0, 0, 0, 0, 0}};
            uint8_t cmd[14] = {DL_OP_MASK, (uint8_t)i, 0, sizeof(k)};
            memcpy(cmd + 4, &k, sizeof(k));
            (void)dl_link_config_write(&L, cmd, sizeof(cmd), now_ms());
        }
        if (i % 1024 == 512) {
            dl_link_phone(&L, 0);
            dl_link_phone(&L, DL_CHR_NUS_TX | DL_CHR_STATUS | DL_CHR_RANGES | DL_CHR_SCAN);
        }
    }
    return NULL;
}

static unsigned notified[DL_CHR_SCAN + 1];

static void *phone_tx(void *arg)
{
    (void)arg;
    uint8_t out[256];
    size_t n;
    while (!atomic_load(&stop)) {
        const dl_chr_t c = dl_link_to_phone(&L, now_ms(), out, 182, &n);
        notified[c] += n > 0;
    }
    return NULL;
}

static void *sensors(void *arg)
{
    (void)arg;
    int16_t mm[64];
    uint8_t st[64];
    uint8_t nb[64];
    for (uint32_t i = 0; !atomic_load(&stop); i++) {
        for (int z = 0; z < 64; z++) {
            mm[z] = (int16_t)(500 + (i * 37 + (uint32_t)z * 11) % 3000);
            st[z] = 5;
            nb[z] = 1;
        }
        dl_link_grid(&L, (uint8_t)(i % 7), mm, st, nb, now_ms());
        if (i % 1000 == 999) {
            dl_link_sensor_lost(&L, 3);
        }
        pause_us(100);
    }
    return NULL;
}

static void *lidar(void *arg)
{
    (void)arg;
    sim_lidar_t s = sim_ld19();
    const sim_thing_t wall = {4, -4, 4, 4, 0, 230};
    uint8_t p[47];
    while (!atomic_load(&stop)) {
        sim_packet(&s, &wall, 1, p);
        dl_link_from_lidar(&L, p, 20, now_ms());
        dl_link_from_lidar(&L, p + 20, 27, now_ms());
        (void)dl_link_lidar_port(&L);
        pause_us(200);
    }
    return NULL;
}

static void *housekeeping(void *arg)
{
    (void)arg;
    dl_status_t s;
    dl_info_t info;
    dl_config_t cfg;
    dl_scene_t scene;
    dl_board_state_t b = {.sensor_power = true, .ble_phy = 2, .ble_payload = 182, .ble_interval = 12};
    while (!atomic_load(&stop)) {
        b.servo_rail_fault = !b.servo_rail_fault;
        dl_link_poll(&L, now_ms());
        dl_link_set_board(&L, &b, now_ms());
        (void)dl_link_lidar_port(&L);
        dl_link_get_status(&L, &s, now_ms());
        dl_link_get_info(&L, &info);
        dl_link_get_config(&L, &cfg);
        dl_link_get_scene(&L, &scene);
        (void)dl_link_take_todo(&L);
    }
    return NULL;
}

int main(void)
{
    dl_config_t cfg;
    const dl_identity_t identity = {DL_BOARD_HOST, false, false, {0, 0}, "threads"};
    const dl_lock_t hooks = {lock_take, lock_give, NULL};
    for (int i = 0; i < DL_LOCK_COUNT; i++) {
        pthread_mutex_init(&mutex[i], NULL);
    }
    dl_config_defaults(&cfg, DL_AIRFRAME_S);
    cfg.lidar.type = DL_LIDAR_LD19;
    dl_link_init(&L, &cfg, &identity, &hooks, now_ms());
    dl_link_phone(&L, DL_CHR_NUS_TX | DL_CHR_STATUS | DL_CHR_RANGES | DL_CHR_SCAN);

    void *(*const jobs[])(void *) = {uart_rx, uart_tx, phone_rx, phone_tx, sensors, lidar, housekeeping};
    pthread_t t[7];
    for (int i = 0; i < 7; i++) {
        CHECK(pthread_create(&t[i], NULL, jobs[i], NULL) == 0);
    }
    const struct timespec run = {2, 0};
    nanosleep(&run, NULL);
    atomic_store(&stop, true);
    for (int i = 0; i < 7; i++) {
        pthread_join(t[i], NULL);
    }
    CHECK(atomic_load(&nested) == 0);
    CHECK(uart_bad == 0 && uart_frames > 100);
    CHECK(notified[DL_CHR_NUS_TX] > 10 && notified[DL_CHR_STATUS] >= 2 && notified[DL_CHR_RANGES] > 10);
    CHECK(notified[DL_CHR_SCAN] > 10);
    printf("  %u frames to the flight controller, %u + %u + %u + %u notifications\n", uart_frames,
           notified[DL_CHR_NUS_TX], notified[DL_CHR_STATUS], notified[DL_CHR_RANGES],
           notified[DL_CHR_SCAN]);
    return test_result("test_threads");
}
