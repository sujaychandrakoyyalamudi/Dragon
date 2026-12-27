/*
 * How old is an obstacle reading when the flight controller has it, and how busy is the
 * sensors' bus? The real scheduler (dl_tof.c) and the real bridge (dl_link.c) run
 * against models of the sensors, the bus and the serial line.
 *
 *     test_latency [seconds [repeats]]      default 60 3; the README's table: 300 8
 *
 * What the models assume, because there is no hardware yet:
 *   - A sensor measures without a pause on its own clock, which runs a little faster or
 *     slower than asked for. At 8x8 zones the light of one frame is collected during the
 *     whole period, so the age counts from the start of that period.
 *   - The bus needs 9 clock pulses per byte. Set to 400 kHz the ESP32 makes about 375,
 *     and its driver adds 100 us per transfer and 10 us per 32 bytes.
 *   - A phone sends 20 setpoints per second at the same time.
 *   - The LiDAR turns ten times a second by its own clock, up to 2 % fast or slow, and
 *     the board looks at its bytes every 10 ms. A return has no exposure to speak of: its
 *     age counts from the moment the beam looked there. The board uses a turn when it
 *     ends, at the tail.
 */
#include "dl_link.h"
#include "dl_tof.h"
#include "lidar_sim.h"
#include "test.h"

#include <math.h>
#include <stdlib.h>

#define SENSORS 7
#define STARTING 3            /* the sensor that is started again and again, if any */
#define NEVER 1e18
#define BUS_BYTE_US 24.0
#define TRANSFER_US 100.0
#define FIFO_US 10.0          /* per 32 bytes */
#define UART_BYTE_US 21.7     /* 460800 baud, 10 bits per byte */
#define UART_FIFO 128         /* bytes; the sending task waits until one frame fits */
#define FRAME_BYTES (1 + 2 + 1 + 320) /* address, register, address, data */
#define ASK_BYTES (1 + 2 + 1 + 4)
#define MUX_BYTES 2
#define START_BYTES (1 + 2 + 256)     /* one of the 360 pieces of a start */
#define START_PIECES 360
#define START_WAIT_US 422e3

typedef struct scenario {
    const char *name;
    uint8_t rate_hz;
    double clock;     /* the sensors' clocks are off by up to this much, or ... */
    double all_clock; /* ... all by this much */
    int16_t ring_mm;  /* what the ring sees all round; 0 = a wall ahead only */
    bool starting;
    double slow;      /* the bus takes this much longer than assumed */
    double worst_ms;  /* the limits that are tested: age ... */
    double least_hz;  /* ... frames per second from every sensor ... */
    double bus;       /* ... and share of the bus */
    enum { RING, BOTH, LIDAR_AHEAD, LIDAR_OLDEST } eyes; /* Dragon-S with its ring only; or
                         Dragon-L in a square room: with ring and LiDAR, the age is the ring's;
                         without a ring, the age of what the LiDAR saw straight ahead, or of
                         what it saw first, clockwise next to the tail */
} scenario_t;

typedef struct result {
    double median, p99, worst; /* age, ms */
    double fetch, wait, line;  /* the longest times of the parts, ms: from the end of the
                                  exposure to the bridge, to the next set, to the last byte */
    double bus, uart;          /* share of the time that they are busy with this */
    double rate, uneven;       /* share of its frames that were read, times the nominal rate;
                                  how much more often one sensor is read than another */
    double sets, frames;       /* per second, per set */
    double start_s;            /* how long starting one sensor takes */
} result_t;

static dl_link_t L;
static dl_tof_t T;
static int seconds = 60;
static int repeats = 3;
static double *ages;

static double transfer_us(const scenario_t *c, unsigned bytes)
{
    return (bytes * BUS_BYTE_US + TRANSFER_US + bytes / 32.0 * FIFO_US) * c->slow;
}

static size_t frame_v2(uint8_t *f, uint8_t sysid, uint8_t compid, uint8_t msgid, uint8_t len)
{
    f[0] = 0xFD;
    f[1] = len;
    f[2] = f[3] = f[4] = 0;
    f[5] = sysid;
    f[6] = compid;
    f[7] = msgid;
    f[8] = f[9] = 0;
    uint16_t crc = dl_crc_update(DL_CRC_INIT, f + 1, 9u + len);
    crc = dl_crc_update(crc, &dl_msg_find(msgid)->crc_extra, 1);
    f[10 + len] = (uint8_t)crc;
    f[11 + len] = (uint8_t)(crc >> 8);
    return 12u + len;
}

static int by_size(const void *a, const void *b)
{
    const double x = *(const double *)a;
    const double y = *(const double *)b;
    return (x > y) - (x < y);
}

static double larger(double a, double b)
{
    return a > b ? a : b;
}

static result_t run(const scenario_t *c, uint32_t seed)
{
    static const dl_identity_t identity = {DL_BOARD_HOST, true, false, {0, 0}, "test"};
    typedef struct reading {
        double exposed, ended, fetched, built; /* start and end of the exposure, then: at the
                                                  bridge, in a set */
    } reading_t;
    reading_t fresh[SENSORS];
    reading_t under_way[SENSORS];
    double period[SENSORS];
    double phase[SENSORS];
    double fetched[SENSORS] = {0}; /* end of the exposure of the last frame that was read */
    unsigned long count[SENSORS] = {0};
    result_t r = {0};

    const bool lidar = c->eyes != RING;
    const bool ring = c->eyes == RING || c->eyes == BOTH;
    dl_config_t config;
    dl_config_defaults(&config, lidar ? DL_AIRFRAME_L : DL_AIRFRAME_S);
    config.rate_hz = c->rate_hz;
    config.ring = ring;
    config.lidar.type = lidar ? DL_LIDAR_STL27L : DL_LIDAR_NONE;
    static uint8_t turn[180][47]; /* one turn of the LiDAR, from its zero, which is at the left */
    const unsigned asked = c->eyes == LIDAR_AHEAD ? 45 : 135; /* the packet whose age counts */
    unsigned packet = 0;
    double packet_us = 1e5 / 180;
    double looked = -1; /* when the LiDAR sent it, in this turn or the last */
    if (lidar) {
        sim_lidar_t dev = sim_stl27l();
        const double w = c->ring_mm / 1000.0 + 0.15;
        const sim_thing_t room[4] = {{w, -w, w, w, 0, 200}, {-w, -w, -w, w, 0, 200},
                                     {-w, w, w, w, 0, 200}, {-w, -w, w, -w, 0, 200}};
        for (int i = 0; i < 180; i++) {
            sim_packet(&dev, room, 4, turn[i]);
        }
    }
    dl_link_init(&L, &config, &identity, NULL, 0);
    dl_tof_init(&T, true, 0);
    rnd_seed(seed);
    for (int s = 0; s < SENSORS; s++) {
        const double off = c->all_clock + c->clock * ((int)rnd_below(2001) - 1000) / 1000.0;
        period[s] = 1e6 / c->rate_hz * (1.0 + off);
        phase[s] = period[s] * rnd_below(1000) / 1000.0;
        fresh[s].exposed = under_way[s].exposed = -1;
    }
    if (lidar) {
        packet = rnd_below(180);
        packet_us *= 1.0 + ((int)rnd_below(4001) - 2000) / 1e5;
    }
    /* All sensors run from the beginning; starting them is test_tof's business. */
    const uint8_t reading = !ring ? 0 : c->starting ? 0x7F & ~(1u << STARTING) : 0x7F;
    (void)dl_tof_tick(&T, reading, c->rate_hz, false, false, 0);
    (void)dl_tof_tick(&T, reading, c->rate_hz, false, false, 1000);
    for (int s; (s = dl_tof_start(&T, 1100)) >= 0;) {
        dl_tof_started(&T, s, true, 1100);
    }

    uint8_t heartbeat[32] = {0};
    heartbeat[10 + 4] = 2;     /* quadcopter */
    heartbeat[10 + 5] = 3;     /* ArduPilot */
    heartbeat[10 + 6] = 0x81;  /* armed, so nothing is held back */
    const size_t heartbeat_len = frame_v2(heartbeat, 1, 1, 0, 9);
    uint8_t setpoint[80] = {0};
    const size_t setpoint_len = frame_v2(setpoint, 255, 190, 84, 53);

    const double begin = 1.2e6;
    const double end = begin + seconds * 1e6;
    const double count_from = begin + 1e6; /* the phases have settled */
    double t_house = begin, t_phone = begin, t_uart = begin, t_reader = begin;
    double t_starter = c->starting ? begin : NEVER;
    double line_free = begin;
    double bus_free = begin;
    double t_packet = begin;
    double bus_busy = 0, line_busy = 0, start_began = 0;
    unsigned pieces = 0;
    unsigned long starts = 0, sets = 0, frames = 0;
    int asking = -1;  /* the sensor that the reader is asking or reading */
    double reading_end = -1; /* reading: the end of the exposure of that frame */
    int selected = -1;
    size_t n = 0;
    uint32_t last_sets = L.obstacle_sets;

    for (;;) {
        const double now = fmin(fmin(t_reader, t_house), fmin(fmin(t_phone, t_uart), t_starter));
        const uint32_t ms = (uint32_t)(now / 1000.0);
        if (now >= end) {
            break;
        }
        if (now == t_house) { /* the 10 ms loop */
            t_house += DL_POLL_MS * 1000.0;
            if (ms % 1000 < DL_POLL_MS) {
                dl_link_from_fc(&L, heartbeat, heartbeat_len, ms);
            }
            CHECK(dl_tof_tick(&T, reading, c->rate_hz, false, true, ms) == 0);
            for (; lidar && t_packet <= now; t_packet += packet_us) {
                const uint16_t turns = L.lidar.turn.sequence;
                dl_link_from_lidar(&L, turn[packet % 180], 47, ms);
                if (!ring && L.lidar.turn.sequence != turns && looked >= 0) {
                    fresh[0] = (reading_t){looked, now, now, 0};
                }
                if (packet++ % 180 == asked) {
                    looked = t_packet;
                }
            }
            dl_link_poll(&L, ms);
            if (L.obstacle_sets != last_sets) {
                last_sets = L.obstacle_sets;
                for (int s = 0; s < SENSORS; s++) {
                    if (fresh[s].exposed >= 0) {
                        under_way[s] = fresh[s];
                        under_way[s].built = now;
                        fresh[s].exposed = -1;
                    }
                }
            }
            t_uart = fmin(t_uart, fmax(now, line_free - UART_FIFO * UART_BYTE_US));
        } else if (now == t_phone) {
            t_phone += 50e3;
            dl_link_from_phone(&L, setpoint, setpoint_len, ms);
            t_uart = fmin(t_uart, fmax(now, line_free - UART_FIFO * UART_BYTE_US));
        } else if (now == t_uart) { /* the sending task */
            uint8_t f[DL_MAV_MAX_FRAME];
            const size_t len = dl_link_to_fc(&L, f, sizeof(f));
            if (len == 0) {
                t_uart = NEVER; /* until something new comes */
                continue;
            }
            line_free = fmax(line_free, now) + len * UART_BYTE_US;
            t_uart = fmax(now + 5, line_free - UART_FIFO * UART_BYTE_US);
            const uint32_t msgid = f[7] | (uint32_t)f[8] << 8 | (uint32_t)f[9] << 16;
            const bool point = msgid == DL_MSGID_OBSTACLE_DISTANCE_3D;
            const bool up = msgid == DL_MSGID_DISTANCE_SENSOR;
            if (!point && !up) {
                continue;
            }
            frames++;
            line_busy += len * UART_BYTE_US;
            float x;
            float limit;
            memcpy(&x, f + 10 + 4, 4);
            memcpy(&limit, f + 10 + 20, 4);
            const bool last = point && x > limit; /* the point out of range ends the set */
            sets += last;
            for (int s = 0; s < SENSORS; s++) {
                reading_t *p = &under_way[s];
                if (p->exposed < 0 || !(s == 6 ? up : last)) {
                    continue;
                }
                if (p->exposed >= count_from) {
                    ages[n++] = (line_free - p->exposed) / 1000.0;
                    r.fetch = larger(r.fetch, (p->fetched - p->ended) / 1000.0);
                    r.wait = larger(r.wait, (p->built - p->fetched) / 1000.0);
                    r.line = larger(r.line, (line_free - p->built) / 1000.0);
                }
                p->exposed = -1;
            }
        } else if (now == t_starter) { /* gets the bus only when the reader leaves it */
            if (bus_free > now) {
                t_starter = bus_free + 1;
                continue;
            }
            if (pieces == 0) {
                start_began = now;
            }
            const double t = transfer_us(c, START_BYTES);
            bus_busy += t;
            bus_free = now + t;
            t_starter = bus_free + 1;
            selected = STARTING;
            if (++pieces == START_PIECES) {
                pieces = 0;
                starts++;
                t_starter += START_WAIT_US;
                r.start_s += (t_starter - start_began) / 1e6;
            }
        } else { /* the reader's last transfer has ended, or its pause */
            if (asking >= 0) {
                const int s = asking;
                const double ended = phase[s] + floor((now - phase[s]) / period[s]) * period[s];
                if (reading_end < 0 && ended > fetched[s] + 1) { /* there is a new frame: read it */
                    reading_end = ended;
                    const double t = transfer_us(c, FRAME_BYTES);
                    bus_busy += t;
                    t_reader = bus_free = now + t;
                    continue;
                }
                if (reading_end >= 0) {
                    int16_t mm[DL_ZONE_COUNT];
                    uint8_t status[DL_ZONE_COUNT];
                    uint8_t targets[DL_ZONE_COUNT];
                    for (int z = 0; z < DL_ZONE_COUNT; z++) {
                        mm[z] = s == 6 ? 3000 : c->ring_mm > 0 ? c->ring_mm : (int16_t)(s == 0 ? 2000 : 0);
                        status[z] = mm[z] > 0 ? 5 : 255;
                        targets[z] = mm[z] > 0;
                    }
                    dl_link_grid(&L, (uint8_t)s, mm, status, targets, ms);
                    fetched[s] = reading_end;
                    fresh[s].exposed = reading_end - period[s];
                    fresh[s].ended = reading_end;
                    fresh[s].fetched = now;
                    count[s]++;
                }
                dl_tof_looked(&T, s, reading_end >= 0 ? DL_TOF_FRAME : DL_TOF_NOTHING_NEW, ms);
                reading_end = -1;
            }
            asking = dl_tof_look(&T, ms);
            if (asking < 0) {
                t_reader = (floor(now / 1000.0) + 1.0) * 1000.0; /* vTaskDelay(1) */
                continue;
            }
            const double t = transfer_us(c, ASK_BYTES) + (selected != asking ? transfer_us(c, MUX_BYTES) : 0);
            selected = asking;
            bus_busy += t;
            t_reader = bus_free = fmax(now, bus_free) + t; /* a piece of a start may be under way */
        }
    }

    CHECK(n > 5u * (unsigned)seconds && L.obstacle_unsent == 0);
    qsort(ages, n, sizeof(ages[0]), by_size);
    r.median = ages[n / 2];
    r.p99 = ages[n * 99 / 100];
    r.worst = ages[n - 1];
    r.bus = bus_busy / (end - begin);
    r.uart = line_busy / (end - begin);
    r.sets = (double)sets / seconds;
    r.frames = (double)frames / sets;
    r.start_s = starts > 0 ? r.start_s / starts : 0;
    double most = 0;
    double least = NEVER;
    r.rate = ring ? NEVER : (double)n / (seconds - 1); /* turns of the LiDAR */
    for (int s = 0; s < SENSORS; s++) {
        if (reading & (1u << s)) {
            r.rate = fmin(r.rate, count[s] * period[s] / (end - begin) * c->rate_hz);
            most = larger(most, count[s]);
            least = fmin(least, count[s]);
        }
    }
    r.uneven = ring ? 1.0 - least / most : 0;
    return r;
}

/* The worst of several runs. */
static void study(const scenario_t *c)
{
    result_t w = {.rate = NEVER};
    for (int i = 0; i < repeats; i++) {
        const result_t r = run(c, (uint32_t)i + 1);
        w.median = larger(w.median, r.median);
        w.p99 = larger(w.p99, r.p99);
        w.worst = larger(w.worst, r.worst);
        w.fetch = larger(w.fetch, r.fetch);
        w.wait = larger(w.wait, r.wait);
        w.line = larger(w.line, r.line);
        w.bus = larger(w.bus, r.bus);
        w.uart = larger(w.uart, r.uart);
        w.rate = fmin(w.rate, r.rate);
        w.uneven = larger(w.uneven, r.uneven);
        w.sets = larger(w.sets, r.sets);
        w.frames = larger(w.frames, r.frames);
        w.start_s = larger(w.start_s, r.start_s);
    }
    printf("%-34s %4.0f %4.0f %4.0f | %4.0f %3.0f %3.0f | %3.0f %5.2f | %4.1f %4.1f %3.0f |", c->name,
           w.median, w.p99, w.worst, w.fetch, w.wait, w.line, 100 * w.bus, w.rate, w.sets, w.frames,
           100 * w.uart);
    if (w.start_s > 0) {
        printf(" %.1f", w.start_s);
    }
    printf("\n");
    CHECK(w.worst < c->worst_ms && w.rate > c->least_hz && w.bus < c->bus);
    /* A slow bus slows all sensors alike; otherwise only their clocks differ. */
    CHECK(w.uneven < (w.bus > 0.995 && !c->starting ? 0.01 : 2.0 * c->clock + 0.005));
    CHECK(w.uart < 0.5); /* half of the serial line stays free */
}

int main(int argc, char **argv)
{
    static const scenario_t cases[] = {
        {"10 Hz, wall ahead", 10, 0.02, 0, 0, false, 1, 205, 9.9, 0.66, RING},
        {"10 Hz, obstacles all round", 10, 0.02, 0, 1500, false, 1, 235, 9.9, 0.66, RING},
        {"10 Hz, the same, L with LiDAR", 10, 0.02, 0, 1500, false, 1, 255, 9.9, 0.66, BOTH},
        {"10 Hz, one sensor being started", 10, 0.02, 0, 0, true, 1, 205, 9.9, 0.99, RING},
        {"10 Hz, sensors 8 % fast", 10, 0.01, -0.08, 0, false, 1, 205, 9.9, 0.70, RING},
        {"10 Hz, sensors 8 % slow", 10, 0.01, 0.08, 0, false, 1, 215, 9.9, 0.66, RING},
        {"10 Hz, bus 1.5 times slower", 10, 0.02, 0, 0, false, 1.5, 235, 9.9, 0.97, RING},
        {"10 Hz, bus 2 times slower", 10, 0.02, 0, 0, false, 2, 270, 8.0, 1.01, RING},
        {"15 Hz, wall ahead", 15, 0.02, 0, 0, false, 1, 175, 14.8, 0.97, RING},
        {"15 Hz, one sensor being started", 15, 0.02, 0, 0, true, 1, 175, 14.8, 1.00, RING},
        {"5 Hz, wall ahead", 5, 0.02, 0, 0, false, 1, 300, 4.95, 0.40, RING},
        {"no ring: LiDAR, straight ahead", 10, 0, 0, 1500, false, 1, 115, 9.7, 0.01, LIDAR_AHEAD},
        {"no ring: LiDAR, its oldest reading", 10, 0, 0, 1500, false, 1, 165, 9.7, 0.01, LIDAR_OLDEST},
    };
    if (argc > 1) {
        seconds = atoi(argv[1]);
    }
    if (argc > 2) {
        repeats = atoi(argv[2]);
    }
    /* 15 Hz, at most 11 % more from a fast clock */
    ages = seconds >= 10 ? malloc((size_t)seconds * 17 * SENSORS * sizeof(*ages)) : NULL;
    if (ages == NULL) {
        return 2;
    }
    printf("                                   age in ms:     | longest parts | bus  frames| sets      uart|"
           " start\n"
           "                                   half 99%% most | fetch set line|  %%   per s | per s size  %%  |"
           " s\n");
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        study(&cases[i]);
    }
    free(ages);
    return test_result("test_latency");
}
