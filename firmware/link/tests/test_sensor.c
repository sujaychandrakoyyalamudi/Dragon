/* ST's driver with our platform layer, talking to a simulated VL53L7CX. The
 * simulation knows only what the driver itself writes: it stores the firmware and
 * the settings it is given and builds its frames from the output list that ST's
 * code sends. */
#include "dl_sensor.h"
#include "test.h"

#include <string.h>

extern const uint8_t VL53L7CX_FIRMWARE[]; /* in st/vl53l7cx_buffers.h */

/* ---- the simulated sensor --------------------------------------------------- */

static uint8_t page;
static uint8_t firmware[3][0x8000];
static uint8_t settings[0x10000]; /* by ST's "DCI" number, numbers in our byte order */
static uint8_t reply[1024];       /* what can be read from UI_CMD_START */
static bool ranging;
static uint8_t streamcount;
static uint8_t frame[2048];       /* as it goes over the bus */
static uint32_t frame_bytes;

static unsigned transfers;
static uint32_t bus_bytes;
static uint32_t longest_write;
static uint32_t waited_ms;
static unsigned fail_at;       /* this transfer and all later ones fail, 0 = none */
static unsigned flips;         /* bits to damage in the next frame */
static unsigned flip_from, flip_to; /* in this part of the frame */
static uint8_t zones_answer;   /* 0 = honest; else what the sensor claims as its zone count */

static int16_t true_mm[64];
static uint8_t true_status[64];
static uint8_t true_targets[64];

static void swap(uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i += 4) {
        const uint8_t x[4] = {b[i + 3], b[i + 2], b[i + 1], b[i]};
        memcpy(b + i, x, 4);
    }
}

static uint32_t get32(const uint8_t *b)
{
    uint32_t v;
    memcpy(&v, b, 4);
    return v;
}

static void put32(uint8_t *b, uint32_t v)
{
    memcpy(b, &v, 4);
}

/* Builds a frame from the output list, in the way UM2884 describes it and ST's
 * parser reads it: 16 bytes of head, the blocks, 12 bytes of tail. */
static void make_frame(void)
{
    uint8_t f[sizeof(frame)] = {0};
    const uint16_t id = (uint16_t)(0x1230u + streamcount);
    f[8] = (uint8_t)(id >> 8);
    f[9] = (uint8_t)id;
    uint32_t at = 12;
    const uint32_t enabled = get32(settings + VL53L7CX_DCI_OUTPUT_ENABLES);
    for (unsigned k = 0; k < 12; k++) {
        const uint32_t head = get32(settings + VL53L7CX_DCI_OUTPUT_LIST + 4u * k);
        if (!(enabled & (1u << k))) {
            continue;
        }
        const uint32_t type = head & 15u;
        const uint32_t count = (head >> 4) & 0xFFFu;
        put32(f + at, head);
        at += 4;
        for (uint32_t z = 0; z < 64; z++) {
            const int16_t raw = (int16_t)(true_mm[z] * 4);
            if (head >> 16 == VL53L7CX_NB_TARGET_DETECTED_IDX) {
                f[at + z] = true_targets[z];
            } else if (head >> 16 == VL53L7CX_DISTANCE_IDX) {
                memcpy(f + at + 2u * z, &raw, 2);
            } else if (head >> 16 == VL53L7CX_TARGET_STATUS_IDX) {
                f[at + z] = true_status[z];
            }
        }
        at += type > 0 && type < 0xD ? type * count : count;
    }
    put32(f + at, 0x0000000Fu);
    f[at + 8] = (uint8_t)(id >> 8);
    f[at + 9] = (uint8_t)id;
    frame_bytes = at + 12;
    swap(f, frame_bytes);
    f[0] = streamcount;
    f[1] = 0x05;
    f[2] = 0x05;
    f[3] = 0x10;
    memcpy(frame, f, sizeof(frame));
}

static bool fails(uint32_t size)
{
    transfers++;
    bus_bytes += size;
    return fail_at != 0 && transfers >= fail_at;
}

static bool fake_read(uint8_t channel, uint16_t reg, uint8_t *data, uint32_t size)
{
    CHECK(channel == 5 && size > 0 && size <= 1024);
    if (fails(size + 5)) {
        memset(data, 0xA5, size); /* a failed read may leave anything */
        return false;
    }
    memset(data, 0, size);
    if (reg == 0x7FFF) {
        data[0] = page;
    } else if (page == 0 && reg <= 1) {
        data[0] = reg == 0 ? 0xF0 : 0x02;
    } else if (page == 0 && reg == 0x06) {
        data[0] = 1; /* booted */
    } else if (page == 1 && reg == 0x21) {
        data[0] = 0x10;
    } else if (page == 2 && reg == VL53L7CX_UI_CMD_STATUS) {
        data[0] = 2;
        data[1] = 3;
    } else if (page == 2 && reg == VL53L7CX_UI_CMD_START) {
        memcpy(data, reply, size);
    } else if (page == 2 && reg == 0 && ranging) {
        memcpy(data, frame, size);
        for (; size > 4 && flips > 0; flips--) {
            const uint32_t at = flip_from + rnd_below(flip_to - flip_from);
            data[at] ^= (uint8_t)(1u << rnd_below(8));
        }
    } else {
        CHECK(false); /* unexpected read */
    }
    return true;
}

static bool fake_write(uint8_t channel, uint16_t reg, const uint8_t *data, uint32_t size)
{
    CHECK(channel == 5 && size > 0);
    longest_write = size > longest_write ? size : longest_write;
    if (fails(size + 3)) {
        return false;
    }
    if (reg == 0x7FFF) {
        page = data[0];
    } else if (page >= 9 && page <= 11) {
        CHECK((uint32_t)reg + size <= sizeof(firmware[0]));
        memcpy(firmware[page - 9] + reg, data, size);
    } else if (page == 2 && reg >= VL53L7CX_UI_CMD_START) {
        /* a command is complete with the byte at UI_CMD_END; collect its pieces */
        static uint8_t cmd[VL53L7CX_UI_CMD_END - VL53L7CX_UI_CMD_START + 1];
        memcpy(cmd + (reg - VL53L7CX_UI_CMD_START), data, size);
        if (reg + size - 1u != VL53L7CX_UI_CMD_END) {
            return true;
        }
        const uint8_t *end = cmd + sizeof(cmd) - 4; /* the last 4 bytes tell what it is */
        if (end[1] == 0x02 && end[3] != 8) { /* read the factory calibration */
            memset(reply, 0x11, sizeof(reply));
        } else if (end[1] == 0x02) { /* read settings */
            const uint32_t index = (uint32_t)cmd[0x3F0] << 8 | cmd[0x3F1];
            const uint32_t n = (uint32_t)cmd[0x3F2] << 4 | cmd[0x3F3] >> 4;
            memset(reply, 0, sizeof(reply));
            memcpy(reply + 4, settings + index, n);
            if (index == VL53L7CX_DCI_ZONE_CONFIG && zones_answer != 0) {
                reply[4] = zones_answer;
                reply[5] = 1;
            }
            swap(reply, n + 12u);
        } else if (end[1] == 0x01) { /* write settings */
            const uint32_t n = ((uint32_t)end[2] << 8 | end[3]) - 8u;
            const uint8_t *head = cmd + sizeof(cmd) - n - 12;
            const uint32_t index = (uint32_t)head[0] << 8 | head[1];
            if (n <= 256 && index + n <= sizeof(settings) && index >= 0x5000) {
                memcpy(settings + index, head + 4, n);
                swap(settings + index, n);
            }
        } else if (end[1] == 0x03) { /* start */
            ranging = true;
            streamcount = 0;
            make_frame();
            put32(settings + 0x5448, frame_bytes);
        }
    } else if (page == 0 && reg == 0x000C) {
        ranging = false; /* the software reboot at the beginning */
    }
    return true;
}

static void fake_wait(uint32_t ms)
{
    waited_ms += ms;
}

static const dl_sensor_bus_t bus = {fake_read, fake_write, fake_wait};
static dl_sensor_t *S; /* on the heap, so that writing past its end is noticed */

static void new_sensor(void)
{
    page = 0;
    ranging = false;
    memset(firmware, 0, sizeof(firmware));
    memset(settings, 0, sizeof(settings));
    transfers = bus_bytes = longest_write = waited_ms = 0;
    fail_at = flips = 0;
    zones_answer = 0;
    dl_sensor_init(S, &bus, 5);
}

static void new_scene(void)
{
    for (int z = 0; z < 64; z++) {
        true_mm[z] = (int16_t)rnd_below(4000);
        true_targets[z] = rnd_below(8) != 0;
        true_status[z] = true_targets[z] ? 5 : 0;
    }
    streamcount = (uint8_t)(streamcount % 254 + 1);
    make_frame();
}

/* ---- tests -------------------------------------------------------------------- */

static int16_t mm[64];
static uint8_t status[64], targets[64];

static bool as_sent(void)
{
    for (int z = 0; z < 64; z++) {
        const uint8_t st = true_targets[z] ? true_status[z] : 255;
        if (mm[z] != true_mm[z] || targets[z] != true_targets[z] || status[z] != st) {
            return false;
        }
    }
    return true;
}

static void test_start_and_read(void)
{
    new_sensor();
    CHECK(dl_sensor_start(S, 10));
    CHECK(frame_bytes == DL_SENSOR_FRAME_BYTES); /* the constant is what ST's list gives */
    for (int k = 0; k < 3; k++) {
        CHECK(memcmp(firmware[k], VL53L7CX_FIRMWARE + 0x8000 * k, k < 2 ? 0x8000 : 0x5000) == 0);
    }
    CHECK(longest_write == DL_SENSOR_CHUNK);
    CHECK(settings[VL53L7CX_DCI_ZONE_CONFIG] == 8 && settings[VL53L7CX_DCI_ZONE_CONFIG + 1] == 8);
    CHECK(settings[VL53L7CX_DCI_FREQ_HZ + 1] == 10);
    CHECK(settings[VL53L7CX_DCI_RANGING_MODE + 1] == 1 &&
          settings[VL53L7CX_DCI_RANGING_MODE + 3] == 3); /* continuous */
    CHECK(settings[VL53L7CX_DCI_TARGET_ORDER] == VL53L7CX_TARGET_ORDER_CLOSEST);
    printf("start: %u transfers, %u bytes on the bus = %.2f s at 400 kHz, waits %u ms\n", transfers,
           (unsigned)bus_bytes, bus_bytes * 9 / 400e3, (unsigned)waited_ms);

    for (int i = 0; i < 1000; i++) {
        new_scene();
        bus_bytes = 0;
        CHECK(dl_sensor_read(S, mm, status, targets) == DL_TOF_FRAME && as_sent());
        CHECK(bus_bytes < 340);
        memset(mm, 0x55, sizeof(mm));
        CHECK(dl_sensor_read(S, mm, status, targets) == DL_TOF_NOTHING_NEW && mm[0] == 0x5555);
    }
    CHECK(S->st.platform.refused == 0);

    /* a second start of a running sensor */
    CHECK(dl_sensor_start(S, 15) && settings[VL53L7CX_DCI_FREQ_HZ + 1] == 15);
    new_scene();
    CHECK(dl_sensor_read(S, mm, status, targets) == DL_TOF_FRAME && as_sent());
}

/* The cable is pulled at any moment of the start. */
static void test_failure_during_start(void)
{
    new_sensor();
    CHECK(dl_sensor_start(S, 10));
    const unsigned all = transfers;
    for (unsigned k = 1; k <= all; k++) {
        new_sensor();
        fail_at = k;
        CHECK(!dl_sensor_start(S, 10));
        CHECK(transfers == k); /* it gives up at once, without waiting for answers */
        CHECK(waited_ms <= 500);
        CHECK(dl_sensor_read(S, mm, status, targets) == DL_TOF_ERROR);
        fail_at = 0;
        CHECK(dl_sensor_start(S, 10)); /* and can be started again */
        new_scene();
        CHECK(dl_sensor_read(S, mm, status, targets) == DL_TOF_FRAME && as_sent());
    }
    printf("cable pulled during any of the %u transfers of the start: always noticed at once\n",
           all);
}

/* The sensor answers with a wrong number of zones, from which ST's code computes
 * the length of the frames that it reads into a buffer of 1024 bytes. */
static void test_wrong_zone_count(void)
{
    for (int zones = 1; zones < 256; zones++) {
        new_sensor();
        zones_answer = (uint8_t)zones;
        CHECK(dl_sensor_start(S, 10) == (zones == 64));
        const dl_tof_result_t r = dl_sensor_read(S, mm, status, targets);
        CHECK(zones == 64 ? r != DL_TOF_ERROR : r == DL_TOF_ERROR);
    }
}

/* Damaged frames: never write outside the arrays, never take a damaged structure
 * for a picture of the world. */
static void test_damaged_frames(void)
{
    new_sensor();
    CHECK(dl_sensor_start(S, 10));
    static const struct {
        const char *what;
        unsigned from, to, bits;
    } kinds[] = {{"one bit anywhere", 4, 320, 1},     {"one bit in the head", 4, 16, 1},
                 {"one bit in a block header", 0, 0, 1}, {"8 bits anywhere", 4, 320, 8},
                 {"200 bits anywhere", 4, 320, 200},  {"one bit in the tail", 308, 320, 1}};
    static const unsigned headers[] = {16, 32, 40, 108, 240};
    for (size_t k = 0; k < sizeof(kinds) / sizeof(kinds[0]); k++) {
        unsigned refused = 0;
        unsigned right = 0;
        unsigned wrong = 0;
        unsigned most = 0;
        for (int i = 0; i < 20000; i++) {
            new_scene();
            flips = kinds[k].bits;
            flip_from = kinds[k].from;
            flip_to = kinds[k].to;
            if (kinds[k].to == 0) {
                flip_from = headers[rnd_below(5)];
                flip_to = flip_from + 4;
            }
            const dl_tof_result_t r = dl_sensor_read(S, mm, status, targets);
            CHECK(r != DL_TOF_NOTHING_NEW);
            if (r != DL_TOF_FRAME) {
                refused++;
                /* the sensor still has the frame: the next look fetches it again */
                CHECK(dl_sensor_read(S, mm, status, targets) == DL_TOF_FRAME && as_sent());
                continue;
            }
            unsigned zones = 0;
            for (int z = 0; z < 64; z++) {
                const uint8_t st = true_targets[z] ? true_status[z] : 255;
                zones += mm[z] != true_mm[z] || targets[z] != true_targets[z] || status[z] != st;
            }
            /* I2C has no checksum: a wrong bit inside a distance cannot be noticed,
             * but it spoils no more than its own zone */
            CHECK(zones <= kinds[k].bits);
            most = zones > most ? zones : most;
            right += zones == 0;
            wrong += zones != 0;
        }
        printf("%-26s refused %5u, unharmed %5u, up to %u zones wrong %5u\n", kinds[k].what, refused,
               right, most, wrong);
        CHECK(refused > 0);
    }
    /* the next good frame is fine again */
    flips = 0;
    new_scene();
    CHECK(dl_sensor_read(S, mm, status, targets) == DL_TOF_FRAME && as_sent());
}

int main(void)
{
    S = malloc(sizeof(*S));
    CHECK(S != NULL);
    test_start_and_read();
    test_failure_during_start();
    test_wrong_zone_count();
    test_damaged_frames();
    free(S);
    return test_result("test_sensor");
}
