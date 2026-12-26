/* The shared header: names, sizes, offsets, UUIDs in both spellings. */

/* Names that start with dl_ also belong to the dynamic linker. Apple's <dlfcn.h>
 * declares "struct dl_info"; Linux has it without a tag, so it is declared here
 * in the same way. If the protocol header used that tag, this file would not
 * compile, just as it once failed on macOS. */
#define _GNU_SOURCE
#include <dlfcn.h>
#ifndef __APPLE__
#include <link.h>
struct dl_info {
    const char *dli_fname;
    void *dli_fbase;
    const char *dli_sname;
    void *dli_saddr;
};
#endif

#include "dragon_link_protocol.h"
#include "test.h"

/* Every tag in the header must start with dragon_link_. */
static void check_tags(void)
{
    static const char *const words[] = {"struct ", "union ", "enum "};
    FILE *f = fopen(DL_TEST_DATA "/../../include/dragon_link_protocol.h", "r");
    CHECK(f != NULL);
    if (f == NULL) {
        return;
    }
    char line[256];
    unsigned structs = 0;
    while (fgets(line, sizeof(line), f) != NULL) {
        const char *p = line + strspn(line, " ");
        if (strncmp(p, "typedef ", 8) == 0) {
            p += 8;
        }
        for (int i = 0; i < 3; i++) {
            const size_t n = strlen(words[i]);
            if (strncmp(p, words[i], n) == 0) {
                CHECK(p[n] == '{' || strncmp(p + n, "dragon_link_", 12) == 0);
                structs += i == 0;
            }
        }
    }
    fclose(f);
    CHECK(structs >= 14);
}

static int hex(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

/* "6E400001-..." must equal the byte list, least significant byte first. */
static void check_uuid(const char *text, const uint8_t bytes[16])
{
    uint8_t parsed[16];
    int n = 0;
    CHECK(strlen(text) == 36);
    for (const char *p = text; *p != '\0' && n < 16;) {
        if (*p == '-') {
            p++;
            continue;
        }
        parsed[n++] = (uint8_t)(hex(p[0]) * 16 + hex(p[1]));
        p += 2;
    }
    CHECK(n == 16);
    for (int i = 0; i < 16; i++) {
        CHECK(parsed[i] == bytes[15 - i]);
    }
}

int main(void)
{
    const uint8_t nus[3][16] = {{DL_UUID_NUS_BYTES(1)}, {DL_UUID_NUS_BYTES(2)}, {DL_UUID_NUS_BYTES(3)}};
    const uint8_t link[6][16] = {{DL_UUID_LINK_BYTES(1)}, {DL_UUID_LINK_BYTES(2)},
                                 {DL_UUID_LINK_BYTES(3)}, {DL_UUID_LINK_BYTES(4)},
                                 {DL_UUID_LINK_BYTES(5)}, {DL_UUID_LINK_BYTES(6)}};
    check_tags();
    check_uuid(DL_UUID_NUS_SERVICE, nus[0]);
    check_uuid(DL_UUID_NUS_RX, nus[1]);
    check_uuid(DL_UUID_NUS_TX, nus[2]);
    check_uuid(DL_UUID_SERVICE, link[0]);
    check_uuid(DL_UUID_STATUS, link[1]);
    check_uuid(DL_UUID_RANGES, link[2]);
    check_uuid(DL_UUID_CONFIG, link[3]);
    check_uuid(DL_UUID_INFO, link[4]);
    check_uuid(DL_UUID_SCAN, link[5]);

    /* Offsets the app relies on; a change here needs a new protocol version. */
    CHECK(offsetof(dl_ranges_t, mm) == 8);
    CHECK(offsetof(dl_status_t, uptime_ms) == 4);
    CHECK(offsetof(dl_status_t, sensors_fitted) == 8);
    CHECK(offsetof(dl_status_t, to_phone_frames) == 24);
    CHECK(offsetof(dl_status_t, ble_payload) == 56);
    CHECK(offsetof(dl_status_t, learn_state) == 64);
    CHECK(offsetof(dl_status_t, lidar_turns) == 70);
    CHECK(offsetof(dl_status_t, lidar_points) == 72);
    CHECK(offsetof(dl_status_t, lidar_noise) == 74);
    CHECK(offsetof(dl_status_t, lidar_errors) == 76);
    CHECK(offsetof(dl_info_t, range_min_mm) == 8);
    CHECK(offsetof(dl_info_t, build) == 16);
    CHECK(offsetof(dl_info_t, sensors) == 32);
    CHECK(offsetof(dl_sensor_mount_t, yaw_cdeg) == 6);
    CHECK(offsetof(dl_sensor_mount_t, flags) == 12);
    CHECK(offsetof(dl_sensor_mount_t, mask) == 14);
    CHECK(offsetof(dl_config_cmd_t, payload) == 4);
    CHECK(offsetof(dl_op_mount_t, x_mm) == 2);
    CHECK(offsetof(dl_op_mask_t, mask) == 2);
    CHECK(offsetof(dl_lidar_setup_t, x_mm) == 2);
    CHECK(offsetof(dl_lidar_setup_t, yaw_cdeg) == 8);
    CHECK(offsetof(dl_lidar_setup_t, min_mm) == 10);
    CHECK(offsetof(dl_lidar_setup_t, bright) == 14);
    CHECK(offsetof(dl_lidar_setup_t, turns) == 17);
    CHECK(offsetof(dl_op_lidar_t, x_mm) == 2);
    CHECK(offsetof(dl_op_lidar_filter_t, bright) == 4);
    CHECK(offsetof(dl_scan_t, sequence) == 2);
    CHECK(offsetof(dl_scan_t, time_ms) == 4);
    CHECK(offsetof(dl_scan_t, turn_ms) == 8);
    CHECK(offsetof(dl_scan_t, bin_deg) == 10);
    CHECK(offsetof(dl_scan_t, count) == 11);

    /* Everything fits where it has to go. */
    CHECK(sizeof(dl_ranges_t) <= 182); /* one notification on any iPhone */
    CHECK(sizeof(dl_status_t) <= 182);
    CHECK(offsetof(dl_scan_t, bin) + 360 / 3 <= 182);
    CHECK(sizeof(dl_scan_t) <= 244);
    CHECK(sizeof(dl_info_t) <= 512); /* longest value a characteristic can have */
    CHECK(DL_MM_MASKED > 4000 && DL_MM_INVALID > DL_MM_MASKED && DL_MM_NO_TARGET > DL_MM_INVALID);
    return test_result("test_protocol");
}
