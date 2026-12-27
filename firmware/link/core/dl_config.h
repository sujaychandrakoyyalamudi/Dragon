/*
 * Settings: defaults, checks, storage format and the CONFIG commands. Pure
 * functions: they change only what is passed in, and report in
 * dl_config_action_t what the caller has to do.
 */
#ifndef DL_CONFIG_H
#define DL_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dragon_link_protocol.h"

#define DL_RATE_MAX_HZ 15u /* the sensor's limit with 8x8 zones */

typedef struct dl_config {
    uint8_t airframe; /* DL_AIRFRAME_ */
    uint8_t ranging_on;
    uint8_t rate_hz;
    uint8_t ring;          /* 0 = this drone has no ring of small sensors */
    uint8_t custom_layout; /* a mount was changed from the built-in table */
    uint8_t custom_lidar;  /* the LiDAR's place is not the built-in one */
    uint16_t min_mm;
    uint16_t max_mm;
    dl_sensor_mount_t mount[DL_SENSOR_COUNT];
    dl_lidar_setup_t lidar; /* filter fields: 0 = built-in value */
} dl_config_t;
DL_STATIC_ASSERT(sizeof(dl_config_t) == 204, dl_config_size);

void dl_config_defaults(dl_config_t *c, uint8_t airframe);
bool dl_config_valid(const dl_config_t *c);
/* The ports that have a sensor (bit set): those enabled in the layout, none without
 * a ring. Nobody else has to know about the setting `ring`. */
uint8_t dl_config_fitted(const dl_config_t *c);
/* True if the built-in layout of this airframe is still marked provisional. */
bool dl_layout_provisional(uint8_t airframe);

/* The LiDAR's settings with the built-in filter values for this type (one of
 * DL_LIDAR_STL27L, DL_LIDAR_LD19) and airframe filled in. */
dl_lidar_setup_t dl_config_lidar(const dl_config_t *c, uint8_t type);

/* Storage format for flash: magic, version, settings, checksum. */
#define DL_CONFIG_BLOB_SIZE (4u + sizeof(dl_config_t) + 2u)
size_t dl_config_pack(const dl_config_t *c, uint8_t *out, size_t out_size);
/* False (and *c untouched) if the blob is damaged, from another version or
 * contains impossible values. Positions that nobody has changed are taken from this
 * program instead of the blob, so that an update corrects them. */
bool dl_config_unpack(dl_config_t *c, const uint8_t *in, size_t len);

/* What a command asks the caller to do after it returned DL_RESULT_OK. */
typedef struct dl_config_action {
    bool reload;  /* settings changed: hand them to the ranging code */
    bool save;    /* store the settings in flash */
    uint8_t restart_sensors; /* bit set */
    bool learn_start;
    bool learn_cancel;
    uint8_t learn_seconds;
    uint16_t learn_near_mm;
    bool wifi_change;
    bool wifi_on;
    bool restart_lidar; /* type or place of the LiDAR was set: start it again */
} dl_config_action_t;

/* Runs one CONFIG command (dl_config_cmd_t as received). Returns DL_RESULT_. On
 * failure neither *c nor the outside world changes. While the flight controller
 * is armed, everything that could blind the obstacle sensors, write to flash or
 * disturb the radio is refused. */
uint8_t dl_config_command(dl_config_t *c, const uint8_t *cmd, size_t len, bool armed,
                          bool wifi_supported, dl_config_action_t *action);

#endif /* DL_CONFIG_H */
