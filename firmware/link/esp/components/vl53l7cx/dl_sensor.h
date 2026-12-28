/* One VL53L7CX: start it, fetch its frames. */
#ifndef DL_SENSOR_H
#define DL_SENSOR_H

#include "dl_tof.h"
#include "vl53l7cx_api.h"

typedef struct dl_sensor {
    VL53L7CX_Configuration st; /* 2.4 kB, most of it ST's work buffer */
} dl_sensor_t;

void dl_sensor_init(dl_sensor_t *s, const dl_sensor_bus_t *bus, uint8_t channel);

/* Uploads the sensor's firmware and starts measuring: 8x8 zones, the nearest
 * target of each, at rate_hz. Takes about 2.3 s; returns at once when a transfer
 * fails. */
bool dl_sensor_start(dl_sensor_t *s, uint8_t rate_hz);

/* Looks for a new frame and fetches it. The arrays are in ST's zone order and only
 * written for DL_TOF_FRAME. */
dl_tof_result_t dl_sensor_read(dl_sensor_t *s, int16_t mm[DL_ZONE_COUNT],
                               uint8_t status[DL_ZONE_COUNT], uint8_t targets[DL_ZONE_COUNT]);

#endif /* DL_SENSOR_H */
