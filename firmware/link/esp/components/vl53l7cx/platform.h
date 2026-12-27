/*
 * What ST's VL53L7CX driver needs from the board (the names are ST's), plus the
 * choice of what the sensor sends. Written for Dragon Link; ST's own files are in
 * st/ and unchanged.
 */
#ifndef DL_VL53L7CX_PLATFORM_H
#define DL_VL53L7CX_PLATFORM_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* One bus with all sensors behind a multiplexer. Every sensor keeps the same
 * address, so transfers name the multiplexer's channel. Transfers may block. */
typedef struct dl_sensor_bus {
    bool (*read)(uint8_t channel, uint16_t reg, uint8_t *data, uint32_t size);
    bool (*write)(uint8_t channel, uint16_t reg, const uint8_t *data, uint32_t size);
    void (*wait_ms)(uint32_t ms);
} dl_sensor_bus_t;

typedef struct {
    uint16_t address; /* ST's code wants it; not used, all sensors keep the default */
    const dl_sensor_bus_t *bus;
    uint8_t channel;
    /* Set by the first transfer that fails, cleared by dl_sensor.c. While it is
     * set, nothing touches the bus and nothing waits: ST's code would otherwise
     * go on for up to a minute with a sensor that is no longer there. */
    bool failed;
    uint32_t refused; /* frames refused because their structure was damaged */
} VL53L7CX_Platform;

/* What the sensor sends: for each zone the nearest target, its status and the
 * number of targets. Everything else is left out to keep the frame short. */
#define VL53L7CX_NB_TARGET_PER_ZONE 1U
#define VL53L7CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L7CX_DISABLE_NB_SPADS_ENABLED
#define VL53L7CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L7CX_DISABLE_RANGE_SIGMA_MM
#define VL53L7CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L7CX_DISABLE_MOTION_INDICATOR

/* The resulting frame: 24 bytes of frame around the blocks, 4 for the start mark,
 * 16 meta data, 8 common data, and 4 + 64, 4 + 128, 4 + 64 bytes that we want. */
#define DL_SENSOR_FRAME_BYTES 320u

/* Longer writes are split, so that other sensors can be read in between. */
#define DL_SENSOR_CHUNK 256u

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t *value);
uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t value);
uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size);
uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size);
void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p, uint32_t ms);

#endif /* DL_VL53L7CX_PLATFORM_H */
