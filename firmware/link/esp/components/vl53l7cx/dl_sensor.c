#include "dl_sensor.h"

#include <string.h>

void dl_sensor_init(dl_sensor_t *s, const dl_sensor_bus_t *bus, uint8_t channel)
{
    memset(s, 0, sizeof(*s));
    s->st.platform.address = VL53L7CX_DEFAULT_I2C_ADDRESS;
    s->st.platform.bus = bus;
    s->st.platform.channel = channel;
}

bool dl_sensor_start(dl_sensor_t *s, uint8_t rate_hz)
{
    VL53L7CX_Configuration *st = &s->st;
    uint8_t alive = 0;
    st->platform.failed = false;
    if (vl53l7cx_is_alive(st, &alive) != 0 || alive == 0) {
        return false;
    }
    /* The order matters: a new resolution resets the rate. */
    if (vl53l7cx_init(st) != 0 ||
        vl53l7cx_set_resolution(st, VL53L7CX_RESOLUTION_8X8) != 0 ||
        vl53l7cx_set_ranging_frequency_hz(st, rate_hz) != 0 ||
        vl53l7cx_set_ranging_mode(st, VL53L7CX_RANGING_MODE_CONTINUOUS) != 0 ||
        vl53l7cx_set_target_order(st, VL53L7CX_TARGET_ORDER_CLOSEST) != 0 ||
        vl53l7cx_start_ranging(st) != 0) {
        return false;
    }
    /* ST's code computes the frame size from a number it reads from the sensor. */
    return st->data_read_size == DL_SENSOR_FRAME_BYTES;
}

dl_tof_result_t dl_sensor_read(dl_sensor_t *s, int16_t mm[DL_ZONE_COUNT],
                               uint8_t status[DL_ZONE_COUNT], uint8_t targets[DL_ZONE_COUNT])
{
    VL53L7CX_Configuration *st = &s->st;
    if (st->data_read_size != DL_SENSOR_FRAME_BYTES) {
        return DL_TOF_ERROR;
    }
    st->platform.failed = false;
    uint8_t ready = 0;
    if (vl53l7cx_check_data_ready(st, &ready) != 0) {
        return DL_TOF_ERROR;
    }
    if (ready == 0) {
        return DL_TOF_NOTHING_NEW;
    }
    VL53L7CX_ResultsData r;
    memset(&r, 0, sizeof(r));
    if (vl53l7cx_get_ranging_data(st, &r) != 0) {
        st->streamcount = 255; /* as after the start: the next look fetches this frame again */
        return DL_TOF_ERROR;
    }
    memcpy(mm, r.distance_mm, DL_ZONE_COUNT * sizeof(mm[0]));
    memcpy(status, r.target_status, DL_ZONE_COUNT);
    memcpy(targets, r.nb_target_detected, DL_ZONE_COUNT);
    return DL_TOF_FRAME;
}
