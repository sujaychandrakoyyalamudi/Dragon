/*
 * Dragon S: where the obstacle sensors sit and where they look.
 *
 * *** PROVISIONAL *** The CAD is not final. These numbers assume a ring of six
 * sensors 105 mm from the centre of gravity, level with it, plus one sensor
 * 40 mm above it that looks up. Replace them with the CAD values and then set
 * DL_LAYOUT_S_PROVISIONAL to 0. Until then the app shows the layout as
 * provisional. Numbers can also be changed without a new firmware, with the
 * console command "layout" or the CONFIG characteristic.
 *
 * Millimetres and hundredths of a degree; x forward, y right, z down. The index
 * is the I2C mux channel (0 = front, then clockwise seen from above, 6 = up).
 */
#ifndef DL_LAYOUT_DRAGON_S_H
#define DL_LAYOUT_DRAGON_S_H

#include "dragon_link_protocol.h"

#define DL_LAYOUT_S_PROVISIONAL 1

static const dl_sensor_mount_t dl_layout_dragon_s[DL_SENSOR_COUNT] = {
    /*   x     y    z     yaw   pitch roll  what it is for                     */
    { 105,    0,   0,      0,     0,   0, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 0, {0}}, /* front       */
    {  53,   91,   0,   6000,     0,   0, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 0, {0}}, /* front right */
    { -53,   91,   0,  12000,     0,   0, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 0, {0}}, /* rear right  */
    {-105,    0,   0,  18000,     0,   0, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 0, {0}}, /* rear        */
    { -53,  -91,   0, -12000,     0,   0, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 0, {0}}, /* rear left   */
    {  53,  -91,   0,  -6000,     0,   0, DL_MOUNT_ENABLED | DL_MOUNT_FACES, 0, {0}}, /* front left  */
    {   0,    0, -40,      0,  9000,   0, DL_MOUNT_ENABLED | DL_MOUNT_UP,    0, {0}}, /* up          */
    {   0,    0,   0,      0,     0,   0, 0,                                 0, {0}}, /* spare       */
};

/* Where a scanning LiDAR would sit: in the middle, on top, its front to the
 * nose. Not fitted unless configured. Returns nearer than min_mm are the drone
 * itself (its corners are 153 mm from the centre). */
static const dl_lidar_setup_t dl_lidar_dragon_s = {
    .type = DL_LIDAR_NONE, .x_mm = 0, .y_mm = 0, .z_mm = -60, .yaw_cdeg = 0, .min_mm = 200};

#endif /* DL_LAYOUT_DRAGON_S_H */
