/*
 * Dragon S: where the obstacle sensors sit and where they look.
 *
 * From the CAD: hardware/cad/README.md, section 2(d), rounded to millimetres. The
 * position is the middle of the sensor's face. tests/test_airframes.c holds the
 * CAD's table a second time, in the CAD's own words, and fails if the two disagree.
 * When a sensor moves, change both. The numbers can also be changed without a new
 * firmware, with the console command "layout" or the CONFIG characteristic. Set
 * DL_LAYOUT_S_PROVISIONAL to 1 while they are guesses; the app then says so.
 *
 * Millimetres and hundredths of a degree; x forward, y right, z down. The origin is
 * the middle between the four motors at the height of the main plate's upper face,
 * not the centre of gravity, which is within 2 mm of it. The index is the I2C mux
 * channel (0 = nose, then clockwise seen from above, 6 = up).
 *
 * The four corner sensors hang upside down, cable socket down, because a cable
 * leaving upward would cross the propeller's inlet (DL_MOUNT_TURNED). The socket
 * of the upward sensor points to the nose, so the top row of its picture is the
 * one nearest to the nose: that is yaw 180 degrees, then 90 degrees up.
 */
#ifndef DL_LAYOUT_DRAGON_S_H
#define DL_LAYOUT_DRAGON_S_H

#include "dragon_link_protocol.h"

#define DL_LAYOUT_S_PROVISIONAL 0

#define DL_RING (DL_MOUNT_ENABLED | DL_MOUNT_FACES)
static const dl_sensor_mount_t dl_layout_dragon_s[DL_SENSOR_COUNT] = {
    /*   x     y    z     yaw  pitch roll  flags                                     */
    {  77,    0,  -3,      0,    0,   0, DL_RING,                          0, {0}}, /* nose        */
    {  82,  103, -16,   6000,    0,   0, DL_RING | DL_MOUNT_TURNED,        0, {0}}, /* front right */
    { -82,  103, -16,  12000,    0,   0, DL_RING | DL_MOUNT_TURNED,        0, {0}}, /* rear right  */
    {-134,    0, -33,  18000,    0,   0, DL_RING,                          0, {0}}, /* tail        */
    { -82, -103, -16, -12000,    0,   0, DL_RING | DL_MOUNT_TURNED,        0, {0}}, /* rear left   */
    {  82, -103, -16,  -6000,    0,   0, DL_RING | DL_MOUNT_TURNED,        0, {0}}, /* front left  */
    {-129,  -20, -66,  18000, 9000,   0, DL_MOUNT_ENABLED | DL_MOUNT_UP,   0, {0}}, /* up          */
    {   0,    0,   0,      0,    0,   0, 0,                                0, {0}}, /* not used    */
};
#undef DL_RING

/* Where the scanning LiDAR sits if it is fitted (an option on this drone): the
 * middle of its base at 0.0295, 0, -0.0614 with the cable side to the right.
 *
 * The rest comes from the maker's drawing (STL-27L datasheet V0.3, pages 6 to 8;
 * the LD19 has the same housing). The beam is 27 mm above the base. The axis it
 * turns about is 4 mm nearer to the cable side than the middle of the base with its
 * screw ears. The LiDAR's zero, marked by the small triangle on its cap, is 90
 * degrees counter-clockwise from the cable side, seen from above: here it points to
 * the nose.
 *
 * Returns nearer than min_mm are the drone itself (its corners are 153 mm from the
 * centre). */
static const dl_lidar_setup_t dl_lidar_dragon_s = {
    .type = DL_LIDAR_NONE, .x_mm = 30, .y_mm = 4, .z_mm = -88, .yaw_cdeg = 0, .min_mm = 200};

#endif /* DL_LAYOUT_DRAGON_S_H */
