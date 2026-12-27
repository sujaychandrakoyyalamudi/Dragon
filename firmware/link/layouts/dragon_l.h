/*
 * Dragon L: where the obstacle sensors sit and where they look.
 *
 * From the CAD: hardware/cad/README.md, section 2(d), rounded to millimetres. The
 * position is the middle of the sensor's face. tests/test_airframes.c holds the
 * CAD's table a second time, in the CAD's own words, and fails if the two disagree.
 * When a sensor moves, change both. The numbers can also be changed without a new
 * firmware, with the console command "layout" or the CONFIG characteristic.
 *
 * NOT FINAL: the CAD still shows this drone's earlier version, with the four corner
 * boards upright; turned by 45 degrees their faces move by 1 to 2 mm. So the table is
 * marked provisional; the console and the INFO characteristic say so. With the final
 * numbers, set DL_LAYOUT_L_PROVISIONAL to 0, here and in the test.
 *
 * Millimetres and hundredths of a degree; x forward, y right, z down. The origin is
 * the middle between the four motors at the height of the main plate's upper face,
 * not the centre of gravity, which is up to 20 mm above it. The index is the I2C
 * mux channel (0 = nose, then clockwise seen from above, 6 = up).
 *
 * Nose and tail sensor are upright, cable socket up. The four corner sensors are
 * turned by 45 degrees about their line of sight, clockwise looking out from the
 * drone, so their sockets point up and to the right. Their pictures stand on a
 * corner: at the horizon they reach 39 degrees to each side instead of 30 and
 * overlap with those of their neighbours. If the frame has to turn a board the other
 * way, because of its cable say, change the sign of its roll, here and in the test.
 * The README, section 2, says how to check it with a hand.
 *
 * The socket of the upward sensor points to the nose, so the top row of its picture
 * is the one nearest to the nose: that is yaw 180 degrees, then 90 degrees up.
 *
 * The last column switches off single zones that see the drone itself, such as the
 * propeller tips: up to eight numbers, one for each row of the upright picture from
 * the top, bit 0x01 = its left column. With a roll of 4500 the zone at the left end
 * of the top row is the top corner, so {0x01} is that zone alone and {0x03, 0x01}
 * that zone and the two next to it.
 */
#ifndef DL_LAYOUT_DRAGON_L_H
#define DL_LAYOUT_DRAGON_L_H

#include "dragon_link_protocol.h"

#define DL_LAYOUT_L_PROVISIONAL 1

#define DL_RING (DL_MOUNT_ENABLED | DL_MOUNT_FACES)
static const dl_sensor_mount_t dl_layout_dragon_l[DL_SENSOR_COUNT] = {
    /*   x     y    z     yaw  pitch  roll  flags                              zones off            */
    { 137,    0, -10,      0,    0,    0, DL_RING,                          0, {0}}, /* nose        */
    { 118,  126,  23,   6000,    0, 4500, DL_RING,                          0, {0}}, /* front right */
    {-118,  126,  23,  12000,    0, 4500, DL_RING,                          0, {0}}, /* rear right  */
    {-161,    0, -39,  18000,    0,    0, DL_RING,                          0, {0}}, /* tail        */
    {-118, -126,  23, -12000,    0, 4500, DL_RING,                          0, {0}}, /* rear left   */
    { 118, -126,  23,  -6000,    0, 4500, DL_RING,                          0, {0}}, /* front left  */
    {-156,  -21, -87,  18000, 9000,    0, DL_MOUNT_ENABLED | DL_MOUNT_UP,   0, {0}}, /* up          */
    {   0,    0,   0,      0,    0,    0, 0,                                0, {0}}, /* not used    */
};
#undef DL_RING

/* Where the scanning LiDAR sits, which is standard on this drone: the middle of its
 * base at 0.0110, 0, -0.0834 with the cable side to the nose.
 *
 * The rest comes from the maker's drawing (STL-27L datasheet V0.3, pages 6 to 8;
 * the LD19 has the same housing). The beam is 27 mm above the base. The axis it
 * turns about is 4 mm nearer to the cable side than the middle of the base with its
 * screw ears. The LiDAR's zero, marked by the small triangle on its cap, is 90
 * degrees counter-clockwise from the cable side, seen from above: here it points to
 * the left.
 *
 * Returns nearer than min_mm are the drone itself (its corners are 276 mm from the
 * centre). */
static const dl_lidar_setup_t dl_lidar_dragon_l = {
    .type = DL_LIDAR_AUTO, .x_mm = 15, .y_mm = 0, .z_mm = -110, .yaw_cdeg = -9000, .min_mm = 320};

#endif /* DL_LAYOUT_DRAGON_L_H */
