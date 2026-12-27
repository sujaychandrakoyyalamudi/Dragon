/*
 * Dragon S: where the obstacle sensors sit and where they look.
 *
 * From the CAD: hardware/cad/README.md, section 2(d), rounded to millimetres. The
 * position is the middle of the sensor's face. tests/test_airframes.c holds the
 * CAD's table a second time, in the CAD's own words, and fails if the two disagree.
 * When a sensor moves, change both. The numbers can also be changed without a new
 * firmware, with the console command "layout" or the CONFIG characteristic.
 *
 * THE FRAME IS BEING CHANGED: the phone moves under the middle, the battery on top.
 * Every position here is still that of the earlier frame, so the table is marked
 * provisional; the console and the INFO characteristic say so. With the new numbers,
 * set DL_LAYOUT_S_PROVISIONAL to 0, here and in the test.
 *
 * Millimetres and hundredths of a degree; x forward, y right, z down. The origin is
 * the middle between the four motors at the height of the main plate's upper face,
 * not the centre of gravity, which is within 2 mm of it. The index is the I2C mux
 * channel (0 = nose, then clockwise seen from above, 6 = up).
 *
 * The four corner sensors hang upside down, because a cable leaving upward would
 * cross the propeller's inlet (DL_MOUNT_TURNED), and then every one of them is
 * turned by another 45 degrees about its line of sight, clockwise looking out from
 * the drone. The cable socket ends up pointing down and to the left. Their pictures
 * stand on a corner: at the horizon they reach 39 degrees to each side instead of
 * 30 and overlap with those of their neighbours. If the frame has to turn a board
 * the other way, because of its cable say, change the sign of its roll, here and in
 * the test. The README, section 2, says how to check it with a hand.
 *
 * The socket of the upward sensor points to the nose, so the top row of its picture
 * is the one nearest to the nose: that is yaw 180 degrees, then 90 degrees up.
 *
 * The last column switches off single zones that see the drone itself: up to eight
 * numbers, one for each row of the upright picture from the top, bit 0x01 = its left
 * column. With a roll of 4500 the zone at the left end of the top row is the top
 * corner, so {0x01} is that zone alone and {0x03, 0x01} that zone and the two next
 * to it.
 */
#ifndef DL_LAYOUT_DRAGON_S_H
#define DL_LAYOUT_DRAGON_S_H

#include "dragon_link_protocol.h"

#define DL_LAYOUT_S_PROVISIONAL 1

#define DL_RING (DL_MOUNT_ENABLED | DL_MOUNT_FACES)
static const dl_sensor_mount_t dl_layout_dragon_s[DL_SENSOR_COUNT] = {
    /*   x     y    z     yaw  pitch  roll  flags                              zones off            */
    {  77,    0,  -3,      0,    0,    0, DL_RING,                          0, {0}}, /* nose        */
    {  81,  105, -16,   6000,    0, 4500, DL_RING | DL_MOUNT_TURNED,        0, {0}}, /* front right */
    { -84,  103, -16,  12000,    0, 4500, DL_RING | DL_MOUNT_TURNED,        0, {0}}, /* rear right  */
    {-134,    0, -33,  18000,    0,    0, DL_RING,                          0, {0}}, /* tail        */
    { -81, -105, -16, -12000,    0, 4500, DL_RING | DL_MOUNT_TURNED,        0, {0}}, /* rear left   */
    {  84, -103, -16,  -6000,    0, 4500, DL_RING | DL_MOUNT_TURNED,        0, {0}}, /* front left  */
    {-129,  -20, -66,  18000, 9000,    0, DL_MOUNT_ENABLED | DL_MOUNT_UP,   0, {0}}, /* up          */
    {   0,    0,   0,      0,    0,    0, 0,                                0, {0}}, /* not used    */
};
#undef DL_RING

/* Where the scanning LiDAR sits, which is standard on this drone: the middle of its
 * base at 0.0295, 0, -0.0614 with the cable side to the right.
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
    .type = DL_LIDAR_AUTO, .x_mm = 30, .y_mm = 4, .z_mm = -88, .yaw_cdeg = 0, .min_mm = 200};

#endif /* DL_LAYOUT_DRAGON_S_H */
