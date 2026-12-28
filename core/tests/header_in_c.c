/* The header has to work in plain C99, which is how Swift reads it. */
#include "dragon_core.h"

unsigned c_struct_size(int n) {
    const unsigned size[] = {sizeof(dr_vec3), sizeof(dr_vehicle_state), sizeof(dr_camera_attitude), sizeof(dr_detection), sizeof(dr_shot),
                             sizeof(dr_limits), sizeof(dr_config), sizeof(dr_subject), sizeof(dr_command), sizeof(dr_obstacle),
                             sizeof(dr_plan_item), sizeof(dr_mission_status)};
    return n < (int)(sizeof size / sizeof size[0]) ? size[n] : 0;
}
