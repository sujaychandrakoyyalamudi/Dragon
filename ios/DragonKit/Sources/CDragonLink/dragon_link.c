/* Gives the C target something to compile, and checks the header's layout with the app's compiler.
 * include/dragon_link_protocol.h is a copy of firmware/link/include/dragon_link_protocol.h; a unit
 * test compares the two, and ios/Tools/sync_generated.sh refreshes the copy. */
#include "dragon_link_protocol.h"

DL_STATIC_ASSERT(sizeof(dl_status_t) >= 68 && sizeof(dl_info_t) >= 208, version_1_sizes);
