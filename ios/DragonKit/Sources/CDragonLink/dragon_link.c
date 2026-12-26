/* Gives the C target something to compile, and checks the layouts with the app's compiler. */
#include "CDragonLink.h"

DL_STATIC_ASSERT(sizeof(dl_status_t) >= 80 && sizeof(dl_info_t) >= 226 && sizeof(dl_scan_t) == 192, version_2_sizes);
