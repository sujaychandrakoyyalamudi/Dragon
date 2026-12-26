/* The bridge's protocol header for Swift.
 *
 * ../protocol/dragon_link_protocol.h is an exact copy of firmware/link/include/dragon_link_protocol.h
 * (a unit test compares them; ios/Tools/sync_generated.sh refreshes the copy). Its struct tag "dl_info"
 * is also the name of a struct in Apple's <dlfcn.h>, so it gets another name while the header is read.
 * The type name dl_info_t stays as it is. */
#ifndef CDRAGONLINK_H
#define CDRAGONLINK_H

#define dl_info dragon_link_info
#include "../protocol/dragon_link_protocol.h"
#undef dl_info

#endif
