/*
 * MAVLink 1/2 framing: checksum, a streaming parser that recovers from damaged
 * data, and the few encoders the bridge needs for its own messages.
 *
 * Nothing here allocates memory or blocks.
 */
#ifndef DL_MAVLINK_H
#define DL_MAVLINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DL_MAV_STX_V1 0xFEu
#define DL_MAV_STX_V2 0xFDu
#define DL_MAV_MAX_FRAME 280u /* 10 header + 255 payload + 2 checksum + 13 signature */
#define DL_MAV_IFLAG_SIGNED 0x01u

/* Message ids the bridge looks at or creates. */
enum {
    DL_MSGID_HEARTBEAT = 0,
    DL_MSGID_DISTANCE_SENSOR = 132,
    DL_MSGID_STATUSTEXT = 253,
    DL_MSGID_OBSTACLE_DISTANCE_3D = 11037
};

/* ---- message table (generated, see tools/gen_msg_table.py) --------------- */

enum { DL_MSG_LATEST = 0x01 }; /* telemetry: only the newest copy matters */

typedef struct dl_msg_entry {
    uint32_t id;
    uint8_t crc_extra;
    uint8_t flags;
    uint8_t key[2]; /* payload offsets of instance numbers, 255 = none */
} dl_msg_entry_t;

extern const dl_msg_entry_t dl_msg_table[];
extern const uint16_t dl_msg_table_len;

/* Returns NULL if the id is not in the table. */
const dl_msg_entry_t *dl_msg_find(uint32_t id);

/* ---- checksum ------------------------------------------------------------ */

#define DL_CRC_INIT 0xFFFFu
uint16_t dl_crc_update(uint16_t crc, const uint8_t *data, size_t len);

/* ---- parser -------------------------------------------------------------- */

/* One complete frame. Pointers are valid only during the callback. */
typedef struct dl_frame {
    const uint8_t *data; /* the frame exactly as received */
    uint16_t len;
    const uint8_t *payload;
    uint8_t payload_len;
    uint8_t sysid;
    uint8_t compid;
    uint32_t msgid;
    const dl_msg_entry_t *entry; /* NULL: unknown id, checksum could not be checked */
} dl_frame_t;

typedef void (*dl_frame_fn)(void *ctx, const dl_frame_t *frame);

/* Byte at `offset` of the payload; MAVLink 2 cuts trailing zeros off, so a
 * missing byte is zero. */
uint8_t dl_frame_byte(const dl_frame_t *frame, uint8_t offset);

typedef struct dl_parser {
    uint8_t buf[DL_MAV_MAX_FRAME + 1]; /* one frame plus one byte of look-ahead */
    uint16_t len;
    bool in_sync;     /* no junk since the last good frame */
    uint32_t last_ms; /* when the last byte arrived */
    uint32_t frames;
    uint32_t errors;     /* damaged frames and runs of junk */
    uint32_t junk_bytes; /* bytes thrown away */
} dl_parser_t;

void dl_parser_init(dl_parser_t *p);

/* Feed any number of bytes, split anywhere. `fn` is called for every
 * well-formed frame, in order.
 *
 * Damaged data: a frame whose checksum is wrong is rejected by dropping only its
 * first byte and searching again from the next one, so good frames that were
 * swallowed by a false start are still found. The checksum of a frame whose id
 * is not in the table cannot be verified; it is passed on by its length once
 * the next start byte or a pause of DL_CONFIRM_MS confirms where it ends, and
 * only if no checksum-valid frame is hidden inside it. */
#define DL_CONFIRM_MS 20u
void dl_parser_feed(dl_parser_t *p, const uint8_t *data, size_t len, uint32_t now_ms,
                    dl_frame_fn fn, void *ctx);

/* Call regularly. If an unfinished frame has seen no new byte for timeout_ms it
 * is given up and whatever it had swallowed is examined again. Without this a
 * single false start byte could hold back slow traffic such as heartbeats. */
void dl_parser_poll(dl_parser_t *p, uint32_t now_ms, uint32_t timeout_ms, dl_frame_fn fn,
                    void *ctx);

/* ---- encoders ------------------------------------------------------------ */

/* Who a frame comes from. */
typedef struct dl_mav_ident {
    uint8_t sysid;
    uint8_t compid;
    uint8_t seq;
} dl_mav_ident_t;

/* True if the bridge may originate frames with this system id. Ground-station
 * ids are refused: a frame from the phone's id would keep the flight
 * controller's ground-station failsafe quiet after the phone is gone. */
bool dl_mav_sysid_allowed(uint8_t sysid);

/* Builds a MAVLink 2 frame. Returns its length, or 0 if it was refused (system
 * id not allowed, unknown message, does not fit). The sequence number advances
 * only on success. Every encoder below goes through this function. */
size_t dl_mav_encode(dl_mav_ident_t *id, uint32_t msgid, const uint8_t *payload, size_t len,
                     uint8_t *out, size_t out_size);

size_t dl_mav_heartbeat(dl_mav_ident_t *id, uint8_t *out, size_t out_size);

/* Point in the body frame (metres, forward/right/down). */
size_t dl_mav_obstacle_3d(dl_mav_ident_t *id, uint32_t time_ms, float x, float y, float z,
                          float min_m, float max_m, uint8_t *out, size_t out_size);

/* Free height above the vehicle. */
size_t dl_mav_distance_up(dl_mav_ident_t *id, uint32_t time_ms, uint16_t min_cm, uint16_t max_cm,
                          uint16_t current_cm, uint8_t *out, size_t out_size);

/* severity: MAV_SEVERITY, 0 = emergency .. 7 = debug. Text is cut at 50 bytes. */
size_t dl_mav_statustext(dl_mav_ident_t *id, uint8_t severity, const char *text, uint8_t *out,
                         size_t out_size);

#endif /* DL_MAVLINK_H */
