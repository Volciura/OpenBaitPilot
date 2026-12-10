#ifndef BRIDGE_PROTOCOL_H
#define BRIDGE_PROTOCOL_H
#include "autopilot.h"
#define BRIDGE_FRAME_MAX 384U
#define BRIDGE_CLOSED_SESSIONS 8U
#define BRIDGE_COMMAND_MAX_AGE_MS 2000U
typedef struct { uint32_t session, closed_ms; } BridgeClosedSession;
typedef struct {
    uint8_t encoded[BRIDGE_FRAME_MAX],cached[BRIDGE_FRAME_MAX];
    size_t length,cached_length;
    uint32_t last_byte_ms,session,last_seq,last_crc,errors;
    uint8_t dropping;
    /* Bounded RAM replay protection. A full unexpired history refuses a new
       session; it never evicts an identifier still inside the command window. */
    BridgeClosedSession closed[BRIDGE_CLOSED_SESSIONS];
} BridgeProtocol;
/* COBS-delimited frames, CRC32, explicit session and monotonic request sequence.
   Returns an encoded reply length (including trailing zero), or zero. */
size_t BridgeProtocol_Feed(BridgeProtocol *p,uint8_t byte,Autopilot *a,
    const GPS_Data *gps,const OrientationData *orientation,uint32_t now,uint8_t *reply);
#endif
