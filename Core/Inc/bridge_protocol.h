#ifndef BRIDGE_PROTOCOL_H
#define BRIDGE_PROTOCOL_H
#include "autopilot.h"
#define BRIDGE_FRAME_MAX 384U
typedef struct {
    uint8_t encoded[BRIDGE_FRAME_MAX],cached[BRIDGE_FRAME_MAX];
    size_t length,cached_length;
    uint32_t last_byte_ms,session,last_seq,last_crc,errors;
    uint8_t dropping;
} BridgeProtocol;
/* COBS-delimited frames, CRC32, explicit session and monotonic request sequence.
   Returns an encoded reply length (including trailing zero), or zero. */
size_t BridgeProtocol_Feed(BridgeProtocol *p,uint8_t byte,Autopilot *a,
    const GPS_Data *gps,const OrientationData *orientation,uint32_t now,uint8_t *reply);
#endif
