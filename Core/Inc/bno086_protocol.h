#ifndef BNO086_PROTOCOL_H
#define BNO086_PROTOCOL_H
#include "navigation.h"
#include <stddef.h>
/* Supported mounting: sensor X forward, Y port, Z up. Magnetic ENU quaternion
   is converted to boat heading clockwise from north. Declination/offset belong
   to Nav_Heading, not this provider. Only calibrated Rotation Vector + gyro. */
#define BNO086_REPORT_MAX_AGE_MS 100U
typedef struct {
    OrientationData orientation;
    float roll_rad, pitch_rad, gyro_y, gyro_z, accuracy_deg;
    uint32_t rotation_ms, gyro_ms, packets, errors, resets;
    uint8_t rotation_seen, gyro_seen, rotation_seq, gyro_seq;
    uint8_t channel_seq, channel_seen;
} BNO086_Protocol;
void BNO086_Reset(BNO086_Protocol *s);
/* Complete SHTP packet (including 4-byte header), timestamp at header read.
   Returns 1 on accepted reports, 0 on other traffic, -1 malformed, 2 reset. */
int BNO086_Packet(BNO086_Protocol *s,const uint8_t *packet,size_t n,uint32_t received_ms);
OrientationData BNO086_Orientation(BNO086_Protocol *s,uint32_t now);
size_t BNO086_SetFeature(uint8_t out[21],uint8_t sequence,uint8_t report);
#endif
