#ifndef BRIDGE_MAVLINK_H
#define BRIDGE_MAVLINK_H
#include "gps.h"
#include <stddef.h>
/* Navigation publication switch, enabled at boot. TUNNEL always stays active. */
extern volatile uint8_t bridge_mavlink_enabled;
extern uint32_t bridge_mavlink_frames;
void BridgeMavlink_Process(const GPS_Data *gps, uint32_t now);
size_t BridgeMavlink_Feed(uint8_t byte,uint32_t now,const uint8_t **message);
int BridgeMavlink_Reply(const uint8_t *message,size_t length);
#endif
