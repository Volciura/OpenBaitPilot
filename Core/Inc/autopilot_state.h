#ifndef AUTOPILOT_STATE_H
#define AUTOPILOT_STATE_H
#include "gps.h"
#include "power_monitor.h"
/* Published and consumed in foreground only. Validity must be checked by consumers. */
typedef struct { GPS_Data gps; Power_Data power; } AutopilotState;
extern AutopilotState autopilot_state;
#endif
