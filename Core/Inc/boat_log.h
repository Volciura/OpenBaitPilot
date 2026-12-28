#ifndef BOAT_LOG_H
#define BOAT_LOG_H
#include "autopilot.h"

#define BOAT_LOG_TRACE_SIZE 60U
#define BOAT_LOG_SIZE 100U

/* GET_TRACE body after the AP_Result. The record can be historical. */
void BoatLog_PackTrace(uint8_t out[BOAT_LOG_TRACE_SIZE],const AP_Trace *trace,
    const AP_TraceRecord *r);

/* Foreground only. Call immediately after each Autopilot_Update with the same
   inputs and tick. Start last_sequence at zero. Returns 1 once per new trace
   record and 0 without modifying out otherwise. The live fields cannot be
   reconstructed retrospectively from the trace ring. Copy the resulting
   packet to any asynchronous sinks before reusing the buffer. */
int BoatLog_PackNext(uint8_t out[BOAT_LOG_SIZE],uint32_t *last_sequence,
    const Autopilot *a,const GPS_Data *g,const OrientationData *o,
    const Power_Data *power,uint32_t now);
#endif
