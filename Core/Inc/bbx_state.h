#ifndef BBX_STATE_H
#define BBX_STATE_H
#include "autopilot.h"

#define BBX_STATE_MAX 6144U
#define BBX_STATE_VERSION 1U
#define BBX_STATE_BYTES 4537U

/* Capture immediately before Autopilot_Update. Settings come first in
   ap_parameters order (binary32 LE), then the codec version (uint16 LE).
   The enclosing black box record supplies length and CRC. RcState, channels,
   GPS, orientation, rc_ok and now are per-update inputs, outside this image.
   The diagnostic rings and storage callbacks are deliberately not restored.
   Use separate buffers. Zero means failure. Decode into a replay instance
   only, and discard all destinations on failure. No I/O or heap allocation. */
size_t BBX_EncodeState(uint8_t *data,size_t capacity,const Autopilot *a,
                       const ActuatorState *out,const ActuatorConfig *limits);
int BBX_DecodeState(const uint8_t *data,size_t size,Autopilot *a,
                    ActuatorState *out,ActuatorConfig *limits);
#endif
