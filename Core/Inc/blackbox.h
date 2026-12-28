#ifndef BLACKBOX_H
#define BLACKBOX_H
#include "bbx_step.h"
#include "bbx_state.h"
#include "bbx_sink.h"
#ifndef OBP_BBX_LEVEL
#define OBP_BBX_LEVEL BBX_DIAGNOSTIC
#endif

/* Static, zero initialized. The recorder observes decoded inputs and outputs.
   It never calls FatFs, touches TIM3 or mutates a live controller. */
typedef struct {
    BBXSink sink;
    uint64_t clock;
    uint32_t last_tick, previous_ms, last_batch, last_stats, max_gap;
    uint32_t steps, traces, trace_sequence, first_drop, idle_since, trip_no;
    uint32_t power_age, last_leg, previous_sequence;
    uint16_t batch_used, state_size;
    uint8_t ticking, idle, kind, candidate, pending_command, was_scan, have_step;
    uint8_t scan_start, missed_start;
    uint8_t flags[8], initial[8];
    BBXStep previous;
    uint8_t header[60+BBX_STATE_BYTES], batch[1024];
} BlackBox;

void BlackBox_Before(BlackBox *b,const Autopilot *a,const ActuatorState *out,
    const ActuatorConfig *limits,const RcState *rc,const uint16_t channels[14],uint32_t now);
void BlackBox_After(BlackBox *b,const Autopilot *a,const ActuatorState *out,
    const ActuatorConfig *limits,const RcState *rc,const uint16_t channels[14],
    const GPS_Data *gps,const OrientationData *imu,const Power_Data *power,BBXPwm applied);
void BlackBox_Pause(BlackBox *b,uint32_t now);
#endif
