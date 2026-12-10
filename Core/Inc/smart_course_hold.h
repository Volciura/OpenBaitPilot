#ifndef SMART_COURSE_HOLD_H
#define SMART_COURSE_HOLD_H
#include "navigation.h"
typedef enum { SCH_DISABLED, SCH_WAIT_MOVEMENT, SCH_ACQUIRING, SCH_TRACK_HOLD,
    SCH_MANUAL_OVERRIDE, SCH_REACQUIRE, SCH_SUSPENDED } SmartCourseHoldState;
typedef enum { SCH_REASON_NONE, SCH_REASON_MODE, SCH_REASON_RC, SCH_REASON_STOP,
    SCH_REASON_GPS, SCH_REASON_IMU, SCH_REASON_STEER, SCH_REASON_UNSTABLE,
    SCH_REASON_CAPTURE, SCH_REASON_CROSS_TRACK, SCH_REASON_LOOP } SCH_Reason;
typedef struct {
    SmartCourseHoldState state;
    SCH_Reason reason;
    uint32_t transition_ms, stable_since, released_ms, fix_ms, fix_sequence;
    uint8_t stable, reacquiring, active, initial_capture_completed;
    NavPoint start, previous, line_origin;
    float distance_m, initial_cog, track_deg, target_deg, cross_track_m, rudder;
    HeadingController controller;
} SmartCourseHold;
void SCH_Update(SmartCourseHold *s,const AP_Settings *c,const GPS_Data *g,
    const OrientationData *o,uint8_t manual,uint8_t rc_ok,uint8_t gps_ok,
    uint8_t forward,float steering,uint32_t now,float dt);
#endif
