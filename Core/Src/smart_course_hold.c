#include "smart_course_hold.h"
#include <math.h>
static void state(SmartCourseHold *s,SmartCourseHoldState next,SCH_Reason why,uint32_t now) {
    if(s->state!=next || s->reason!=why) s->transition_ms=now;
    s->state=next; s->reason=why;
}
static void reset(SmartCourseHold *s,SmartCourseHoldState next,SCH_Reason why,uint32_t now,float steer) {
    state(s,next,why,now); s->active=0; s->stable=0; s->distance_m=0; s->rudder=steer;
    Heading_Reset(&s->controller,steer);
}
static int cog_ok(const GPS_Data *g) { return g->course_valid && isfinite(g->course_deg) && g->course_deg>=0 && g->course_deg<360; }
void SCH_Update(SmartCourseHold *s,const AP_Settings *c,const GPS_Data *g,
    const OrientationData *o,uint8_t manual,uint8_t rc_ok,uint8_t gps_ok,
    uint8_t forward,float steer,uint32_t now,float dt) {
    s->active=0; s->rudder=steer;
    if(!manual || !c->sch_enabled) { s->initial_capture_completed=0; s->reacquiring=0; reset(s,SCH_DISABLED,SCH_REASON_MODE,now,steer); return; }
    if(!rc_ok) { s->initial_capture_completed=0; s->reacquiring=0; reset(s,SCH_SUSPENDED,SCH_REASON_RC,now,steer); return; }
    if(!forward) { s->initial_capture_completed=0; s->reacquiring=0; reset(s,SCH_WAIT_MOVEMENT,SCH_REASON_STOP,now,steer); return; }
    /* A quality loss during a manual turn also ends the prior capture. */
    if(!gps_ok || !Nav_GpsValid(g,c,now) || g->speed_mps<c->min_gps_speed_mps ||
       !cog_ok(g) || !Nav_OrientationValid(o,c,now)) {
        s->initial_capture_completed=0; s->reacquiring=0;
    }
    if(fabsf(steer)>c->steering_deadband) {
        s->reacquiring=s->initial_capture_completed; reset(s,SCH_MANUAL_OVERRIDE,SCH_REASON_STEER,now,steer); return;
    }
    if(s->state==SCH_MANUAL_OVERRIDE) { s->released_ms=now; state(s,SCH_REACQUIRE,SCH_REASON_STEER,now); }
    if(!gps_ok || !Nav_GpsValid(g,c,now) || g->speed_mps<c->min_gps_speed_mps || !cog_ok(g)) {
        s->initial_capture_completed=0; s->reacquiring=0;
        reset(s,SCH_SUSPENDED,SCH_REASON_GPS,now,steer); return;
    }
    if(!Nav_OrientationValid(o,c,now)) { s->initial_capture_completed=0; s->reacquiring=0; reset(s,SCH_SUSPENDED,SCH_REASON_IMU,now,steer); return; }
    if(dt<=0 || dt>.1f) { s->initial_capture_completed=0; s->reacquiring=0; reset(s,SCH_SUSPENDED,SCH_REASON_LOOP,now,steer); return; }
    if(s->state!=SCH_TRACK_HOLD) {
        if(fabsf(o->yaw_rate_dps)>c->capture_yaw_dps) { reset(s,SCH_WAIT_MOVEMENT,SCH_REASON_UNSTABLE,now,steer); return; }
        if(!s->stable) {
            s->stable=1; s->stable_since=GPS_FixTime(g); s->start=s->previous=Nav_Position(g);
            s->fix_ms=GPS_FixTime(g); s->fix_sequence=GPS_FixSequence(g); s->distance_m=0; s->initial_cog=g->course_deg;
            state(s,s->reacquiring?SCH_REACQUIRE:SCH_ACQUIRING,SCH_REASON_NONE,now);
        }
        if(fabsf(Nav_Wrap180(g->course_deg-s->initial_cog))>c->capture_cog_spread_deg) {
            reset(s,SCH_WAIT_MOVEMENT,SCH_REASON_UNSTABLE,now,steer); return;
        }
        if(s->fix_sequence!=GPS_FixSequence(g)) {
            s->distance_m+=Nav_Distance(s->previous,Nav_Position(g));
            s->previous=Nav_Position(g); s->fix_ms=GPS_FixTime(g); s->fix_sequence=GPS_FixSequence(g);
        }
        float displacement=Nav_Distance(s->start,Nav_Position(g));
        if((uint32_t)(GPS_FixTime(g)-s->stable_since)<c->stable_ms) return;
        if(s->reacquiring) {
            uint32_t released_age=GPS_FixTime(g)-s->released_ms;
            if(released_age>INT32_MAX || released_age<c->reacquire_ms) return;
            /* Fresh stable COG is required; do not reuse the old line. */
            s->track_deg=g->course_deg;
        } else {
            if(s->distance_m<c->capture_distance_m || displacement<c->capture_distance_m) return;
            s->track_deg=Nav_Bearing(s->start,Nav_Position(g));
            if(fabsf(Nav_Wrap180(s->track_deg-g->course_deg))>c->capture_cog_spread_deg) {
                reset(s,SCH_WAIT_MOVEMENT,SCH_REASON_UNSTABLE,now,steer); return;
            }
        }
        s->line_origin=Nav_Position(g); s->reacquiring=0; s->initial_capture_completed=1;
        Heading_Reset(&s->controller,steer); state(s,SCH_TRACK_HOLD,SCH_REASON_CAPTURE,now);
    }
    s->target_deg=Nav_Guidance(s->line_origin,s->track_deg,Nav_Position(g),c,&s->cross_track_m);
    if(fabsf(s->cross_track_m)>c->max_cross_track_m) {
        reset(s,SCH_SUSPENDED,SCH_REASON_CROSS_TRACK,now,steer); return;
    }
    s->rudder=Heading_Update(&s->controller,s->target_deg,o,c,dt); s->active=1;
}
