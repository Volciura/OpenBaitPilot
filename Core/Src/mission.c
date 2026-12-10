#include "mission.h"
#include <math.h>
#include <string.h>
#define RAD .017453292519943295f
static void neutral(Mission *s) { s->motor=s->rudder=0; Heading_Reset(&s->controller,0); }
void Mission_Cancel(Mission *s) { uint32_t events=s->event_count; memset(s,0,sizeof(*s)); s->event_count=events; }
static void leg(Mission *s,MissionState state,NavPoint from,uint32_t now) {
    s->state=state; s->leg_start=from; s->leg_ms=now; s->arrive_timing=0;
    s->progress_seen=0; s->progress_ms=now;
    s->hopper_valid=0; s->marker_override=0; neutral(s);
}
void Mission_Stop(Mission *s,AP_Result why) {
    s->state=MISSION_STOPPED; s->reason=why; s->gps_lost=0;
    s->hopper_valid=0; s->marker_override=0; neutral(s);
}
static void return_home(Mission *s,NavPoint from,uint32_t now) {
    if(!s->home_valid) { Mission_Stop(s,AP_NO_HOME); return; }
    s->target=s->home; s->point=0; s->delivery=0; leg(s,MISSION_RETURN,from,now);
}
AP_Result Mission_Start(Mission *s,const WaypointStore *w,uint8_t p,uint8_t delivery,
    const GPS_Data *g,const OrientationData *o,const AP_Settings *c,uint8_t gps_ok,uint32_t now) {
    return Mission_StartTarget(s,Waypoints_Get(w,p),Waypoints_Get(w,0),p,delivery,g,o,c,gps_ok,now);
}
AP_Result Mission_StartTarget(Mission *s,const Waypoint *target,const Waypoint *home,
    uint8_t p,uint8_t delivery,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint32_t now) {
    if(!AP_SettingsValid(c)) return AP_BAD_SETTINGS;
    if(!gps_ok || !Nav_GpsValid(g,c,now)) return AP_NO_GPS;
    if(!Nav_OrientationValid(o,c,now)) return AP_NO_ORIENTATION;
    if(!target || !target->valid || !Nav_PointValid(target->position) || target->side>APPROACH_LEFT) return AP_NO_POINT;
    if(!home || !home->valid || !Nav_PointValid(home->position)) return AP_NO_HOME;
    NavPoint current=Nav_Position(g);
    if(Nav_Distance(current,target->position)>c->max_mission_distance_m ||
       Nav_Distance(current,home->position)>c->max_mission_distance_m ||
       Nav_Distance(target->position,home->position)>c->max_mission_distance_m) return AP_TOO_FAR;
    NavPoint approach=target->position;
    if(p && target->side!=APPROACH_STRAIGHT) {
        float bearing=Nav_Bearing(current,target->position)*RAD;
        float side=target->side==APPROACH_RIGHT?1:-1;
        approach=Nav_Project(target->position,-sinf(bearing)*side*c->approach_radius_m,
            cosf(bearing)*side*c->approach_radius_m);
        if(Nav_Distance(approach,home->position)>c->max_mission_distance_m) return AP_TOO_FAR;
    }
    /* Validate first: a rejected replacement must not destroy the old mission. */
    Mission_Cancel(s); s->session=1; s->point=p; s->delivery=delivery && p!=0;
    s->home=home->position; s->home_valid=1; s->target=target->position;
    MissionState next=p?MISSION_TRAVEL:MISSION_RETURN;
    if(p && target->side!=APPROACH_STRAIGHT) {
        /* Side relative to the inbound bearing: reach a lateral staging point,
           then make a direct final leg. Home always has a straight approach. */
        s->approach=approach;
        next=MISSION_APPROACH;
    }
    leg(s,next,current,now); return AP_OK;
}
static int arrived(Mission *s,const GPS_Data *g,const AP_Settings *c,uint32_t now) {
    if(s->distance_m>c->arrival_radius_m) { s->arrive_timing=0; return 0; }
    /* Delivery: neutral and open immediately, regardless of GPS speed/inertia.
       Intermediate scan points also need no stop-and-wait manoeuvre. */
    if((s->delivery && s->state==MISSION_TRAVEL) || s->point==255) return 1;
    /* Other arrivals require elapsed GPS measurement time, not repeated use
       of the same fix while the foreground loop advances. */
    if(!s->arrive_timing) { s->arrive_timing=1; s->arrive_ms=GPS_FixTime(g); }
    (void)now;
    return (uint32_t)(GPS_FixTime(g)-s->arrive_ms)>=c->arrival_stable_ms;
}
static void completed(Mission *s,uint8_t rc,uint32_t now) {
    neutral(s); s->phase_ms=now;
    s->state=rc?MISSION_COMPLETE:MISSION_WAIT_RC;
}
void Mission_Update(Mission *s,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint8_t rc,uint32_t now,float dt) {
    if(!s->session || s->state==MISSION_IDLE) return;
    /* Terminal Home arrival is latched before navigation/failsafe recovery.
       Only an explicit new mission (or mode cancellation) can leave it. */
    if(s->state==MISSION_HOME_REACHED) { neutral(s); return; }
    /* Only the stop caused by an outstanding GPS loss may recover to RTL.
       A later GPS outage must not clear an IMU/timeout/Home stop, or a GPS
       stop already acknowledged while RC was present. A new Go is required. */
    if(s->state==MISSION_STOPPED && !s->gps_lost) return;
    /* Observe IMU loss even while GPS is unavailable. Otherwise the GPS early
       return hides the non-recoverable fault and a later fix restarts RTL. */
    if(!Nav_OrientationValid(o,c,now)) { Mission_Stop(s,AP_NO_ORIENTATION); return; }
    if(!gps_ok || !Nav_GpsValid(g,c,now)) {
        s->arrive_timing=0; s->hopper_valid=0;
        Mission_Stop(s,AP_NO_GPS); s->gps_lost=1; return;
    }
    NavPoint here=Nav_Position(g);
    if(s->gps_lost) {
        s->gps_lost=0;
        if(!rc) return_home(s,here,now);
        else { Mission_Stop(s,AP_NO_GPS); return; } /* Require an explicit new Go. */
    }
    if(s->state==MISSION_STOPPED) return;
    if(dt<=0 || dt>.1f) { Mission_Stop(s,AP_TIMEOUT); return; }
    if(!s->home_valid || Nav_Distance(here,s->home)>c->max_mission_distance_m) {
        Mission_Stop(s,s->home_valid?AP_GEOFENCE:AP_NO_HOME); return;
    }
    s->reason=AP_OK;
    if(s->state==MISSION_COMPLETE) {
        neutral(s);
        if(!rc) { s->state=MISSION_WAIT_RC; s->phase_ms=now; }
        return;
    }
    if(s->state==MISSION_WAIT_RC) {
        neutral(s);
        if(rc) {
            if(s->delivery) return_home(s,here,now);
            else s->state=MISSION_COMPLETE;
            return;
        }
        if((uint32_t)(now-s->phase_ms)>=c->rc_wait_ms) return_home(s,here,now);
        return;
    }
    if(s->state==MISSION_DROP) {
        neutral(s); s->hopper_valid=1;
        uint32_t duration=(uint32_t)((s->drop_phase&1)?c->hopper_closed_ms:c->hopper_open_ms);
        if((uint32_t)(now-s->phase_ms)>=duration) { ++s->drop_phase; s->phase_ms=now; }
        s->hopper_us=(uint16_t)((s->drop_phase&1)?c->hopper_closed_us:c->hopper_open_us);
        if(s->drop_phase>=4) {
            s->hopper_us=(uint16_t)c->hopper_closed_us; s->state=MISSION_CONFIRM; s->phase_ms=now;
        }
        return;
    }
    if(s->state==MISSION_CONFIRM) {
        neutral(s); s->marker_override=1; s->marker_on=(now-s->phase_ms)<c->confirmation_ms*.5f;
        if((uint32_t)(now-s->phase_ms)>=c->confirmation_ms) {
            s->marker_override=0; s->hopper_valid=0;
            if(rc) return_home(s,here,now); else completed(s,0,now);
        }
        return;
    }
    NavPoint destination=s->state==MISSION_APPROACH?s->approach:s->target;
    s->distance_m=Nav_Distance(here,destination);
    if(s->state==MISSION_ANCHOR) {
        if(s->distance_m<=c->arrival_radius_m) s->anchor_moving=0;
        if(s->distance_m>=c->anchor_exit_radius_m && !s->anchor_moving) {
            s->anchor_moving=1; s->leg_ms=now; s->leg_start=here;
            s->progress_seen=0; s->progress_ms=now;
        }
        if(!s->anchor_moving) { neutral(s); return; }
    } else if(arrived(s,g,c,now)) {
        neutral(s); s->arrive_timing=0;
        if(s->state==MISSION_APPROACH) { leg(s,MISSION_TRAVEL,here,now); return; }
        s->event=s->point?1:2; ++s->event_count;
        if(s->point==0) {
            s->anchor_moving=0;
            s->state=c->home_anchor_enabled?MISSION_ANCHOR:MISSION_HOME_REACHED;
            return;
        }
        if(s->delivery) {
            s->state=MISSION_DROP; s->drop_phase=0; s->phase_ms=now;
            s->hopper_valid=1; s->hopper_us=(uint16_t)c->hopper_open_us;
        } else completed(s,rc,now);
        return;
    }
    if((uint32_t)(now-s->leg_ms)>=c->leg_timeout_ms) { Mission_Stop(s,AP_TIMEOUT); return; }
    /* Stop during arrival dwell, so arrival cannot command another burst. */
    if(s->distance_m<=c->arrival_radius_m) { neutral(s); return; }
    float track=Nav_Bearing(s->leg_start,destination);
    s->desired_deg=Nav_Guidance(s->leg_start,track,here,c,&s->cross_track_m);
    if(fabsf(s->cross_track_m)>c->mission_cross_track_m) { Mission_Stop(s,AP_CROSS_TRACK); return; }
    if(!s->progress_seen) {
        s->progress_seen=1; s->progress_distance_m=s->distance_m;
        s->progress_ms=now; s->progress_fix_sequence=GPS_FixSequence(g);
    } else if(s->progress_fix_sequence!=GPS_FixSequence(g)) {
        s->progress_fix_sequence=GPS_FixSequence(g);
        if(s->distance_m<=s->progress_distance_m-c->progress_min_m) {
            s->progress_distance_m=s->distance_m; s->progress_ms=now;
        }
    }
    if((uint32_t)(now-s->progress_ms)>=c->progress_timeout_ms) { Mission_Stop(s,AP_NO_PROGRESS); return; }
    if(s->distance_m<c->slowdown_distance_m) s->desired_deg=Nav_Bearing(here,destination);
    s->rudder=Heading_Update(&s->controller,s->desired_deg,o,c,dt);
    float requested=s->state==MISSION_ANCHOR?c->anchor_fraction:
        s->distance_m<c->slowdown_distance_m?c->approach_fraction:c->cruise_fraction;
    if(Nav_Distance(here,s->leg_start)<c->approach_radius_m) requested=fminf(requested,c->departure_fraction);
    /* Forward-only autonomous thrust; reduce thrust on large heading error. */
    float error=fabsf(Nav_Wrap180(s->desired_deg-Nav_Heading(o,c)));
    requested*=Nav_Clamp(1-error/180,.2f,1);
    s->motor+=Nav_Clamp(requested-s->motor,-c->motor_slew_per_s*dt,c->motor_slew_per_s*dt);
}
