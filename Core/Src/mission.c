#include "mission.h"
#include <math.h>
#include <string.h>
#define RAD .017453292519943295f
static void neutral(Mission *s) {
    s->motor=s->rudder=0;
    Heading_Reset(&s->controller,0);
    s->alos=(ALOSState){0};
}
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
    s->curved=0;
    s->target=s->home; s->point=0; s->delivery=0; leg(s,MISSION_RETURN,from,now);
}
ManeuverLoad Mission_Load(const Mission *s) {
    if(s->unloaded) return MANEUVER_EMPTY;
    return s->delivery?MANEUVER_LOADED:MANEUVER_UNKNOWN;
}
static float turn_radius(const ManeuverModel *model,float speed,int turn,float minimum) {
    /* Typical working helm, not full lock. Only interpolate within a
       populated speed/helm bin. Observations can only enlarge the radius. */
    ManeuverEstimate e=Maneuver_Estimate(model,speed,turn*.25f,MANEUVER_LOADED);
    if(!e.trusted) return minimum;
    return fmaxf(minimum,e.radius_m+2*e.sigma_m+speed*e.delay_s);
}
static int refine_radius(Mission *s,const GPS_Data *g,const AP_Settings *c,const ManeuverModel *model) {
    /* The boat normally starts stationary. Re-evaluate once underway, well
       before the tangent, never jump between paths in the middle of a turn. */
    if(!model || !s->delivery || s->radius_checked || s->curve.arc ||
        g->speed_mps<c->min_gps_speed_mps) return 1;
    NavPoint here=Nav_Position(g);
    if(Nav_Distance(here,s->leg_start)<s->curve.radius_m) return 1;
    s->radius_checked=1;
    float radius=turn_radius(model,g->speed_mps,s->curve.turn,s->curve.radius_m);
    if(radius<=s->curve.radius_m) return 1;
    AP_ApproachPlan replacement;
    if(!Approach_Plan(&replacement,s->leg_start,s->target,
            s->curve.turn<0?APPROACH_RIGHT:APPROACH_LEFT,radius,s->curve.margin_m) ||
       !Approach_Inside(&replacement,s->home,c->max_mission_distance_m) ||
       Nav_Distance(here,s->target)<3*radius) return 0;
    s->curve=replacement;
    s->approach=replacement.tangent;
    s->alos=(ALOSState){0};
    s->progress_seen=0;
    return 1;
}
AP_Result Mission_Start(Mission *s,const WaypointStore *w,uint8_t p,uint8_t delivery,
    const GPS_Data *g,const OrientationData *o,const AP_Settings *c,uint8_t gps_ok,uint32_t now) {
    return Mission_StartTarget(s,Waypoints_Get(w,p),Waypoints_Get(w,0),p,delivery,g,o,c,gps_ok,now);
}
AP_Result Mission_StartTarget(Mission *s,const Waypoint *target,const Waypoint *home,
    uint8_t p,uint8_t delivery,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint32_t now) {
    return Mission_StartGuided(s,target,home,p,delivery,g,o,c,gps_ok,now,NULL,NULL);
}
AP_Result Mission_StartGuided(Mission *s,const Waypoint *target,const Waypoint *home,
    uint8_t p,uint8_t delivery,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint32_t now,
    const NavigationOptions *options,const ManeuverModel *model) {
    if(!AP_SettingsValid(c)) return AP_BAD_SETTINGS;
    if(!gps_ok || !Nav_GpsValid(g,c,now)) return AP_NO_GPS;
    if(!Nav_OrientationValid(o,c,now)) return AP_NO_ORIENTATION;
    if(!target || !target->valid || !Nav_PointValid(target->position) || target->side>APPROACH_LEFT) return AP_NO_POINT;
    if(!home || !home->valid || !Nav_PointValid(home->position)) return AP_NO_HOME;
    NavPoint current=Nav_Position(g);
    if(Nav_Distance(current,target->position)>c->max_mission_distance_m ||
       Nav_Distance(current,home->position)>c->max_mission_distance_m ||
       Nav_Distance(target->position,home->position)>c->max_mission_distance_m) return AP_TOO_FAR;
    /* Save can precede GPS acquisition or a change of lake. Check the
       angler against this mission's Home before using a local planar model. */
    if(delivery && p && options && (options->flags&AP_NAV_LINE_GUARD) &&
       (!options->angler_known || !Nav_PointValid(options->angler) ||
        Nav_Distance(home->position,options->angler)>c->max_mission_distance_m))
        return AP_LINE_UNKNOWN;
    NavPoint approach=target->position;
    AP_ApproachPlan curve;
    int curved=options && (options->flags&AP_NAV_APPROACH) && p && p<AP_POINTS &&
        target->side!=APPROACH_STRAIGHT;
    if(curved) {
        /* RIGHT specifies the side of the inbound path, so the turn from
           that side towards the target is left. Never mirror a failed plan. */
        float radius=c->approach_radius_m;
        if(model && delivery)
            radius=turn_radius(model,g->speed_mps,target->side==APPROACH_RIGHT?-1:1,radius);
        if(!Approach_Plan(&curve,current,target->position,(ApproachSide)target->side,
                          radius,options->margin_m)) return AP_APPROACH_UNSAFE;
        if(!Approach_Inside(&curve,home->position,c->max_mission_distance_m)) return AP_TOO_FAR;
        approach=curve.tangent;
    } else if(p && target->side!=APPROACH_STRAIGHT) {
        float bearing=Nav_Bearing(current,target->position)*RAD;
        float side=target->side==APPROACH_RIGHT?1:-1;
        approach=Nav_Project(target->position,-sinf(bearing)*side*c->approach_radius_m,
            cosf(bearing)*side*c->approach_radius_m);
        if(Nav_Distance(approach,home->position)>c->max_mission_distance_m) return AP_TOO_FAR;
    }
    /* Validate first: a rejected replacement must not destroy the old mission. */
    Mission_Cancel(s); s->session=1; s->point=p; s->delivery=delivery && p!=0;
    s->home=home->position; s->home_valid=1; s->target=target->position;
    s->nav_flags=options?options->flags:0;
    if(curved) { s->curve=curve; s->curved=1; }
    MissionState next=p?MISSION_TRAVEL:MISSION_RETURN;
    if(p && target->side!=APPROACH_STRAIGHT) {
        /* The legacy plan stops at a lateral point. A curve passes its
           tangent continuously. Home always has a straight approach. */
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
    Mission_UpdateGuided(s,g,o,c,gps_ok,rc,now,dt,NULL);
}
void Mission_UpdateGuided(Mission *s,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint8_t rc,uint32_t now,float dt,
    const ManeuverModel *model) {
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
    if(!isfinite(dt) || dt<=0 || dt>.1f) { Mission_Stop(s,AP_TIMEOUT); return; }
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
            s->unloaded=1; /* Two commanded cycles, no physical fill sensor. */
            if(rc) return_home(s,here,now); else completed(s,0,now);
        }
        return;
    }
    NavPoint destination=s->state==MISSION_APPROACH && !s->curved?s->approach:s->target;
    s->distance_m=Nav_Distance(here,destination);
    float remaining=s->distance_m;
    int geometry_ok=1;
    if(s->curved) {
        if(!refine_radius(s,g,c,model)) { Mission_Stop(s,AP_APPROACH_UNSAFE); return; }
        uint32_t sequence=GPS_FixSequence(g);
        int fresh=!s->curve_fix_seen || s->curve_fix!=sequence;
        s->curve_fix_seen=1;
        s->curve_fix=sequence;
        if(fresh) s->curve_wait_fix=0;
        if(s->curve_wait_fix) {
            if((uint32_t)(now-s->leg_ms)>=c->leg_timeout_ms) Mission_Stop(s,AP_TIMEOUT);
            else neutral(s);
            return;
        }
        float gate=s->delivery?fminf(c->arrival_radius_m,1.5f):c->arrival_radius_m;
        uint8_t observed=s->curve.observed;
        AP_ApproachStatus status=Approach_Update(&s->curve,here,Nav_Heading(o,c),
            gate,&s->desired_deg,&s->cross_track_m,&remaining);
        /* A new IMU sample alone is not another observation of the arc. */
        if(!fresh) s->curve.observed=observed;
        if(status==APPROACH_UNSAFE || (status==APPROACH_FOLLOW && remaining<=0)) {
            Mission_Stop(s,AP_APPROACH_UNSAFE);
            return;
        }
        float correction=Nav_Wrap180(s->desired_deg-s->curve.track_deg);
        s->desired_deg=Nav_Wrap360(s->curve.track_deg+
            Nav_Clamp(correction,-c->max_track_correction_deg,c->max_track_correction_deg));
        if(s->curve.arc) s->state=MISSION_TRAVEL;
        /* Turning the hull after an old fix entered the circle cannot by
           itself prove a valid drop. Don't push ahead awaiting the next fix. */
        if(status==APPROACH_READY && s->delivery && !fresh) {
            s->curve_wait_fix=1;
            neutral(s);
            return;
        }
        geometry_ok=status==APPROACH_READY;
        if(!geometry_ok) s->arrive_timing=0;
    }
    if(s->state==MISSION_ANCHOR) {
        if(s->distance_m<=c->arrival_radius_m) s->anchor_moving=0;
        if(s->distance_m>=c->anchor_exit_radius_m && !s->anchor_moving) {
            s->anchor_moving=1; s->leg_ms=now; s->leg_start=here;
            s->progress_seen=0; s->progress_ms=now;
        }
        if(!s->anchor_moving) { neutral(s); return; }
    } else if(geometry_ok && arrived(s,g,c,now)) {
        neutral(s); s->arrive_timing=0;
        if(s->state==MISSION_APPROACH) { leg(s,MISSION_TRAVEL,here,now); return; }
        s->event=s->point?1:2; ++s->event_count;
        if(s->point==0) {
            s->anchor_moving=0;
            s->state=c->home_anchor_enabled?MISSION_ANCHOR:MISSION_HOME_REACHED;
            return;
        }
        if(s->delivery) {
            s->drop_position=here;
            s->state=MISSION_DROP; s->drop_phase=0; s->phase_ms=now;
            s->hopper_valid=1; s->hopper_us=(uint16_t)c->hopper_open_us;
        } else completed(s,rc,now);
        return;
    }
    if((uint32_t)(now-s->leg_ms)>=c->leg_timeout_ms) { Mission_Stop(s,AP_TIMEOUT); return; }
    /* Stop during arrival dwell, so arrival cannot command another burst. */
    if(geometry_ok && s->distance_m<=c->arrival_radius_m) { neutral(s); return; }
    if(!s->curved || !s->curve.arc) {
        NavPoint end=s->curved?s->curve.tangent:destination;
        float track=Nav_Bearing(s->leg_start,end);
        if((s->nav_flags&AP_NAV_ALOS) && s->state!=MISSION_ANCHOR)
            s->desired_deg=ALOS_Guidance(&s->alos,s->leg_start,track,g,c,now,&s->cross_track_m);
        else if(!s->curved)
            s->desired_deg=Nav_Guidance(s->leg_start,track,here,c,&s->cross_track_m);
    } else s->alos=(ALOSState){0};
    if(fabsf(s->cross_track_m)>c->mission_cross_track_m) { Mission_Stop(s,AP_CROSS_TRACK); return; }
    if(!s->progress_seen) {
        s->progress_seen=1; s->progress_distance_m=remaining;
        s->progress_ms=now; s->progress_fix_sequence=GPS_FixSequence(g);
    } else if(s->progress_fix_sequence!=GPS_FixSequence(g)) {
        s->progress_fix_sequence=GPS_FixSequence(g);
        if(remaining<=s->progress_distance_m-c->progress_min_m) {
            s->progress_distance_m=remaining; s->progress_ms=now;
        }
    }
    if((uint32_t)(now-s->progress_ms)>=c->progress_timeout_ms) { Mission_Stop(s,AP_NO_PROGRESS); return; }
    if(!s->curved && s->distance_m<c->slowdown_distance_m) s->desired_deg=Nav_Bearing(here,destination);
    s->rudder=Maneuver_Heading(&s->controller,s->desired_deg,o,c,dt,
        (s->nav_flags&AP_NAV_ADAPTIVE) && rc?model:NULL,g->speed_mps,Mission_Load(s));
    float requested=s->state==MISSION_ANCHOR?c->anchor_fraction:
        (s->distance_m<c->slowdown_distance_m || (s->curved && s->curve.arc))?
            c->approach_fraction:c->cruise_fraction;
    if(Nav_Distance(here,s->leg_start)<c->approach_radius_m) requested=fminf(requested,c->departure_fraction);
    /* Forward-only autonomous thrust; reduce thrust on large heading error. */
    float error=fabsf(Nav_Wrap180(s->desired_deg-Nav_Heading(o,c)));
    requested*=Nav_Clamp(1-error/180,.2f,1);
    s->motor+=Nav_Clamp(requested-s->motor,-c->motor_slew_per_s*dt,c->motor_slew_per_s*dt);
}
