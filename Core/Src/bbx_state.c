#include "bbx_state.h"
#include <float.h>
#include <string.h>

_Static_assert(sizeof(float)==4 && FLT_RADIX==2 && FLT_MANT_DIG==24 && FLT_MAX_EXP==128,
               "Black Box requires binary32");
_Static_assert(AP_PARAMETER_COUNT==65 && AP_LAKES==10 && AP_POINTS==10 &&
               SCAN_MAX_POINTS==128 && AP_LINE_CAPACITY==48, "Review BBX state version");
_Static_assert(BBX_STATE_BYTES<=BBX_STATE_MAX,"Black Box state exceeds the reserved buffer");

/* One schema serves both directions. All array bounds come from the firmware,
   never from untrusted counts. No structure layout or enum width on the wire. */
typedef struct {
    uint8_t *write;
    const uint8_t *read;
    size_t pos, size;
    int bad;
} Cursor;

static void put(Cursor *c,uint32_t v,unsigned n) {
    if(n>c->size-c->pos) { c->bad=1; return; }
    for(unsigned i=0;i<n;++i) c->write[c->pos++]=(uint8_t)(v>>(i*8));
}
static uint32_t get(Cursor *c,unsigned n,uint32_t max) {
    if(n>c->size-c->pos) { c->bad=1; return 0; }
    uint32_t v=0;
    for(unsigned i=0;i<n;++i) v|=(uint32_t)c->read[c->pos++]<<(i*8);
    if(v>max) { c->bad=1; return 0; }
    return v;
}
static void put_float(Cursor *c,float v) {
    uint32_t bits;
    memcpy(&bits,&v,4);
    put(c,bits,4);
}
static float get_float(Cursor *c,float low,float high) {
    uint32_t bits=get(c,4,UINT32_MAX);
    float v;
    memcpy(&v,&bits,4);
    if(!(v>=low && v<=high)) { c->bad=1; return 0; }
    return v;
}
static int32_t get_coord(Cursor *c) {
    uint32_t v=get(c,4,UINT32_MAX);
    return v<=INT32_MAX?(int32_t)v:-1-(int32_t)(UINT32_MAX-v);
}
static int8_t get_sign(Cursor *c) {
    unsigned v=get(c,1,255);
    if(v==255) return -1;
    if(v>1) { c->bad=1; return 0; }
    return (int8_t)v;
}

#define CODEC(fn,type) static void fn(Cursor *c,const type *src,type *dst)
#define PART(fn,x) fn(c,src?&src->x:NULL,dst?&dst->x:NULL)
#define CHECK(test) do { if(dst && !(test)) c->bad=1; } while(0)
#define UINT_FIELD(x,n,max) do { if(src) put(c,src->x,n); else dst->x=get(c,n,max); } while(0)
#define BYTE(x,max) UINT_FIELD(x,1,max)
#define BOOL(x) BYTE(x,1)
#define WORD(x,max) UINT_FIELD(x,2,max)
#define U32(x) UINT_FIELD(x,4,UINT32_MAX)
#define SIGN(x) do { if(src) put(c,(uint8_t)src->x,1); else dst->x=get_sign(c); } while(0)
#define FLOAT(x,lo,hi) do { if(src) put_float(c,src->x); else dst->x=get_float(c,lo,hi); } while(0)
#define DEG(x) do { FLOAT(x,0,360); CHECK(dst->x<360); } while(0)
#define POINT(x) PART(point,x)
#define DIST(x) FLOAT(x,0,30000000)
#define CROSS(x) FLOAT(x,-30000000,30000000)
#define FRACTION(x) FLOAT(x,-1,1)
#define TARGET(x) do { BYTE(x,255); CHECK(dst->x<AP_POINTS || dst->x==255); } while(0)

CODEC(point,NavPoint) {
    if(src) {
        put(c,(uint32_t)src->lat_e7,4);
        put(c,(uint32_t)src->lon_e7,4);
    } else {
        dst->lat_e7=get_coord(c);
        dst->lon_e7=get_coord(c);
        CHECK(Nav_PointValid(*dst));
    }
}

CODEC(lake,Lake) {
    BOOL(used);
    for(unsigned i=0;i<AP_POINTS;++i) {
        POINT(points[i].position);
        BOOL(points[i].valid);
        BYTE(points[i].side,APPROACH_LEFT);
        CHECK(!dst->points[i].valid || (dst->used && (i || !dst->points[i].side)));
    }
}

CODEC(points,WaypointStore) {
    BYTE(active,AP_LAKES-1);
    BOOL(selected); BOOL(dirty); BOOL(candidate);
    BYTE(settings_repaired,AP_SETTINGS_REPAIRED_HOPPER|AP_SETTINGS_REPAIRED_FAILSAFE);
    U32(revision);
    for(unsigned i=0;i<AP_LAKES;++i) PART(lake,lakes[i]);
    PART(lake,draft);
    CHECK(!dst->candidate || dst->selected);
    CHECK(!dst->draft.used || (dst->candidate && !dst->draft.points[0].valid));
}

CODEC(controller,HeadingController) {
    FRACTION(integral); FRACTION(output); DEG(target);
    FLOAT(gain_trim,-.101f,.051f); BOOL(initialized);
}

CODEC(hold,SmartCourseHold) {
    BYTE(state,SCH_SUSPENDED); BYTE(reason,SCH_REASON_LOOP);
    U32(transition_ms); U32(stable_since); U32(released_ms); U32(fix_ms); U32(fix_sequence);
    BOOL(stable); BOOL(reacquiring); BOOL(active); BOOL(initial_capture_completed);
    POINT(start); POINT(previous); POINT(line_origin);
    DIST(distance_m); DEG(initial_cog); DEG(track_deg); DEG(target_deg);
    CROSS(cross_track_m); FRACTION(rudder); PART(controller,controller);
}

CODEC(curve,AP_ApproachPlan) {
    POINT(start); POINT(goal); POINT(tangent); POINT(center);
    FLOAT(radius_m,0,5000); FLOAT(margin_m,0,10); DIST(length_m);
    FLOAT(sweep_deg,0,165); DEG(final_deg); DEG(track_deg); DEG(entry_deg);
    FLOAT(progress_deg,0,180); SIGN(turn); BOOL(arc); BOOL(observed);
}

CODEC(mission,Mission) {
    BYTE(state,MISSION_HOME_REACHED); BYTE(reason,AP_LINE_UNKNOWN);
    POINT(target); POINT(home); POINT(approach); POINT(leg_start);
    BOOL(home_valid); TARGET(point); BOOL(delivery); BOOL(session);
    BOOL(gps_lost); BOOL(arrive_timing); BYTE(drop_phase,4);
    BOOL(hopper_valid); BOOL(marker_override); BOOL(marker_on); BOOL(anchor_moving);
    WORD(hopper_us,2000); CHECK(!dst->hopper_valid || dst->hopper_us>=1000);
    U32(phase_ms); U32(leg_ms); U32(arrive_ms); U32(event_count); BYTE(event,2);
    FLOAT(motor,0,1); FRACTION(rudder); DIST(distance_m); CROSS(cross_track_m); DEG(desired_deg);
    U32(progress_ms); U32(progress_fix_sequence); DIST(progress_distance_m); BOOL(progress_seen);
    PART(controller,controller); PART(curve,curve);
    POINT(alos.origin); U32(alos.fix_ms); U32(alos.sequence); DEG(alos.track_deg);
    FLOAT(alos.beta_rad,-.262f,.262f); BOOL(alos.active);
    U32(curve_fix); BOOL(curved); BYTE(nav_flags,15); BOOL(unloaded);
    BOOL(curve_fix_seen); BOOL(radius_checked); BOOL(curve_wait_fix); POINT(drop_position);
    CHECK(!dst->curved || (dst->curve.turn && dst->curve.radius_m>dst->curve.margin_m &&
                           dst->curve.sweep_deg>0));
}

CODEC(scan_plan,ScanPlan) {
    WORD(count,SCAN_MAX_POINTS); WORD(index,SCAN_MAX_POINTS); BOOL(active);
    /* Completion increments index to count before clearing active. */
    CHECK(!(dst->count&1) && dst->index<=dst->count && (!dst->active || dst->index<dst->count));
    for(unsigned i=0;i<SCAN_MAX_POINTS;++i) POINT(route[i]);
}

CODEC(survey,SmartScan) {
    DIST(length_m); DIST(survey_seconds); DIST(min_step_m); DIST(max_step_m);
    DIST(coverage_shortfall_m);
    for(unsigned i=0;i<SCAN_MAX_POINTS/2;++i) WORD(speed_cm_s[i],1500);
    BOOL(adaptive); BOOL(controlling); WORD(leg,SCAN_MAX_POINTS-1);
    U32(fix_sequence); U32(fix_ms); FLOAT(fraction,0,1); FLOAT(last_error,-2,1);
    CHECK(!dst->controlling || (dst->adaptive && (dst->leg&1)));
}

CODEC(bin,ManeuverBin) {
    FLOAT(radius_m,0,60); FLOAT(radius_m2,0,1000000);
    DIST(width_m); DIST(coast_m); FLOAT(delay_s,0,31); FLOAT(settle_s,0,31);
    FLOAT(speed_mps,0,5); FLOAT(rudder,0,1); FLOAT(angle_deg,0,210);
    FLOAT(response_dps,0,2000);
    WORD(count,256); WORD(coast_count,256);
    CHECK(dst->coast_count<=dst->count);
}

CODEC(turn,ManeuverTurn) {
    POINT(origin); POINT(last);
    U32(start_ms); U32(last_ms); U32(fix_ms); U32(sequence);
    U32(released_ms); U32(settled_ms); U32(coast_ms);
    DEG(start_deg); DEG(last_deg);
    FLOAT(angle_deg,-540000,540000); FLOAT(gyro_deg,-11000,11000);
    FLOAT(rudder_seconds,0,31); FLOAT(drive_s,0,31);
    DIST(travel_m); DIST(width_m); DIST(coast_m); FLOAT(delay_s,0,31);
    FLOAT(speed_mps,0,16); FLOAT(turn_deg,-540000,540000);
    SIGN(sign); BYTE(load,MANEUVER_EMPTY); BYTE(fixes,255);
    BOOL(turning); BOOL(released); BOOL(settling); BOOL(coasting);
    CHECK(!dst->sign || dst->load!=MANEUVER_UNKNOWN);
}

CODEC(maneuvers,ManeuverModel) {
    for(unsigned p=0;p<2;++p) for(unsigned t=0;t<2;++t)
        for(unsigned s=0;s<2;++s) for(unsigned r=0;r<2;++r)
            PART(bin,bins[p][t][s][r]);
    PART(turn,turn);
    U32(accepted); U32(rejected); BOOL(armed);
}

CODEC(line,AP_LineGuard) {
    BYTE(count,AP_LINE_CAPACITY); BOOL(recording); BOOL(active); BOOL(angler_known); BOOL(uncertain);
    POINT(origin); POINT(angler); POINT(drop); U32(sequence); FLOAT(margin_m,0,10);
    for(unsigned i=0;i<AP_LINE_CAPACITY;++i) {
        CROSS(track[i].point.north); CROSS(track[i].point.east); DIST(track[i].error_m);
    }
    CHECK(!(dst->recording && dst->active));
    CHECK(!(dst->recording || dst->active) || dst->count || dst->uncertain);
}

CODEC(power_alarm,PowerAlarm) {
    U32(since_ms); BOOL(timing); BOOL(active);
}

CODEC(power,PowerSafety) {
    PART(power_alarm,low); PART(power_alarm,critical); PART(power_alarm,current);
    FLOAT(sample.voltage_v,0,1000); FLOAT(sample.current_a,0,1000);
    FLOAT(sample.power_w,0,1000000); FLOAT(sample.consumed_mah,0,1e9f);
    BOOL(sample.valid); U32(sample_ms); BOOL(seen); BYTE(flags,15);
}

CODEC(command,AP_CommandStatus) {
    U32(command_sequence); U32(command_ms); BYTE(command_result,AP_LINE_UNKNOWN);
    BYTE(selected_point,AP_POINTS-1); TARGET(target_point);
    BOOL(target_active); BYTE(trip_type,AP_TRIP_ANCHOR);
    BYTE(command_type,4); BYTE(command_point,AP_POINTS-1);
}

CODEC(state,Autopilot) {
    for(unsigned i=0;i<AP_PARAMETER_COUNT;++i) {
        const AP_Parameter *p=&ap_parameters[i];
        float v;
        if(src) {
            memcpy(&v,(const char *)&src->settings+p->offset,4);
            put_float(c,v);
        } else {
            v=get_float(c,p->min,p->max);
            memcpy((char *)&dst->settings+p->offset,&v,4);
        }
    }
    if(src) put(c,BBX_STATE_VERSION,2);
    else if(get(c,2,UINT16_MAX)!=BBX_STATE_VERSION || !AP_SettingsValid(&dst->settings)) {
        c->bad=1;
        return;
    }
    PART(points,waypoints); PART(hold,course_hold); PART(mission,mission);
    PART(scan_plan,scan); PART(survey,smart_scan);
    CHECK(!dst->scan.active || (dst->mission.session && dst->mission.point==255));
    CHECK(!dst->smart_scan.adaptive || dst->smart_scan.leg<dst->scan.count);
    if(dst && dst->smart_scan.adaptive)
        for(unsigned i=0;i<SCAN_MAX_POINTS/2;++i)
            CHECK(2*i>=dst->scan.count || dst->smart_scan.speed_cm_s[i]>=10);
    BYTE(navigation.flags,15); BOOL(navigation.angler_known); POINT(navigation.angler);
    FLOAT(navigation.margin_m,.25f,10);
    CHECK(!(dst->navigation.flags&AP_NAV_LINE_GUARD) || dst->navigation.angler_known);
    CHECK(!(dst->navigation.flags&AP_NAV_APPROACH) ||
          dst->navigation.margin_m+.8f<dst->settings.approach_radius_m);
    PART(maneuvers,maneuvers); PART(line,line); BYTE(line_status,LINE_UNKNOWN);
    POINT(fix_guard.last); U32(fix_guard.last_ms); U32(fix_guard.last_sequence);
    BOOL(fix_guard.seen); BOOL(fix_guard.good);
    PART(power,power_safety); PART(command,command_status);
    U32(point_save_sequence); U32(point_stored_sequence); U32(point_storage_error_sequence);
    U32(point_stored_count); BYTE(point_save_state,AP_POINT_SAVE_DRAFT);
    for(unsigned i=0;i<14;++i) WORD(last_rc_channels[i],4095);
    BYTE(last_rc_channels_valid,14);
    CHECK(!dst->last_rc_channels_valid || dst->last_rc_channels_valid==10 || dst->last_rc_channels_valid==14);
    U32(last_control_ms); U32(command_seen); U32(result_count); U32(event_count); U32(storage_generation);
    BYTE(result,AP_LINE_UNKNOWN); BYTE(storage_result,AP_LINE_UNKNOWN);
    BOOL(initialized); BOOL(gps_ok); BOOL(rc_ok); BYTE(mode,RC_GO); BYTE(event,3); BOOL(marker_on);
    BOOL(pending_save); BOOL(close_hopper); BOOL(settings_ok); BOOL(rc_recovering);
    BYTE(failsafe_flags,255); U32(failsafe_since_ms); DIST(home_distance_m);
    CHECK(dst->initialized);
}

CODEC(outputs,ActuatorState) {
    /* Zero denotes a channel not yet driven at boot. */
#define RC_VALUE(x) do { WORD(x,2250); CHECK(!dst->x || dst->x>=750); } while(0)
    RC_VALUE(motor_us); RC_VALUE(rudder_us); RC_VALUE(hopper_us);
    RC_VALUE(vrb_anchor); RC_VALUE(swd_anchor);
#undef RC_VALUE
    BOOL(manual); BOOL(armed); BOOL(timing); BYTE(hopper_source,2);
    U32(neutral_since); BOOL(ch2_blocked); BYTE(esc_blocked,ESC_BLOCK_BOTH);
}

CODEC(config,ActuatorConfig) {
    WORD(center_us,2000); WORD(tolerance,500); WORD(ch3_min,2250); WORD(ch3_max,2250);
    WORD(forward_us,2250); WORD(auto_motor_min,2000); WORD(auto_motor_max,2000);
    WORD(auto_rudder_min,2000); WORD(auto_rudder_max,2000); U32(neutral_ms);
    CHECK(dst->ch3_min>=750 && dst->ch3_min<dst->ch3_max && dst->forward_us>=dst->center_us);
    CHECK(dst->auto_motor_min>=1000 && dst->auto_motor_min<=dst->center_us &&
          dst->auto_motor_max>dst->center_us && dst->auto_rudder_min>=1000 &&
          dst->auto_rudder_min<dst->center_us && dst->auto_rudder_max>dst->center_us);
}

size_t BBX_EncodeState(uint8_t *data,size_t capacity,const Autopilot *a,
                       const ActuatorState *out,const ActuatorConfig *limits) {
    if(!data || !a || !out || !limits || !a->initialized || capacity<BBX_STATE_BYTES) return 0;
    Cursor c={.write=data,.size=BBX_STATE_BYTES};
    state(&c,a,NULL);
    outputs(&c,out,NULL);
    config(&c,limits,NULL);
    return c.bad || c.pos!=BBX_STATE_BYTES?0:c.pos;
}

int BBX_DecodeState(const uint8_t *data,size_t size,Autopilot *a,
                    ActuatorState *out,ActuatorConfig *limits) {
    if(!data || !a || !out || !limits || size!=BBX_STATE_BYTES) return 0;
    Cursor c={.read=data,.size=size};
    memset(a,0,sizeof(*a));
    memset(out,0,sizeof(*out));
    memset(limits,0,sizeof(*limits));
    state(&c,NULL,a);
    outputs(&c,NULL,out);
    config(&c,NULL,limits);
    if(c.bad || c.pos!=size) {
        a->initialized=0;
        return 0;
    }
    return 1;
}
