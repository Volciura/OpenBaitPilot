#include "boat_log.h"
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float)==4,"Boat log requires binary32 floats");

static void w16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void w32(uint8_t *p,uint32_t v) {
    for(unsigned i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i));
}
static void wf32(uint8_t *p,float v) {
    uint32_t bits;
    memcpy(&bits,&v,sizeof(bits));
    w32(p,bits);
}

void BoatLog_PackTrace(uint8_t out[BOAT_LOG_TRACE_SIZE],const AP_Trace *trace,
    const AP_TraceRecord *r) {
    w32(out,r->sequence); w32(out+4,trace->sequence);
    w16(out+8,trace->count); w32(out+10,r->timestamp_ms);
    w32(out+14,(uint32_t)r->latitude_e7); w32(out+18,(uint32_t)r->longitude_e7);
    wf32(out+22,r->speed_mps); wf32(out+26,r->heading_deg);
    wf32(out+30,r->desired_deg); wf32(out+34,r->cross_track_m); wf32(out+38,r->distance_m);
    w16(out+42,r->motor_us); w16(out+44,r->rudder_us); w16(out+46,r->hopper_us);
    w16(out+48,r->gps_age_ms); w16(out+50,r->imu_age_ms);
    out[52]=r->mode; out[53]=r->rc_ok; out[54]=r->gps_ok;
    out[55]=r->mission_state; out[56]=r->mission_reason; out[57]=r->failsafe_flags;
    out[58]=r->power_flags; out[59]=r->orientation_ok;
}

int BoatLog_PackNext(uint8_t out[BOAT_LOG_SIZE],uint32_t *last_sequence,
    const Autopilot *a,const GPS_Data *g,const OrientationData *o,
    const Power_Data *power,uint32_t now) {
    if(a->trace.sequence==*last_sequence) return 0;
    const AP_TraceRecord *r=Autopilot_TraceRead(a,0);
    if(!r) return 0;
    BoatLog_PackTrace(out,&a->trace,r);

    /* Keep the same IMU gate as the controller. Retain poor GPS quality for
       diagnosis even when the navigation policy rejects the fix. */
    int imu=Nav_OrientationValid(o,&a->settings,now);
    wf32(out+60,imu?Nav_Heading(o,&a->settings):NAN);
    wf32(out+64,imu?o->yaw_rate_dps:NAN);
    wf32(out+68,g->valid && g->course_valid && g->course_deg>=0 && g->course_deg<360?g->course_deg:NAN);
    wf32(out+72,g->valid && isfinite(g->hdop) && g->hdop>0?g->hdop:NAN);
    /* PowerSafety may discard its sample when all alarms are disabled. */
    wf32(out+76,power->valid && isfinite(power->voltage_v) && power->voltage_v>0?power->voltage_v:NAN);
    wf32(out+80,power->valid && isfinite(power->current_a) && power->current_a>=0?power->current_a:NAN);
    w32(out+84,now-GPS_FixTime(g));
    w32(out+88,g->measurement_date);
    w32(out+92,(uint32_t)(g->measurement_utc_ns/1000000U));
    out[96]=g->satellites;
    out[97]=(uint8_t)Mission_Load(&a->mission);
    out[98]=a->command_status.trip_type;
    out[99]=a->command_status.target_point;
    *last_sequence=r->sequence;
    return 1;
}
