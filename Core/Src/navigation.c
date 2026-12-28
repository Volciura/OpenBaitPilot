#include "navigation.h"
#include <math.h>
#include <string.h>
#define RAD .017453292519943295f
#define EARTH 6371000.0
OrientationData orientation_data;
void Orientation_Publish(const OrientationData *o) { orientation_data=*o; }
float Nav_Clamp(float v,float lo,float hi) { return v<lo?lo:v>hi?hi:v; }
float Nav_Wrap180(float a) { a=fmodf(a+180,360); if(a<0) a+=360; return a-180; }
float Nav_Wrap360(float a) {
    a=fmodf(a,360);
    if(a<0) a+=360;
    /* Adding a tiny negative heading to 360 can round to exactly 360. */
    return a>=360?0:a;
}
NavPoint Nav_Position(const GPS_Data *g) { return (NavPoint){g->latitude_e7,g->longitude_e7}; }
int Nav_PointValid(NavPoint p) { return p.lat_e7>=-850000000 && p.lat_e7<=850000000 && p.lon_e7>=-1800000000 && p.lon_e7<=1800000000; }
void Nav_Offset(NavPoint a,NavPoint b,float *n,float *e) {
    double lat=(double)a.lat_e7*1e-7;
    *n=(float)(((double)b.lat_e7-a.lat_e7)*1e-7*(double)RAD*EARTH);
    double delta=((double)b.lon_e7-a.lon_e7)*1e-7;
    if(delta>180) delta-=360;
    if(delta<-180) delta+=360;
    *e=(float)(delta*RAD*EARTH*cos(lat*RAD));
}
NavPoint Nav_Project(NavPoint a,float n,float e) {
    double lat=(double)a.lat_e7*1e-7+n/(EARTH*RAD);
    double lon=(double)a.lon_e7*1e-7+e/(EARTH*RAD*cos((double)a.lat_e7*1e-7*RAD));
    if(lon>180) lon-=360;
    if(lon<-180) lon+=360;
    return (NavPoint){(int32_t)llround(lat*1e7),(int32_t)llround(lon*1e7)};
}
float Nav_Distance(NavPoint a,NavPoint b) { float n,e; Nav_Offset(a,b,&n,&e); return hypotf(n,e); }
float Nav_Bearing(NavPoint a,NavPoint b) { float n,e; Nav_Offset(a,b,&n,&e); return Nav_Wrap360(atan2f(e,n)/RAD); }
float Nav_Guidance(NavPoint origin,float track,NavPoint p,const AP_Settings *c,float *cross) {
    float n,e; Nav_Offset(origin,p,&n,&e);
    *cross=e*cosf(track*RAD)-n*sinf(track*RAD);
    return Nav_Wrap360(track+Nav_Clamp(-atan2f(*cross,c->los_lookahead_m)/RAD,-c->max_track_correction_deg,c->max_track_correction_deg));
}
int Nav_GpsValid(const GPS_Data *g,const AP_Settings *c,uint32_t now) {
    return g->valid && g->fix_quality && Nav_PointValid(Nav_Position(g)) &&
        (uint32_t)(now-g->rmc_ms)<=c->gps_max_age_ms && (uint32_t)(now-g->gga_ms)<=c->gps_max_age_ms &&
        (uint32_t)(now-GPS_FixTime(g))<=c->gps_max_age_ms &&
        g->satellites>=c->min_satellites && isfinite(g->hdop) && g->hdop>0 && g->hdop<=c->max_hdop &&
        g->motion_valid && isfinite(g->speed_mps) && g->speed_mps>=0 && g->speed_mps<=c->max_speed_mps;
}
int Nav_OrientationValid(const OrientationData *o,const AP_Settings *c,uint32_t now) {
    return !o->simulated && o->heading_valid && o->gyro_valid && (uint32_t)(now-o->timestamp_ms)<=c->imu_max_age_ms &&
        isfinite(o->heading_deg) && o->heading_deg>=0 && o->heading_deg<360 &&
        isfinite(o->yaw_rate_dps) && fabsf(o->yaw_rate_dps)<=360 && isfinite(o->roll_deg) && isfinite(o->pitch_deg);
}
int Nav_CheckFix(NavFixGuard *s,const GPS_Data *g,const AP_Settings *c,uint32_t now) {
    if(!Nav_GpsValid(g,c,now)) { s->good=0; return 0; }
    if(s->seen && s->last_sequence==GPS_FixSequence(g)) return s->good;
    NavPoint p=Nav_Position(g);
    float dt=(uint32_t)(GPS_FixTime(g)-s->last_ms)*.001f;
    int good=!s->seen || (dt<=c->gps_max_age_ms*.001f && Nav_Distance(s->last,p)<=c->gps_jump_margin_m+c->max_speed_mps*dt);
    /* Rebase rejected fixes, but never accept the same rejected fix next loop. */
    s->last=p; s->last_ms=GPS_FixTime(g); s->last_sequence=GPS_FixSequence(g); s->seen=1; s->good=good;
    return good;
}
float Nav_Heading(const OrientationData *o,const AP_Settings *c) { return Nav_Wrap360(o->heading_deg+c->heading_offset_deg+c->declination_deg); }
void Heading_Reset(HeadingController *s,float output) { memset(s,0,sizeof(*s)); s->output=Nav_Clamp(output,-1,1); }
float Heading_Update(HeadingController *s,float desired,const OrientationData *o,const AP_Settings *c,float dt) {
    return Heading_UpdateScheduled(s,desired,o,c,dt,0);
}
float Heading_UpdateScheduled(HeadingController *s,float desired,const OrientationData *o,
    const AP_Settings *c,float dt,float trim) {
    if(!isfinite(desired) || !isfinite(dt) || dt<=0 || dt>.1f) { Heading_Reset(s,0); return 0; }
    if(!s->initialized) { s->initialized=1; s->target=Nav_Heading(o,c); }
    s->target=Nav_Wrap360(s->target+Nav_Clamp(Nav_Wrap180(desired-s->target),-c->target_slew_dps*dt,c->target_slew_dps*dt));
    float rate=Nav_Clamp(Nav_Wrap180(s->target-Nav_Heading(o,c))*c->heading_kp,-c->max_yaw_dps,c->max_yaw_dps);
    float error=rate-o->yaw_rate_dps;
    /* Limit gain changes to 3%/s. For a lively yaw response reduce only
       integral buildup, preserving proportional damping. For slower turns
       transfer P gain changes to the integrator within its authority. */
    trim=isfinite(trim)?Nav_Clamp(trim,-.1f,.05f):0;
    if(trim>0 && (c->yaw_kp*1.05f>.2f || c->yaw_ki*1.05f>.1f)) trim=0;
    float old_p=s->gain_trim>0?s->gain_trim:0;
    s->gain_trim+=Nav_Clamp(trim-s->gain_trim,-.03f*dt,.03f*dt);
    float new_p=s->gain_trim>0?s->gain_trim:0;
    if(old_p!=new_p && c->yaw_ki>0)
        s->integral=Nav_Clamp(s->integral+error*c->yaw_kp*(old_p-new_p),-c->yaw_i_limit,c->yaw_i_limit);
    float kp=c->yaw_kp*(1+new_p),ki=c->yaw_ki*(1+s->gain_trim);
    float integral=Nav_Clamp(s->integral+error*ki*dt,-c->yaw_i_limit,c->yaw_i_limit);
    float raw=error*kp+integral;
    if(fabsf(raw)<=1 || raw*error<0) s->integral=integral;
    float output=Nav_Clamp(error*kp+s->integral,-1,1);
    s->output+=Nav_Clamp(output-s->output,-c->rudder_slew_per_s*dt,c->rudder_slew_per_s*dt);
    return s->output;
}
