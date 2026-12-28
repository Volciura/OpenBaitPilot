#include "maneuver.h"
#include <math.h>

#define RAD .017453292519943295f
/* All calibration constants are provisional until measured on the boat. */
#define TURN_START .12f
#define TURN_RELEASE .06f
#define TRUST_COUNT 4U
_Static_assert(sizeof(ManeuverModel)<=5120,"Maneuver RAM budget");

/* Fossen (2023), doi:10.1109/TCST.2023.3259819, 2-D ALOS for heading
   control. Assumes forward motion, a straight leg, slowly varying speed
   and a tracking heading loop. Discrete adaptation and projection here use
   fresh GPS epochs only. COG is a quality gate, never a heading reference. */
float ALOS_Guidance(ALOSState *s,NavPoint origin,float track,const GPS_Data *g,
    const AP_Settings *c,uint32_t now,float *cross) {
    float base=Nav_Guidance(origin,track,Nav_Position(g),c,cross);
    uint32_t stamp=GPS_FixTime(g),seq=GPS_FixSequence(g);
    if(!Nav_GpsValid(g,c,now) || !g->course_valid || !isfinite(g->course_deg) ||
       g->course_deg<0 || g->course_deg>=360 || g->speed_mps<c->min_gps_speed_mps ||
       fabsf(Nav_Wrap180(g->course_deg-track))>75 || fabsf(*cross)>c->mission_cross_track_m) {
        *s=(ALOSState){0};
        return base;
    }
    uint32_t elapsed=stamp-s->fix_ms;
    if(!s->active || origin.lat_e7!=s->origin.lat_e7 || origin.lon_e7!=s->origin.lon_e7 ||
       fabsf(Nav_Wrap180(track-s->track_deg))>.01f || elapsed>c->gps_max_age_ms ||
       !isfinite(s->beta_rad)) {
        *s=(ALOSState){.active=1,.origin=origin,.track_deg=track,.sequence=seq,.fix_ms=stamp};
        return base;
    }
    float look=c->los_lookahead_m;
    float los=-atan2f(*cross,look),limit=c->max_track_correction_deg*RAD;
    if(seq!=s->sequence) {
        float step=.008f*(elapsed*.001f)*look*(*cross)/hypotf(look,*cross);
        float bound=fminf(15*RAD,limit);
        /* Freeze outward integration at the total correction limit. */
        if((s->beta_rad-los)*step<=0 || fabsf(los-s->beta_rad)<limit)
            s->beta_rad=Nav_Clamp(s->beta_rad+step,-bound,bound);
        s->fix_ms=stamp;
        s->sequence=seq;
    }
    return Nav_Wrap360(track+Nav_Clamp(los-s->beta_rad,-limit,limit)/RAD);
}

static int known(ManeuverLoad load) {
    return load==MANEUVER_LOADED || load==MANEUVER_EMPTY;
}
static int usable(float speed,float rudder,ManeuverLoad load) {
    return known(load) && speed>=.25f && speed<=5 &&
           fabsf(rudder)>=TURN_START && fabsf(rudder)<=1;
}
static float sigma(const ManeuverBin *b) {
    return b->count<2?0:sqrtf(b->radius_m2/(b->count-1));
}
static const ManeuverBin *lookup(const ManeuverModel *m,float speed,float rudder,ManeuverLoad load) {
    if(!m || !usable(speed,rudder,load)) return NULL;
    return &m->bins[load-1][rudder>0][speed>=1.5f][fabsf(rudder)>=.32f];
}
static int trusted(const ManeuverBin *b,float speed,float rudder) {
    return b && b->count>=TRUST_COUNT && b->radius_m>.3f && b->radius_m<60 &&
        isfinite(b->response_dps) && b->response_dps>0 && isfinite(b->speed_mps) &&
        isfinite(b->rudder) && isfinite(b->width_m) && isfinite(b->coast_m) &&
        isfinite(b->delay_s) && isfinite(b->settle_s) &&
        sigma(b)<=.2f*b->radius_m && fabsf(speed-b->speed_mps)<=.20f*b->speed_mps &&
        fabsf(fabsf(rudder)-b->rudder)<=.25f*b->rudder;
}
ManeuverEstimate Maneuver_Estimate(const ManeuverModel *m,float speed,float rudder,ManeuverLoad load) {
    const ManeuverBin *b=lookup(m,speed,rudder,load);
    if(!b) return (ManeuverEstimate){0};
    ManeuverEstimate e={.count=b->count,.coast_count=b->coast_count,.sigma_m=sigma(b)};
    if(trusted(b,speed,rudder)) {
        e.trusted=1;
        e.radius_m=b->radius_m;
        e.width_m=b->width_m;
        e.coast_m=b->coast_m;
        e.delay_s=b->delay_s;
        e.settle_s=b->settle_s;
    }
    return e;
}
float Maneuver_Heading(HeadingController *s,float desired,const OrientationData *o,
    const AP_Settings *c,float dt,const ManeuverModel *m,float speed,ManeuverLoad load) {
    const ManeuverBin *b=lookup(m,speed,s->output,load);
    float trim=0;
    if(trusted(b,speed,s->output) && speed>=c->min_gps_speed_mps &&
       !o->simulated && o->heading_valid && o->gyro_valid &&
       s->output*Nav_Wrap180(desired-Nav_Heading(o,c))>0) {
        /* Small PI gain schedule indexed by observed yaw response per unit
           helm and the configured P gain. Keep the base heading/rate limits. */
        float response=b->response_dps*c->yaw_kp;
        trim=response>1.25f?-.10f:response<.75f?.05f:0;
    }
    return Heading_UpdateScheduled(s,desired,o,c,dt,trim);
}

void Maneuver_Cancel(ManeuverModel *m) {
    if(m->turn.sign) ++m->rejected;
    m->turn.sign=0;
    m->armed=0;
}
static void log_sample(ManeuverModel *m,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint32_t now,uint16_t motor,uint16_t rudder,uint16_t hopper,
    ManeuverLoad load,int valid) {
    if(m->count) {
        const ManeuverRecord *last=&m->records[(m->next+MANEUVER_LOG_CAPACITY-1)%MANEUVER_LOG_CAPACITY];
        if(last->valid==valid && last->load==load && last->hopper_us==hopper &&
           now-last->timestamp_ms<200 && last->sequence==GPS_FixSequence(g)) return;
    }
    m->records[m->next]=(ManeuverRecord){
        .timestamp_ms=now,.fix_ms=GPS_FixTime(g),.sequence=GPS_FixSequence(g),.imu_ms=o->timestamp_ms,
        .position=Nav_Position(g),.speed_mps=g->speed_mps,.course_deg=g->course_deg,
        .heading_deg=Nav_Heading(o,c),.yaw_rate_dps=o->yaw_rate_dps,.hdop=g->hdop,
        .motor_us=motor,.rudder_us=rudder,.hopper_us=hopper,.load=load,.valid=valid,
        .course_valid=g->course_valid};
    m->next=(m->next+1)%MANEUVER_LOG_CAPACITY;
    if(m->count<MANEUVER_LOG_CAPACITY) ++m->count;
}

static void finish(ManeuverModel *m,uint32_t now) {
    ManeuverTurn *t=&m->turn;
    float angle=t->angle_deg*t->sign;
    if(t->fixes<2 || !t->turning || t->drive_s<1 || angle<25 || angle>210 ||
       t->turn_deg<20 || t->travel_m<.5f*t->drive_s*t->speed_mps ||
       t->travel_m>1.5f*t->drive_s*t->speed_mps ||
       fabsf(t->angle_deg-t->gyro_deg)>fmaxf(8,.2f*angle)) {
        Maneuver_Cancel(m);
        return;
    }
    float rudder=t->rudder_seconds/t->drive_s,speed=t->speed_mps;
    /* Use the powered arc only. Cross-check GPS displacement against SOG.
       Summing noisy short chords alone overestimates distance at low speeds. */
    float radius=t->drive_s*speed/(t->turn_deg*RAD);
    if(!usable(speed,rudder,(ManeuverLoad)t->load) || !(radius>.3f && radius<60)) {
        Maneuver_Cancel(m);
        return;
    }
    ManeuverBin *b=&m->bins[t->load-1][t->sign>0][speed>=1.5f][rudder>=.32f];
    if(b->count>=3 && fabsf(radius-b->radius_m)>fmaxf(.3f*b->radius_m,3*sigma(b))) {
        Maneuver_Cancel(m);
        return;
    }
    /* Welford sample variance. Cap the effective window so a long outing
       cannot overflow counters or permanently freeze the model. */
    if(b->count==256) { b->count=255; b->radius_m2*=254.f/255; }
    float k=1.f/(++b->count);
    float delta=radius-b->radius_m;
    b->radius_m+=delta*k;
    b->radius_m2+=delta*(radius-b->radius_m);
    b->speed_mps+=k*(speed-b->speed_mps);
    b->rudder+=k*(rudder-b->rudder);
    b->response_dps+=k*(angle/t->rudder_seconds-b->response_dps);
    b->angle_deg+=k*(angle-b->angle_deg);
    b->width_m+=k*(t->width_m-b->width_m);
    b->delay_s+=k*(t->delay_s-b->delay_s);
    b->settle_s+=k*((now-t->released_ms)*.001f-b->settle_s);
    if(t->coasting) {
        if(b->coast_count<256) ++b->coast_count;
        b->coast_m+=(t->coast_m-b->coast_m)/b->coast_count;
    }
    ++m->accepted;
    t->sign=0;
}

/* The next processed fix may have arrived just before the command edge.
   Both timestamps are local ticks within one short observation. */
static float after_edge(uint32_t stamp,uint32_t edge,uint32_t gap) {
    uint32_t delta=stamp-edge;
    return delta>INT32_MAX?0:delta>=gap?1:(float)delta/gap;
}

void Maneuver_Update(ManeuverModel *m,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint32_t now,float rudder,uint16_t motor_us,
    uint16_t rudder_us,uint16_t hopper_us,ManeuverLoad load,int valid) {
    valid=valid && known(load) && Nav_GpsValid(g,c,now) && Nav_OrientationValid(o,c,now) &&
        fabsf(rudder)<=1 && motor_us>=1500 && motor_us<=2000 &&
        (g->speed_mps<c->min_gps_speed_mps || (g->course_valid && g->course_deg>=0 && g->course_deg<360));
    log_sample(m,g,o,c,now,motor_us,rudder_us,hopper_us,load,valid);
    ManeuverTurn *t=&m->turn;
    if(!valid || (t->sign && t->load!=load)) { Maneuver_Cancel(m); return; }
    if(!t->sign) {
        /* Do not start midway through a turn after takeover or loss of data. */
        if(fabsf(rudder)<=TURN_RELEASE && fabsf(o->yaw_rate_dps)<3) m->armed=1;
        if(!m->armed || fabsf(rudder)<TURN_START) return;
        m->armed=0;
        if(motor_us==1500 || g->speed_mps<c->min_gps_speed_mps || fabsf(o->yaw_rate_dps)>10) return;
        float heading=Nav_Heading(o,c);
        if(fabsf(Nav_Wrap180(heading-g->course_deg))>45) return;
        *t=(ManeuverTurn){.origin=Nav_Position(g),.last=Nav_Position(g),.start_ms=now,.last_ms=now,
            .fix_ms=GPS_FixTime(g),.sequence=GPS_FixSequence(g),.start_deg=heading,.last_deg=heading,
            .sign=rudder>0?1:-1,.load=load};
        return;
    }
    uint32_t elapsed=now-t->last_ms;
    if(elapsed>100 || now-t->start_ms>30000 || t->sign*rudder < -TURN_RELEASE ||
       (t->released && fabsf(rudder)>=TURN_START) || (t->coasting && motor_us>1500)) {
        Maneuver_Cancel(m); return;
    }
    if(elapsed<10) return;
    float heading=Nav_Heading(o,c);
    float dt=elapsed*.001f;
    t->last_ms=now;
    t->angle_deg+=Nav_Wrap180(heading-t->last_deg);
    t->last_deg=heading;
    t->gyro_deg+=o->yaw_rate_dps*dt;
    if(!t->turning && o->yaw_rate_dps*t->sign>=3) {
        t->turning=1;
        t->delay_s=(now-t->start_ms)*.001f;
    }
    if(!t->released) {
        if(fabsf(rudder)<=TURN_RELEASE || motor_us==1500) {
            t->released=1;
            t->released_ms=now;
            t->turn_deg=t->angle_deg*t->sign;
        } else {
            if(g->speed_mps<c->min_gps_speed_mps) { Maneuver_Cancel(m); return; }
            t->drive_s+=dt;
            t->speed_mps+=(g->speed_mps-t->speed_mps)*dt/t->drive_s;
            t->rudder_seconds+=fabsf(rudder)*dt;
        }
    }
    if(motor_us==1500 && !t->coasting) {
        t->coasting=1;
        t->coast_ms=now;
    }
    if(t->released && fabsf(o->yaw_rate_dps)<2 && (!t->coasting || g->speed_mps<.25f)) {
        if(!t->settling) { t->settling=1; t->settled_ms=now; }
    } else t->settling=0;
    if(t->sequence==GPS_FixSequence(g)) return;
    uint32_t gap=GPS_FixTime(g)-t->fix_ms;
    NavPoint p=Nav_Position(g);
    float d=Nav_Distance(t->last,p);
    if(!gap || gap>c->gps_max_age_ms || d>c->gps_jump_margin_m+c->max_speed_mps*gap*.001f ||
       (g->speed_mps>=c->min_gps_speed_mps && fabsf(Nav_Wrap180(heading-g->course_deg))>60)) {
        Maneuver_Cancel(m); return;
    }
    t->sequence=GPS_FixSequence(g);
    t->fix_ms=GPS_FixTime(g);
    t->last=p;
    if(t->fixes<255) ++t->fixes;
    /* Split a GPS interval spanning release. A duplicate cannot add distance. */
    float fraction=t->released?after_edge(t->fix_ms,t->released_ms,gap):0;
    t->travel_m+=d*(1-fraction);
    if(t->coasting) t->coast_m+=d*after_edge(t->fix_ms,t->coast_ms,gap);
    float n,e;
    Nav_Offset(t->origin,p,&n,&e);
    t->width_m=fmaxf(t->width_m,fabsf(e*cosf(t->start_deg*RAD)-n*sinf(t->start_deg*RAD)));
    if(t->settling && now-t->settled_ms>=300) finish(m,now);
}
