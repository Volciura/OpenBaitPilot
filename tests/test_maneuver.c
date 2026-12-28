#include "maneuver.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define RAD .017453292519943295f
static const NavPoint origin={500000000,300000000};
static AP_Settings c;
static GPS_Data fix(float n,float e,float speed,float course,uint32_t stamp) {
    NavPoint p=Nav_Project(origin,n,e);
    return (GPS_Data){.latitude_e7=p.lat_e7,.longitude_e7=p.lon_e7,
        .speed_mps=speed,.course_deg=Nav_Wrap360(course),.hdop=.8f,
        .rmc_ms=stamp-60,.gga_ms=stamp,.last_new_fix_ms=stamp,
        .epoch_tracked=1,.fix_sequence=stamp,.valid=1,.fix_quality=1,
        .satellites=11,.motion_valid=1,.course_valid=1};
}
static OrientationData orientation(float heading,float yaw,uint32_t stamp) {
    return (OrientationData){.heading_deg=Nav_Wrap360(heading),.yaw_rate_dps=yaw,
        .timestamp_ms=stamp,.heading_valid=1,.gyro_valid=1};
}

static void epochs(void) {
    assert(Nav_Wrap360(-.000001f)==0);
    ALOSState a={0};
    uint32_t now=UINT32_MAX-500;
    GPS_Data g=fix(0,1,1,0,now);
    float x;
    float base=Nav_Guidance(origin,0,Nav_Position(&g),&c,&x);
    assert(ALOS_Guidance(&a,origin,0,&g,&c,now,&x)==base);
    now+=1000;
    g=fix(1,1,1,0,now);
    g.gga_ms=now-70;
    g.rmc_ms=now;
    float guided=ALOS_Guidance(&a,origin,0,&g,&c,now,&x);
    assert(a.beta_rad>0 && Nav_Wrap180(guided-base)<0);
    float beta=a.beta_rad;
    for(int i=0;i<50;++i) {
        g.gga_ms=g.rmc_ms=now+i*20;
        assert(ALOS_Guidance(&a,origin,0,&g,&c,now+i*20,&x)==guided && a.beta_rad==beta);
    }
    ALOS_Guidance(&a,origin,0,&g,&c,now+1600,&x);
    assert(!a.active && !a.beta_rad);
    for(int i=0;i<200;++i) {
        now+=1000;
        g=fix(i,-1-i*tanf(RAD),1,359,now);
        float d=ALOS_Guidance(&a,origin,359,&g,&c,now,&x);
        assert(fabsf(Nav_Wrap180(d-359))<=c.max_track_correction_deg+.001f);
    }
    assert(a.beta_rad>=-15*RAD && a.beta_rad<0);
    ALOS_Guidance(&a,Nav_Project(origin,1,0),359,&g,&c,now,&x);
    assert(!a.beta_rad);
    g.speed_mps=.1f;
    ALOS_Guidance(&a,origin,359,&g,&c,now,&x);
    assert(!a.active);
    g.speed_mps=1;
    g.course_valid=0;
    ALOS_Guidance(&a,origin,359,&g,&c,now,&x);
    assert(!a.active);
}

/* 50 Hz controller and IMU, 5 Hz GPS. One turn crossing north, followed by
   motor neutral and coast. Start close to wrap on purpose. */
enum { NORMAL, INTERRUPT, FAILED, SIMULATED, STUCK, BAD_YAW, BAD_COURSE, JUMP };
static void turn(ManeuverModel *m,float rudder,float speed,float rate,ManeuverLoad load,int fault) {
    static uint32_t clock=UINT32_MAX-1300;
    GPS_Data g={0};
    float n=0,e=0,h=rudder>0?350:10;
    for(unsigned ms=0;ms<8000;ms+=20,clock+=20) {
        float yaw=ms>=400 && ms<5400?copysignf(rate,rudder):0;
        float command=ms>=200 && ms<5400?rudder:0;
        float v=ms<5400?speed:ms<6400?.5f*speed:0;
        h=Nav_Wrap360(h+yaw*.02f);
        n+=v*.02f*cosf(h*RAD);
        e+=v*.02f*sinf(h*RAD);
        if(!(ms%200)) g=fix(n,e,v,h,clock);
        if(fault==STUCK) g.latitude_e7=origin.lat_e7,g.longitude_e7=origin.lon_e7;
        if(fault==BAD_YAW) yaw*=.25f;
        OrientationData o=orientation(h,yaw,clock);
        if(ms==2200) {
            if(fault==INTERRUPT) Maneuver_Cancel(m);
            if(fault==SIMULATED) o.simulated=1;
            if(fault==BAD_COURSE) g.course_valid=0;
            if(fault==JUMP) g.latitude_e7+=100000;
        }
        Maneuver_Update(m,&g,&o,&c,clock,command,ms<5400?1700:1500,
            (uint16_t)(1500+500*command),ms<5400?1000:2000,load,!(fault==FAILED && ms==2200));
    }
}

static void learning(ManeuverModel *m) {
    for(int i=INTERRUPT;i<=JUMP;++i) turn(m,.4f,1,12,MANEUVER_LOADED,i);
    turn(m,.4f,1,12,MANEUVER_UNKNOWN,NORMAL);
    assert(!m->accepted && m->rejected==7);
    for(int i=0;i<4;++i) {
        turn(m,.4f,1,12+i*.1f,MANEUVER_LOADED,NORMAL);
        ManeuverEstimate e=Maneuver_Estimate(m,1,.4f,MANEUVER_LOADED);
        assert(e.count==i+1 && e.trusted==(i==3));
        if(!e.trusted) assert(!e.radius_m);
    }
    ManeuverEstimate e=Maneuver_Estimate(m,1,.4f,MANEUVER_LOADED);
    assert(e.radius_m>4.5f && e.radius_m<5.2f && e.sigma_m>0 && e.sigma_m<.15f);
    assert(e.width_m>2 && e.width_m<4 && e.coast_count==4 && e.coast_m>.35f && e.coast_m<.65f);
    assert(fabsf(e.delay_s-.2f)<.01f && e.settle_s>=1.3f && e.settle_s<1.6f);
    assert(!Maneuver_Estimate(m,1,-.4f,MANEUVER_LOADED).trusted);
    assert(!Maneuver_Estimate(m,1,.4f,MANEUVER_EMPTY).trusted);
    assert(!Maneuver_Estimate(m,1,.4f,MANEUVER_UNKNOWN).trusted);
    assert(!Maneuver_Estimate(m,1,.2f,MANEUVER_LOADED).trusted);
    assert(!Maneuver_Estimate(m,1,.9f,MANEUVER_LOADED).trusted);
    assert(!Maneuver_Estimate(m,1.4f,.4f,MANEUVER_LOADED).trusted);
    assert(!Maneuver_Estimate(m,NAN,.4f,MANEUVER_LOADED).trusted);
    assert(!Maneuver_Estimate(NULL,1,.4f,MANEUVER_LOADED).trusted);
    turn(m,.4f,1,25,MANEUVER_LOADED,NORMAL);
    assert(m->accepted==4 && m->rejected==8);
    for(int i=0;i<4;++i) turn(m,-.2f,2,21,MANEUVER_EMPTY,NORMAL);
    assert(Maneuver_Estimate(m,2,-.2f,MANEUVER_EMPTY).trusted);
    assert(m->count==MANEUVER_LOG_CAPACITY);
    const ManeuverRecord *r=&m->records[(m->next+MANEUVER_LOG_CAPACITY-1)%MANEUVER_LOG_CAPACITY];
    assert(r->valid && r->load==MANEUVER_EMPTY && r->hopper_us==2000 && r->motor_us==1500);
    assert(r->fix_ms==r->timestamp_ms && r->imu_ms==r->timestamp_ms);
}

static void gains(const ManeuverModel *m) {
    OrientationData o=orientation(355,0,0);
    HeadingController h={.initialized=1,.target=20,.output=.4f};
    float y=Maneuver_Heading(&h,30,&o,&c,.02f,m,1,MANEUVER_LOADED);
    assert(h.gain_trim>0 && h.gain_trim<=.00061f && fabsf(y-.4f)<=.02001f);
    Maneuver_Heading(&h,30,&o,&c,.02f,NULL,1,MANEUVER_LOADED);
    assert(h.gain_trim==0);
    h=(HeadingController){.initialized=1,.target=320,.output=-.2f};
    Maneuver_Heading(&h,315,&o,&c,.02f,m,2,MANEUVER_EMPTY);
    assert(h.gain_trim<0);
    for(int i=0;i<1000;++i) {
        float previous=h.output;
        float v=Maneuver_Heading(&h,315,&o,&c,.02f,m,2,MANEUVER_EMPTY);
        assert(fabsf(v)<=1 && fabsf(previous-v)<=.02001f && fabsf(h.integral)<=c.yaw_i_limit);
        assert(h.gain_trim>=-.1f && h.gain_trim<=.05f);
    }
    assert(!Maneuver_Heading(&h,315,&o,&c,.11f,m,2,MANEUVER_EMPTY) && !h.gain_trim);
}

/* Compare the PI schedule against the unchanged cascade separately from
   guidance. Plant gains correspond to the two synthetic calibration runs. */
static void heading_trial(const ManeuverModel *m,int sign) {
    ManeuverLoad load=sign>0?MANEUVER_LOADED:MANEUVER_EMPTY;
    float speed=sign>0?1:2,response=sign>0?30:105;
    float target=Nav_Wrap360(sign*75.f),heading=Nav_Wrap360(-sign*15.f),yaw=0;
    float max_trim=0,overshoot=0,effort=0,squared=0;
    HeadingController h={0};
    for(unsigned i=0;i<1000;++i) {
        OrientationData o=orientation(heading,yaw,i*20);
        float u=m?Maneuver_Heading(&h,target,&o,&c,.02f,m,speed,load):
            Heading_Update(&h,target,&o,&c,.02f);
        yaw+=(response*u-yaw)*.02f/.5f;
        heading=Nav_Wrap360(heading+yaw*.02f);
        max_trim=fmaxf(max_trim,fabsf(h.gain_trim));
        float e=sign*Nav_Wrap180(heading-target);
        overshoot=fmaxf(overshoot,e);
        effort+=fabsf(u);
        squared+=e*e;
    }
    assert(overshoot<15 && fabsf(Nav_Wrap180(heading-target))<5);
    assert(m?(max_trim>0 && max_trim<=.1f):max_trim==0);
    printf("%s turn %+d: RMS heading %.3f deg, overshoot %.3f deg, mean |helm| %.4f, max |trim| %.4f\n",
        m?"Scheduled PI":"Base PI",sign,sqrtf(squared/1000),overshoot,effort/1000,max_trim);
}

typedef struct { float cross_rms,heading_rms,peak,effort; } Trial;
/* Simplified yaw dynamics with inertia and constant transverse current.
   No fitted boat parameters. Metrics are synthetic regression criteria. */
static Trial simulate(float current,int adaptive,const ManeuverModel *m) {
    Trial t={0};
    HeadingController h={0};
    ALOSState a={0};
    GPS_Data g={0};
    float n=0,e=0,heading=359,yaw=0;
    unsigned samples=0;
    for(uint32_t now=0;now<180000;now+=20) {
        float vn=cosf(heading*RAD),ve=sinf(heading*RAD)+current;
        if(!(now%200)) g=fix(n,e,hypotf(vn,ve),atan2f(ve,vn)/RAD,now);
        assert(g.course_deg>=0 && g.course_deg<360);
        OrientationData o=orientation(heading,yaw,now);
        float cross;
        float d=adaptive?ALOS_Guidance(&a,origin,0,&g,&c,now,&cross):
            Nav_Guidance(origin,0,Nav_Position(&g),&c,&cross);
        float rudder=adaptive?Maneuver_Heading(&h,d,&o,&c,.02f,m,g.speed_mps,MANEUVER_LOADED):
            Heading_Update(&h,d,&o,&c,.02f);
        yaw+=(85*rudder-yaw)*.02f/.5f;
        heading=Nav_Wrap360(heading+yaw*.02f);
        n+=vn*.02f;
        e+=ve*.02f;
        t.peak=fmaxf(t.peak,fabsf(e));
        if(now>=60000) {
            ++samples;
            t.cross_rms+=e*e;
            float error=Nav_Wrap180(d-heading);
            t.heading_rms+=error*error;
            t.effort+=fabsf(rudder);
        }
    }
    t.cross_rms=sqrtf(t.cross_rms/samples);
    t.heading_rms=sqrtf(t.heading_rms/samples);
    t.effort/=samples;
    printf("%s drift %+.2f m/s: RMS cross %.3f m, heading %.3f deg, peak %.3f m, mean |helm| %.4f\n",
        adaptive?"ALOS":"LOS",current,t.cross_rms,t.heading_rms,t.peak,t.effort);
    return t;
}
int main(void) {
    AP_SettingsDefault(&c);
    epochs();
    ManeuverModel model={0};
    learning(&model);
    gains(&model);
    for(int sign=-1;sign<=1;sign+=2) {
        heading_trial(NULL,sign);
        heading_trial(&model,sign);
        Trial base=simulate(sign*.15f,0,&model),adaptive=simulate(sign*.15f,1,&model);
        assert(adaptive.cross_rms<base.cross_rms*.5f && adaptive.peak<2);
        assert(adaptive.heading_rms<1 && adaptive.effort<.1f);
    }
    printf("maneuver tests passed (RAM %zu bytes)\n",sizeof(model));
}
