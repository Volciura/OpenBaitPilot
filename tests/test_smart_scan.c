#include "smart_scan.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const NavPoint origin={500000000,300000000};
static AP_Settings cfg;
static ScanPlan plan;
static SmartScan state;

static SmartScanProfile survey(float run,float width) {
    SmartScanProfile p={
        .corners={origin,Nav_Project(origin,run,0),Nav_Project(origin,run,width),
                  Nav_Project(origin,0,width)},
        .timestamp_ms=1000,.beam_deg=60,.samples_hz=1,.max_speed_mps=1.2f,
        .turn_radius_m=.7f,.max_length_m=500,.band_count=2,
        .bands={{4,.8f},{8,1}}
    };
    return p;
}
static void baseline(const NavPoint corners[4],const SmartScanProfile *p,uint32_t now) {
    ScanPlan old={0};
    assert(Scan_Build(&old,corners,cfg.scan_spacing_m,cfg.max_mission_distance_m));
    memset(&state,0xaa,sizeof(state));
    assert(SmartScan_Build(&plan,&state,corners,&cfg,p,now));
    assert(!state.adaptive && !state.controlling && plan.active && !plan.index);
    assert(plan.count==old.count && !memcmp(plan.route,old.route,plan.count*sizeof(NavPoint)));
}
static int build(SmartScanProfile *p) {
    return SmartScan_Build(&plan,&state,p->corners,&cfg,p,1000);
}
static void missing_data(void) {
    SmartScanProfile p=survey(40,20);
    baseline(p.corners,0,1000);
    baseline(p.corners,&p,999); /* future timestamp */
    baseline(p.corners,&p,1001+SMART_SCAN_PROFILE_AGE_MS);
    p.timestamp_ms=UINT32_MAX-100;
    assert(build(&p) && state.adaptive);
    SmartScanProfile other=p;
    ++other.corners[1].lat_e7;
    baseline(other.corners,&p,1000);
    other=p; other.band_count=SMART_SCAN_BANDS+1; baseline(p.corners,&other,1000);
    other=p; other.beam_deg=NAN; baseline(p.corners,&other,1000);
    other=p; other.samples_hz=INFINITY; baseline(p.corners,&other,1000);
    other=p; other.bands[1].depth_m=0; baseline(p.corners,&other,1000);
    other=p; other.bands[0].quality=.49f; baseline(p.corners,&other,1000);
    other=p; other.bands[0].quality=NAN; baseline(p.corners,&other,1000);
    other=p; other.missed_fraction[1]=1.1f; baseline(p.corners,&other,1000);
    other=p; other.band_count=0; baseline(p.corners,&other,1000);
}
static void coverage(void) {
    SmartScanProfile p=survey(40,20);
    assert(build(&p) && state.adaptive && plan.active && !plan.index);
    assert(plan.count==12 && state.length_m<500 && state.length_m>200);
    assert(state.survey_seconds>150 && state.survey_seconds<300);
    float nominal_time=state.survey_seconds;
    assert(state.min_step_m>=3.4f && state.max_step_m<=5.01f);
    assert(state.coverage_shortfall_m>0 && state.speed_cm_s[0]<state.speed_cm_s[5]);
    float length=0;
    for(unsigned i=0;i<plan.count;++i) {
        float n,e;
        Nav_Offset(origin,plan.route[i],&n,&e);
        assert(n>1.7f && n<38.3f && e>=0 && e<20.02f);
        if(i) length+=Nav_Distance(plan.route[i-1],plan.route[i]);
        if(i&1) {
            float n0,e0;
            Nav_Offset(origin,plan.route[i-1],&n0,&e0);
            assert(fabsf(e0-e)<.02f && ((i&2)?n<n0:n>n0));
        } else if(i) assert(Nav_Distance(plan.route[i-1],plan.route[i])>=3.4f);
    }
    assert(fabsf(length-state.length_m)<.01f);
    float shallow=Nav_Distance(plan.route[1],plan.route[2]);
    float deep=Nav_Distance(plan.route[9],plan.route[10]);
    assert(shallow<deep);
    p.samples_hz=.25f;
    assert(build(&p) && state.speed_cm_s[0]<50 && state.speed_cm_s[5]>100);
    assert(state.survey_seconds>nominal_time);
    p.band_count=1; p.bands[0]=(SmartScanBand){10,1};
    assert(build(&p) && state.coverage_shortfall_m<.01f && plan.count<=12);
    uint16_t wide=plan.count;
    p.beam_deg=10;
    assert(build(&p) && plan.count>=wide && state.coverage_shortfall_m>0);
    p=survey(40,20);
    p.bands[0]=p.bands[1];
    p.missed_fraction[1]=.9f;
    assert(build(&p));
    assert(Nav_Distance(plan.route[1],plan.route[2])>
           Nav_Distance(plan.route[plan.count-3],plan.route[plan.count-2]));
    cfg.leg_timeout_ms=10000;
    assert(!build(&p));
    AP_SettingsDefault(&cfg);
    p=survey(40,-20); /* reverse winding, non-rectangular sector */
    p.corners[2]=Nav_Project(origin,43,-20);
    assert(build(&p) && state.adaptive && plan.count<=SCAN_MAX_POINTS);
    p=survey(40,20);
    p.max_length_m=100;
    assert(!build(&p) && !plan.active);
    p=survey(40,20);
    p.turn_radius_m=10;
    assert(!build(&p));
    p=survey(40,20);
    p.turn_radius_m=NAN;
    assert(!build(&p));
    p=survey(4,20);
    assert(!build(&p)); /* overlapping arrival disks after trimming ends */
    p=survey(40,2);
    p.corners[3]=Nav_Project(origin,20,2);
    p.corners[2]=Nav_Project(origin,60,2);
    assert(!build(&p)); /* long sides but insufficient perpendicular room */
    p=survey(40,400);
    assert(!build(&p)); /* 128-point bound */
    p=survey(40,300);
    p.band_count=SMART_SCAN_BANDS;
    p.max_length_m=5000;
    for(unsigned i=0;i<p.band_count;++i) p.bands[i]=(SmartScanBand){2,1};
    assert(build(&p) && plan.count==SCAN_MAX_POINTS && state.adaptive);
    assert(state.speed_cm_s[SCAN_MAX_POINTS/2-1]>0 && state.coverage_shortfall_m>0);
    p=survey(40,20);
    p.corners[0]=(NavPoint){500000000,1799999980};
    p.corners[1]=Nav_Project(p.corners[0],40,0);
    p.corners[2]=Nav_Project(p.corners[0],40,20);
    p.corners[3]=Nav_Project(p.corners[0],0,20);
    assert(build(&p) && state.length_m>200 && state.length_m<500);
    assert(plan.route[0].lon_e7>0 && plan.route[plan.count-1].lon_e7<0);
    p=survey(40,20);
    p.corners[1]=p.corners[3];
    assert(!build(&p)); /* malformed perimeter */
}
static GPS_Data sample(uint32_t time,uint32_t sequence,float speed) {
    return (GPS_Data){.latitude_e7=origin.lat_e7,.longitude_e7=origin.lon_e7,
        .valid=1,.fix_quality=1,.motion_valid=1,.satellites=10,.hdop=.8f,
        .speed_mps=speed,.rmc_ms=time,.gga_ms=time,.last_new_fix_ms=time,
        .epoch_tracked=1,.fix_sequence=sequence};
}
static float throttle(GPS_Data g) {
    return SmartScan_Throttle(&state,&plan,&cfg,&g,g.rmc_ms);
}
static void feedback(void) {
    SmartScanProfile p=survey(40,20);
    assert(build(&p));
    GPS_Data g=sample(UINT32_MAX-100,UINT32_MAX,1.6f);
    assert(throttle(g)==cfg.scan_fraction); /* transit */
    plan.index=1;
    float a=throttle(g);
    assert(a>=.05f && a<cfg.scan_fraction);
    g.speed_mps=0;
    assert(throttle(g)==a);
    g=sample(399,UINT32_MAX,0); /* changed arrival time only */
    assert(throttle(g)==a);
    g=sample(399,0,1.6f);
    float b=throttle(g);
    assert(b<a); /* one new epoch across tick and sequence wrap */
    assert(throttle(sample(350,UINT32_MAX,0))==b); /* old epoch */
    g=sample(899,1,.3f);
    assert(throttle(g)>b);
    for(unsigned i=2;i<100;++i) {
        g=sample(399+i*500,i,4);
        float f=throttle(g);
        assert(f>=.05f && f<=cfg.scan_fraction);
    }
    assert(throttle(g)==.05f);
    assert(SmartScan_Throttle(&state,&plan,&cfg,&g,g.rmc_ms+2000)==cfg.scan_fraction);
    assert(!state.controlling);
    assert(throttle(sample(60000,100,NAN))==cfg.scan_fraction);
    g=sample(61000,101,2);
    g.motion_valid=0;
    assert(throttle(g)==cfg.scan_fraction);
    g.motion_valid=1;
    plan.index=2; /* connector */
    assert(throttle(g)==cfg.scan_fraction && !state.controlling);
    plan.index=3;
    assert(throttle(g)<cfg.scan_fraction && state.controlling);
    plan.active=0;
    assert(throttle(g)==cfg.scan_fraction && !state.controlling);
    p.band_count=0;
    assert(build(&p));
    plan.index=1;
    assert(throttle(g)==cfg.scan_fraction);
}
/* Synthetic comparison on the same rectangular sector. Estimate gaps on
   the central transect only. This is not a measurement of echo quality. */
typedef struct { unsigned gaps, overlaps; float length, seconds, speed_error; } SurveyStats;
static SurveyStats measure(const ScanPlan *route,const SmartScanProfile *p,int adaptive) {
    SurveyStats stats={0};
    float east[SCAN_MAX_POINTS/2];
    for(unsigned i=0;i<route->count;++i) {
        if(i) stats.length+=Nav_Distance(route->route[i-1],route->route[i]);
        if(i&1) continue;
        float north;
        Nav_Offset(origin,route->route[i],&north,&east[i/2]);
        float v=adaptive?state.speed_cm_s[i/2]*.01f:p->max_speed_mps;
        stats.seconds+=Nav_Distance(route->route[i],route->route[i+1])/v;
    }
    for(unsigned i=0;i<1980;++i) {
        float x=(i+.5f)*.01f;
        SmartScanBand b=p->bands[x>=9.9f];
        float radius=b.depth_m*tanf(p->beam_deg*.00872664626f)*b.quality;
        unsigned hits=0;
        for(unsigned j=0;j<route->count/2;++j) hits+=fabsf(x-east[j])<=radius;
        stats.gaps+=!hits;
        stats.overlaps+=hits>1;
    }
    /* Same first-order motor on the first pass, starting at cruise. */
    float speed=1.2f;
    for(unsigned i=0;i<100;++i) {
        float fraction=adaptive?throttle(sample(1000+200*i,i+1,speed)):cfg.scan_fraction;
        speed+=.2f*(6*fraction-speed);
        stats.speed_error+=fabsf(speed-state.speed_cm_s[0]*.01f)/100;
    }
    printf("%s: %u passes, %.1f m, %.1f s on passes, gaps %.2f m, overlap %.2f m, speed MAE %.3f m/s\n",
        adaptive?"Smart Scan":"Fixed scan",route->count/2,stats.length,stats.seconds,
        stats.gaps*.01f,stats.overlaps*.01f,stats.speed_error);
    return stats;
}
static void compare(void) {
    SmartScanProfile p=survey(40,19.8f);
    ScanPlan fixed;
    assert(Scan_Build(&fixed,p.corners,cfg.scan_spacing_m,cfg.max_mission_distance_m));
    assert(build(&p) && state.adaptive);
    plan.index=1;
    SurveyStats base=measure(&fixed,&p,0),smart=measure(&plan,&p,1);
    assert(smart.gaps<base.gaps && smart.speed_error<base.speed_error);
    assert(smart.length<=p.max_length_m && fabsf(smart.seconds-state.survey_seconds)<.01f);
}
int main(void) {
    AP_SettingsDefault(&cfg);
    missing_data();
    coverage();
    feedback();
    compare();
    puts("smart scan: fallback, sector, footprint, turn clearance, budget, GPS feedback PASS");
    return 0;
}
