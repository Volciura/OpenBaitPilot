#include "smart_scan.h"
#include <math.h>
#include <string.h>

/* Provisional survey policy for a single downward beam. The footprint is
   geometric, not evidence that the entire swath returned a usable echo. */
#define HALF_DEG_RAD .00872664626f
#define CROSS_STEP .70f
#define ALONG_STEP .50f
#define COORD_MARGIN_M .03f /* rounding of two E7 coordinates */

static int usable(const SmartScanProfile *p,const NavPoint corners[4],uint32_t now) {
    if(!p || !p->band_count || p->band_count>SMART_SCAN_BANDS ||
       (uint32_t)(now-p->timestamp_ms)>SMART_SCAN_PROFILE_AGE_MS ||
       !(p->beam_deg>=1 && p->beam_deg<=150) ||
       !(p->samples_hz>=.1f && p->samples_hz<=500)) return 0;
    for(unsigned i=0;i<4;++i)
        if(corners[i].lat_e7!=p->corners[i].lat_e7 ||
           corners[i].lon_e7!=p->corners[i].lon_e7) return 0;
    for(unsigned i=0;i<p->band_count;++i) {
        SmartScanBand b=p->bands[i];
        if(!(b.quality>=.5f && b.quality<=1 && b.depth_m>=.1f && b.depth_m<=1000) ||
           !(p->missed_fraction[i]>=0 && p->missed_fraction[i]<=1)) return 0;
    }
    return 1;
}

typedef struct { float n,e; } Vec;
static Vec sub(Vec a,Vec b) { return (Vec){a.n-b.n,a.e-b.e}; }
static Vec offset(Vec p,Vec d,float t) { return (Vec){p.n+t*d.n,p.e+t*d.e}; }
static float length(Vec a) { return hypotf(a.n,a.e); }
static float area(Vec a,Vec b) { return fabsf(a.n*b.e-a.e*b.n); }

/* Invert the integral of requested passes per metre. This gives more rows
   to shallow strips without forcing a waypoint at every strip boundary. */
static float position(float amount,const float demand[],unsigned count) {
    for(unsigned i=0;i<count;++i) {
        if(amount<=demand[i]) return (i+amount/demand[i])/count;
        amount-=demand[i];
    }
    return 1;
}

static int adaptive(ScanPlan *plan,SmartScan *s,const NavPoint corners[4],
    const AP_Settings *c,const SmartScanProfile *p) {
    if(!(p->max_speed_mps>=.1f && p->max_speed_mps<=c->max_speed_mps) ||
       !(p->turn_radius_m>0 && p->turn_radius_m<c->max_mission_distance_m) ||
       !isfinite(p->max_length_m) || p->max_length_m<=0) return 0;
    Vec q[4];
    for(unsigned i=0;i<4;++i) Nav_Offset(corners[0],corners[i],&q[i].n,&q[i].e);
    Vec left=sub(q[3],q[0]),right=sub(q[2],q[1]);
    Vec first=sub(q[1],q[0]),last=sub(q[2],q[3]);
    float width=fmaxf(length(left),length(right));
    /* For a convex sector every pass vector interpolates between first
       and last. Its projection normal to the side edges is bounded using
       the four corner cross products. A long sloping edge alone does not
       imply room to turn. Reserve both arrival disks and the turn envelope. */
    float min_area=fminf(fminf(area(first,left),area(last,left)),
                         fminf(area(first,right),area(last,right)));
    float across=min_area/fmaxf(length(first),length(last));
    float clearance=c->arrival_radius_m+p->turn_radius_m+COORD_MARGIN_M;
    if(across<2*clearance) return 0;
    float min_t=2*clearance/across;
    float max_t=fminf(1,c->scan_spacing_m/width);
    unsigned feasible=(unsigned)floorf(1/min_t);
    if(feasible>SCAN_MAX_POINTS/2U-1U) feasible=SCAN_MAX_POINTS/2U-1U;
    if(feasible*max_t<1-1e-6f) return 0;

    float beam=2*tanf(p->beam_deg*HALF_DEG_RAD);
    float demand[SMART_SCAN_BANDS],step[SMART_SCAN_BANDS],total=0;
    uint16_t speed[SMART_SCAN_BANDS];
    for(unsigned i=0;i<p->band_count;++i) {
        SmartScanBand b=p->bands[i];
        float diameter=beam*b.depth_m;
        /* Spend at most twice the density on a previously undersampled
           strip. Do not add an unvalidated pass to a running mission. */
        step[i]=fminf(c->scan_spacing_m,diameter*CROSS_STEP*b.quality)/(1+p->missed_fraction[i]);
        demand[i]=width/(p->band_count*step[i]);
        total+=demand[i];
        float v=b.quality*fminf(p->max_speed_mps,diameter*ALONG_STEP*p->samples_hz);
        speed[i]=(uint16_t)floorf(v*100);
        if(speed[i]<10 || speed[i]*.01f*c->progress_timeout_ms*.001f<=c->progress_min_m) return 0;
    }
    /* Prefer a predicted coverage shortfall over removing turn clearance.
       Never coarsen beyond the configured maximum step. */
    unsigned intervals=(unsigned)fminf(ceilf(total),(float)feasible);
    float prev=0;
    s->min_step_m=width;
    for(unsigned row=0;row<=intervals;++row) {
        float t=0;
        if(row) {
            unsigned left_to_go=intervals-row;
            float lo=fmaxf(prev+min_t,1-left_to_go*max_t);
            float hi=fminf(prev+max_t,1-left_to_go*min_t);
            if(lo>hi+1e-5f) return 0;
            t=left_to_go?Nav_Clamp(position(total*row/intervals,demand,p->band_count),lo,hi):1;
            float gap=(t-prev)*width;
            s->min_step_m=fminf(gap,s->min_step_m);
            s->max_step_m=fmaxf(gap,s->max_step_m);
            for(unsigned i=0;i<p->band_count;++i) {
                if(t*p->band_count<=i || prev*p->band_count>=i+1) continue;
                s->coverage_shortfall_m=fmaxf(s->coverage_shortfall_m,gap-step[i]);
            }
        }
        /* Trim each end normal to its own side. Corners are the requested
           sector, not a map of obstacles or a guarantee about swept hull. */
        Vec a=offset(q[0],left,t),b=offset(q[1],right,t),line=sub(b,a);
        float in=clearance*length(left)/area(line,left);
        float out=clearance*length(right)/area(line,right);
        if((1-in-out)*length(line)<=2*c->arrival_radius_m+COORD_MARGIN_M) return 0;
        Vec start=offset(a,line,in),end=offset(b,line,-out);
        plan->route[2*row+(row&1)]=Nav_Project(corners[0],start.n,start.e);
        plan->route[2*row+1-(row&1)]=Nav_Project(corners[0],end.n,end.e);
        /* On a shared boundary use the lower of the two targets. */
        uint16_t target=UINT16_MAX;
        for(unsigned i=0;i<p->band_count;++i)
            if(t*p->band_count>=i && t*p->band_count<=i+1 && speed[i]<target) target=speed[i];
        s->speed_cm_s[row]=target;
        prev=t;
    }
    plan->count=(uint16_t)(2*(intervals+1));
    for(unsigned i=1;i<plan->count;++i) {
        if(!Nav_PointValid(plan->route[i])) return 0;
        float distance=Nav_Distance(plan->route[i-1],plan->route[i]);
        s->length_m+=distance;
        if(i&1) {
            float seconds=distance*100/s->speed_cm_s[i/2];
            if(seconds*1000>=c->leg_timeout_ms) return 0;
            s->survey_seconds+=seconds;
        }
    }
    if(!Nav_PointValid(plan->route[0]) || s->length_m>p->max_length_m) return 0;
    s->adaptive=1;
    return 1;
}

int SmartScan_Build(ScanPlan *plan,SmartScan *s,const NavPoint corners[4],
    const AP_Settings *c,const SmartScanProfile *p,uint32_t now) {
    if(!plan || !s || !corners || !c || !AP_SettingsValid(c)) return 0;
    /* Reuse the existing perimeter, convexity, extent and capacity checks. */
    if(!Scan_Build(plan,corners,c->scan_spacing_m,c->max_mission_distance_m)) return 0;
    memset(s,0,sizeof(*s));
    if(!usable(p,corners,now)) return 1;
    if(adaptive(plan,s,corners,c,p)) return 1;
    plan->active=0;
    return 0;
}

float SmartScan_Throttle(SmartScan *s,const ScanPlan *plan,
    const AP_Settings *c,const GPS_Data *g,uint32_t now) {
    float limit=c->scan_fraction;
    if(!s->adaptive || !plan->active || !(plan->index&1) ||
       plan->index>=plan->count || plan->index>=SCAN_MAX_POINTS ||
       !s->speed_cm_s[plan->index/2] || !g || !Nav_GpsValid(g,c,now)) {
        s->controlling=0;
        return limit;
    }
    limit=fminf(limit,c->cruise_fraction);
    uint32_t seq=GPS_FixSequence(g),ms=GPS_FixTime(g);
    uint32_t elapsed=ms-s->fix_ms;
    int continuing=s->controlling && s->leg==plan->index;
    if(continuing && (seq==s->fix_sequence || ms==s->fix_ms ||
       (int32_t)(seq-s->fix_sequence)<0 || (int32_t)elapsed<0))
        return Nav_Clamp(s->fraction,.05f,limit);
    float target=s->speed_cm_s[plan->index/2]*.01f;
    float error=Nav_Clamp((target-g->speed_mps)/target,-2,1);
    /* Incremental PI with bounded state. Only a new valid measurement
       integrates. Never carry an old correction through a turn or outage. */
    if(!continuing || elapsed>c->gps_max_age_ms) {
        s->fraction=limit;
        s->last_error=0;
        elapsed=0;
    }
    float trim=.30f*(error-s->last_error)+.10f*error*elapsed*.001f;
    s->fraction=Nav_Clamp(s->fraction+trim*limit,.05f,limit);
    s->last_error=error;
    s->fix_ms=ms;
    s->fix_sequence=seq;
    s->leg=plan->index;
    s->controlling=1;
    return s->fraction;
}
