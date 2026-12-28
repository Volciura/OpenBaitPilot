#include "approach.h"
#include <math.h>

#define RAD .017453292519943295f
/* Provisional envelope about the antenna. Use a full hull length in every
   direction until antenna, beam, propeller and hopper offsets are surveyed. */
#define HULL_M .8f

typedef AP_LinePoint XY;
static XY delta(XY a,XY b) { return (XY){a.north-b.north,a.east-b.east}; }
static XY offset(NavPoint origin,NavPoint point) {
    XY p;
    Nav_Offset(origin,point,&p.north,&p.east);
    return p;
}
static XY unit(float heading) { return (XY){cosf(heading*RAD),sinf(heading*RAD)}; }
static XY shift(XY p,XY v,float d) { return (XY){p.north+v.north*d,p.east+v.east*d}; }
static float dot(XY a,XY b) { return a.north*b.north+a.east*b.east; }
static float cross(XY a,XY b) { return a.north*b.east-a.east*b.north; }
static float length(XY a) { return sqrtf(dot(a,a)); }
static int valid_heading(float h) { return isfinite(h) && h>=0 && h<360; }

int Approach_Plan(AP_ApproachPlan *p,NavPoint start,NavPoint goal,
    ApproachSide side,float radius_m,float margin_m) {
    if(!p || !Nav_PointValid(start) || !Nav_PointValid(goal) ||
       (side!=APPROACH_RIGHT && side!=APPROACH_LEFT) ||
       !isfinite(radius_m) || !isfinite(margin_m) || margin_m<0 ||
       radius_m<=HULL_M+margin_m) return 0;
    float distance=Nav_Distance(start,goal);
    if(distance<3*radius_m || distance>5000.1f) return 0;

    /* In the inbound frame, shift the centre toward the selected side.
       The tangent at the unchanged goal points slightly back into open
       water. Its angle depends on the envelope and calibrated radius. */
    int turn=side==APPROACH_RIGHT?-1:1;
    float bearing=Nav_Bearing(start,goal);
    float inset=fminf(.4f*radius_m,HULL_M+margin_m);
    float angle=asinf(inset/radius_m)/RAD;
    float forward=distance-radius_m*cosf(angle*RAD);
    float to_center=hypotf(forward,inset);
    float entry=Nav_Wrap360(bearing-turn*(atan2f(inset,forward)+asinf(radius_m/to_center))/RAD);
    float straight=sqrtf(to_center*to_center-radius_m*radius_m);
    float final=Nav_Wrap360(bearing+turn*(90+angle));
    float sweep=turn*Nav_Wrap180(final-entry);
    if(sweep<=0 || sweep>165) return 0;
    /* centre->goal is bearing+turn*angle */
    XY ctr=unit(bearing+turn*angle+180);
    XY dir=unit(entry);
    NavPoint center=Nav_Project(goal,radius_m*ctr.north,radius_m*ctr.east);
    NavPoint tangent=Nav_Project(start,straight*dir.north,straight*dir.east);
    if(!Nav_PointValid(center) || !Nav_PointValid(tangent)) return 0;
    *p=(AP_ApproachPlan){.start=start,.goal=goal,.center=center,.tangent=tangent,
        .radius_m=radius_m,.margin_m=margin_m,.length_m=straight+radius_m*sweep*RAD,
        .sweep_deg=sweep,.entry_deg=entry,.final_deg=final,.track_deg=entry,.turn=turn};
    return 1;
}

int Approach_Inside(const AP_ApproachPlan *p,NavPoint home,float limit_m) {
    if(!p || !p->turn || !Nav_PointValid(home) || !isfinite(limit_m)) return 0;
    /* A disk is convex. The two endpoints bound the initial segment,
       and the entire turning circle is a conservative bound on the arc. */
    float limit=limit_m-HULL_M-p->margin_m;
    return Nav_Distance(home,p->start)<=limit && Nav_Distance(home,p->tangent)<=limit &&
        Nav_Distance(home,p->goal)<=limit && Nav_Distance(home,p->center)+p->radius_m<=limit;
}

AP_ApproachStatus Approach_Update(AP_ApproachPlan *p,NavPoint here,float heading_deg,
    float arrival_radius_m,float *desired_deg,float *cross_track_m,float *remaining_m) {
    if(!p || !p->turn || !Nav_PointValid(here) || !valid_heading(heading_deg) ||
       !desired_deg || !cross_track_m || !remaining_m || !isfinite(arrival_radius_m) ||
       arrival_radius_m<=0 || arrival_radius_m>=p->radius_m) return APPROACH_UNSAFE;
    float r=p->radius_m;
    XY relative=offset(p->tangent,here),dir=unit(p->entry_deg);
    float along=dot(relative,dir);
    AP_ApproachStatus result=APPROACH_FOLLOW;
    if(!p->arc && along<-.02f) {
        p->track_deg=p->entry_deg;
        *remaining_m=r*p->sweep_deg*RAD-along;
        *cross_track_m=cross(dir,relative);
    } else {
        XY radial=offset(p->center,here);
        float radius=length(radial);
        float tangent=Nav_Wrap360(atan2f(radial.east,radial.north)/RAD+p->turn*90);
        float angle=p->turn*Nav_Wrap180(tangent-p->entry_deg);
        float error=r-radius;
        /* Reject shortcuts through the circle, missed turns and excessive
           backtracking. A small amount of wander at the tangent is normal. */
        if(fabsf(error)>.5f*r || angle<p->progress_deg-25 ||
           angle>p->progress_deg+65 || angle>p->sweep_deg+25) return APPROACH_UNSAFE;
        p->arc=1;
        p->progress_deg=fmaxf(p->progress_deg,angle);
        p->track_deg=tangent;
        *cross_track_m=p->turn*error;
        float remaining=r*(p->sweep_deg-angle)*RAD;
        *remaining_m=fmaxf(0,remaining);
        float distance=Nav_Distance(here,p->goal);
        /* Do not count a jump from the inbound leg straight into the
           arrival circle. Observe a real turn outside that circle first. */
        if(angle>=.2f*p->sweep_deg && angle<=.8f*p->sweep_deg &&
           distance>arrival_radius_m && fabsf(Nav_Wrap180(heading_deg-tangent))<=45)
            p->observed=1;
        if(remaining < -arrival_radius_m) return APPROACH_UNSAFE;
        if(p->observed && distance<=arrival_radius_m && angle>=.8f*p->sweep_deg &&
           fabsf(Nav_Wrap180(heading_deg-p->final_deg))<=25) result=APPROACH_READY;
    }
    float lookahead=Nav_Clamp(.65f*r,1,5);
    *desired_deg=Nav_Wrap360(p->track_deg-
        Nav_Clamp(atan2f(*cross_track_m,lookahead)/RAD,-35,35));
    return result;
}

static float point_distance(XY p,XY a,XY b) {
    XY d=delta(b,a);
    float dd=dot(d,d);
    float t=dd>0?Nav_Clamp(dot(delta(p,a),d)/dd,0,1):0;
    return length(delta(p,shift(a,d,t)));
}

/* Remove the vertex that adds the least worst-case uncertainty. The old
   chords are inside the new chord's capsule, enlarged by the distance of
   the removed point. Keep that error, including earlier simplifications. */
static void simplify(AP_LineGuard *s) {
    unsigned best=1;
    float cost=INFINITY;
    for(unsigned i=1;i+1<s->count;++i) {
        AP_LineVertex *v=&s->track[i];
        float e=point_distance(v->point,v[-1].point,v[1].point)
            +fmaxf(v->error_m,v[1].error_m);
        if(e<cost) { cost=e; best=i; }
    }
    s->track[best+1].error_m=cost;
    for(unsigned i=best;i+1<s->count;++i) s->track[i]=s->track[i+1];
    --s->count;
}

void LineGuard_Begin(AP_LineGuard *s,const GPS_Data *g,NavPoint angler,
    int angler_known,float margin_m) {
    *s=(AP_LineGuard){.recording=1,.angler=angler,.margin_m=margin_m,
        .angler_known=angler_known && Nav_PointValid(angler)};
    if(!g || !g->valid || !Nav_PointValid(Nav_Position(g)) ||
       !isfinite(margin_m) || margin_m<0) { s->uncertain=1; return; }
    s->origin=Nav_Position(g);
    s->sequence=GPS_FixSequence(g);
    s->count=1;
}
void LineGuard_Record(AP_LineGuard *s,const GPS_Data *g) {
    if(!s->recording || s->uncertain) return;
    if(!s->count || s->count>AP_LINE_CAPACITY ||
       !g || !g->valid || !Nav_PointValid(Nav_Position(g))) { s->uncertain=1; return; }
    uint32_t seq=GPS_FixSequence(g),step=seq-s->sequence;
    if(!step) return;
    if(step>INT32_MAX) { s->uncertain=1; return; }
    s->sequence=seq;
    XY v=offset(s->origin,Nav_Position(g));
    if(length(delta(v,s->track[s->count-1].point))==0) return;
    if(s->count==AP_LINE_CAPACITY) simplify(s);
    s->track[s->count++]=(AP_LineVertex){v,0};
}
void LineGuard_Drop(AP_LineGuard *s,const GPS_Data *g) {
    if(!s->recording) return;
    LineGuard_Record(s,g);
    s->recording=0;
    s->active=1;
    if(!s->uncertain) {
        s->drop=Nav_Position(g);
        if(length(delta(offset(s->origin,s->drop),s->track[s->count-1].point))>0)
            s->uncertain=1;
    }
}

/* Direct return only. Test the whole swept segment against each capsule.
   Include all directions of the hull/propeller in its width. Shared end
   regions allow a diverging departure or a converging arrival, never a
   crossing, an overlapping leg or a return retracing the fishing line. */
typedef struct {
    XY start, end, course, bow, stern, drop, motion, predicted;
    float width, motion_m;
} ReturnPath;
static int crosses(XY a,XY b,XY c,XY d) {
    XY ab=delta(b,a),cd=delta(d,c);
    float det=cross(ab,cd);
    if(fabsf(det)<1e-6f) return 0;
    float t=cross(delta(c,a),cd)/det;
    float u=cross(delta(c,a),ab)/det;
    return t>0 && t<1 && u>=0 && u<=1;
}
static int near_edge(XY p,XY q,XY a,XY b,float width) {
    return crosses(p,q,a,b) ||
        point_distance(p,a,b)<=width || point_distance(q,a,b)<=width ||
        point_distance(a,p,q)<=width || point_distance(b,p,q)<=width;
}

/* A shared endpoint can touch the hull axis, not an entire corridor around
   that endpoint. Trim 3 cm for E7 rounding only on the actual terminal
   edges. Include collinear overlaps and contact at the propeller itself. */
static int hull_intersects(const ReturnPath *r,XY a,XY b,XY source,int leaving,int arriving) {
    XY edge=delta(b,a);
    float len=length(edge);
    float from=(arriving && a.north==source.north && a.east==source.east)?.03f:0;
    float to=(leaving && b.north==r->drop.north && b.east==r->drop.east)?.03f:0;
    if(len<=from+to) return 0;
    return near_edge(r->stern,r->bow,shift(a,edge,from/len),shift(b,edge,-to/len),.001f);
}

static int motion_risk(const ReturnPath *r,XY a,XY b,XY source,float width,
    int leaving,int arriving) {
    if(!r->motion_m || !near_edge(r->start,r->predicted,a,b,width)) return 0;
    if(crosses(r->start,r->predicted,a,b)) return 1;
    XY edge=delta(b,a);
    if(leaving) {
        /* Permit a short, diverging prediction inside the shared capsule.
           Measure lateral separation from the line, so extra collinear
           samples do not change the test. Never re-enter from outside. */
        float side=cross(edge,delta(r->start,a));
        return point_distance(r->start,a,b)>width ||
            side*cross(edge,r->motion)<-.001f*dot(edge,edge) ||
            dot(delta(r->start,r->drop),r->motion)<-.001f ||
            dot(r->motion,edge)<-.93f*length(edge);
    }
    /* The intended terminal approach may converge on the same endpoint.
       An unrelated projected endpoint may not create its own exception. */
    if(arriving && length(delta(r->predicted,source))<3*r->width &&
       dot(r->motion,r->course)>.94f && fabsf(cross(r->motion,edge))>.35f*length(edge))
        return 0;
    return 1;
}

static int dangerous(const ReturnPath *r,XY a,XY b,float error,XY source,
    int first,int last) {
    float width=r->width+error;
    float zone=3*r->width;
    float start_distance=length(delta(r->start,r->drop));
    float finish_distance=length(delta(r->end,source));
    int leaving=last && start_distance<zone;
    int arriving=first && finish_distance<r->width;
    if(motion_risk(r,a,b,source,width,leaving,arriving)) return 1;
    if(!leaving && !arriving) {
        return near_edge(r->start,r->end,a,b,width) ||
            near_edge(r->stern,r->bow,a,b,width-HULL_M);
    }
    if(crosses(r->start,r->end,a,b)) return 1;
    if(hull_intersects(r,a,b,source,leaving,arriving)) return 1;
    /* Trim only inside the shared neighbourhood. No waiver for driving
       back through the drop after drifting, or steering back up the track. */
    XY p=r->start,q=r->end;
    if(leaving) {
        if(dot(delta(p,r->drop),r->course)<-.05f) return 1;
        if(dot(delta(r->bow,p),delta(a,b))>.85f*HULL_M*length(delta(a,b))) return 1;
        p=shift(p,r->course,zone-start_distance);
    }
    if(arriving) q=shift(q,r->course,-(zone-finish_distance));
    if(dot(delta(q,p),r->course)<=0) {
        if(leaving || !arriving) return 1;
        /* Within the terminal region there must still be angular separation. */
        XY edge=delta(b,a);
        return fabsf(cross(r->course,edge))<=.35f*length(edge);
    }
    return near_edge(p,q,a,b,width);
}

static AP_LineStatus check_route(const AP_LineGuard *s,NavPoint here,
    float heading_deg,NavPoint destination,XY motion,float motion_m) {
    if(!s || !s->active || s->uncertain || !s->angler_known || s->count<2 ||
       s->count>AP_LINE_CAPACITY || !Nav_PointValid(here) || !Nav_PointValid(destination) ||
       !valid_heading(heading_deg)) return LINE_UNKNOWN;
    XY a=offset(s->origin,here),b=offset(s->origin,destination);
    XY angler=offset(s->origin,s->angler),drop=s->track[s->count-1].point;
    float distance=length(delta(b,a)),width=HULL_M+s->margin_m;
    if(distance<.01f || length(delta(drop,angler))<=2*width) return LINE_UNKNOWN;
    XY forward=unit(heading_deg);
    ReturnPath path={.start=a,.end=b,.course=shift((XY){0,0},delta(b,a),1/distance),
        .bow=shift(a,forward,HULL_M),.stern=shift(a,forward,-HULL_M),
        .drop=drop,.width=width,.motion=motion,.motion_m=motion_m,
        .predicted=shift(a,motion,motion_m)};
    if(dangerous(&path,angler,drop,0,angler,1,1)) return LINE_RISK;
    /* Only the contiguous prefix/suffix that physically shares an end
       can be trimmed. Earlier loops through the drop remain hazards. */
    unsigned last=s->count-1;
    while(last>1 && length(delta(s->track[last-1].point,drop))<3*width) --last;
    int first=1;
    for(unsigned i=1;i<s->count;++i) {
        const AP_LineVertex *v=&s->track[i];
        if(dangerous(&path,v[-1].point,v->point,v->error_m,s->track[0].point,
                     first,i>=last))
            return LINE_RISK;
        if(length(v->point)>=3*width) first=0;
    }
    return LINE_CLEAR;
}

AP_LineStatus LineGuard_Check(const AP_LineGuard *s,NavPoint here,
    float heading_deg,NavPoint destination) {
    return check_route(s,here,heading_deg,destination,(XY){0,0},0);
}

AP_LineStatus LineGuard_CheckMotion(const AP_LineGuard *s,const GPS_Data *g,
    float heading_deg,NavPoint destination,const AP_Settings *c,uint32_t now) {
    if(!g) return LINE_UNKNOWN;
    if(!c || !Nav_GpsValid(g,c,now) || !g->course_valid || !valid_heading(g->course_deg) ||
       g->speed_mps<c->min_gps_speed_mps)
        return LineGuard_Check(s,Nav_Position(g),heading_deg,destination);
    float horizon_s=1.f+(now-GPS_FixTime(g))*.001f;
    return check_route(s,Nav_Position(g),heading_deg,destination,
        unit(g->course_deg),g->speed_mps*horizon_s);
}
