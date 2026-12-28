#include "approach.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#define RAD .017453292519943295f

static const NavPoint origin={500000000,300000000};
static NavPoint at(float n,float e) { return Nav_Project(origin,n,e); }
static GPS_Data fix(float n,float e,uint32_t seq) {
    NavPoint p=at(n,e);
    return (GPS_Data){.latitude_e7=p.lat_e7,.longitude_e7=p.lon_e7,
        .epoch_tracked=1,.fix_sequence=seq,.valid=1};
}
static NavPoint sample(const AP_ApproachPlan *p,float u,float *heading) {
    *heading=Nav_Wrap360(p->entry_deg+p->turn*u*p->sweep_deg);
    float radial=(*heading-p->turn*90)*RAD;
    return Nav_Project(p->center,p->radius_m*cosf(radial),p->radius_m*sinf(radial));
}
static AP_ApproachStatus follow(AP_ApproachPlan *p,NavPoint position,float heading) {
    float desired,cross,remaining;
    return Approach_Update(p,position,heading,1,&desired,&cross,&remaining);
}
static void curves(void) {
    AP_ApproachPlan p;
    for(unsigned side=APPROACH_RIGHT;side<=APPROACH_LEFT;++side)
    for(unsigned deg=0;deg<360;deg+=15)
    for(int radius=3;radius<=9;radius+=3) {
        float n=cosf(deg*RAD),e=sinf(deg*RAD);
        NavPoint target=at(50*n,50*e);
        assert(Approach_Plan(&p,origin,target,(ApproachSide)side,radius,.7f));
        assert(Approach_Inside(&p,origin,60) && !Approach_Inside(&p,origin,51));
        float tn,te;
        Nav_Offset(origin,p.tangent,&tn,&te);
        assert((side==APPROACH_RIGHT?1:-1)*(te*n-tn*e)>0);
        assert((side==APPROACH_RIGHT?-1:1)==p.turn);
        assert(hypotf(tn,te)<50 && p.length_m>50);
        assert(fabsf(Nav_Distance(p.center,p.tangent)-radius)<.02f);
        assert(fabsf(Nav_Distance(p.center,target)-radius)<.02f);
        assert(follow(&p,origin,p.entry_deg)==APPROACH_FOLLOW);
        assert(follow(&p,p.tangent,p.entry_deg)==APPROACH_FOLLOW && p.arc);
        float left=p.length_m;
        for(int i=1;i<=10;++i) {
            float heading,desired,cross,remaining;
            NavPoint q=sample(&p,i*.1f,&heading);
            AP_ApproachStatus status=Approach_Update(&p,q,heading,1,&desired,&cross,&remaining);
            assert(status!=APPROACH_UNSAFE && remaining<left);
            assert(fabsf(cross)<.02f && fabsf(Nav_Wrap180(desired-heading))<1);
            if(i==10) assert(status==APPROACH_READY && Nav_Distance(q,target)<.02f);
            if(Nav_Distance(q,target)>1) assert(status==APPROACH_FOLLOW);
            left=remaining;
        }
    }
    NavPoint goal=at(50,0);
    assert(!Approach_Plan(&p,origin,goal,APPROACH_STRAIGHT,5,1));
    assert(!Approach_Plan(&p,origin,at(10,0),APPROACH_RIGHT,5,1));
    assert(!Approach_Plan(&p,origin,goal,APPROACH_RIGHT,5,NAN));
    assert(!Approach_Plan(&p,origin,goal,APPROACH_RIGHT,5,5));
    assert(Approach_Plan(&p,origin,goal,APPROACH_RIGHT,5,1));
    assert(follow(&p,goal,p.final_deg)==APPROACH_UNSAFE); /* cut the corner */
    assert(follow(&p,p.center,p.final_deg)==APPROACH_UNSAFE);
    assert(follow(&p,p.tangent,p.entry_deg)==APPROACH_FOLLOW);
    float heading;
    NavPoint mid=sample(&p,.5f,&heading);
    assert(follow(&p,mid,heading)==APPROACH_FOLLOW);
    assert(follow(&p,goal,0)==APPROACH_FOLLOW); /* can still correct yaw */
    assert(follow(&p,goal,p.final_deg)==APPROACH_READY);
    NavPoint late=sample(&p,1.2f,&heading);
    assert(follow(&p,late,heading)==APPROACH_UNSAFE);
}

static void guard(void) {
    AP_LineGuard s;
    GPS_Data g=fix(0,0,UINT32_MAX);
    LineGuard_Begin(&s,&g,origin,1,.5f);
    assert(LineGuard_Check(&s,origin,0,at(0,30))==LINE_UNKNOWN);
    g=fix(10,0,UINT32_MAX);
    LineGuard_Record(&s,&g);
    assert(s.count==1); /* repeat */
    g=fix(10,0,0);
    LineGuard_Record(&s,&g);
    assert(s.count==2);
    g=fix(40,0,1);
    LineGuard_Drop(&s,&g);
    assert(s.active && !s.recording && s.count==3);
    g=fix(50,0,2);
    LineGuard_Drop(&s,&g);
    assert(s.count==3 && Nav_Distance(s.drop,at(40,0))<.01f);
    assert(LineGuard_Check(&s,s.drop,270,origin)==LINE_RISK);
    assert(LineGuard_Check(&s,s.drop,270,at(40,-20))==LINE_CLEAR);
    /* After a metre of drift the propeller intersects the last edge
       even though the centre-to-Home segment diverges to the east. */
    assert(LineGuard_Check(&s,at(39,.5f),90,at(39,30))==LINE_RISK);
    assert(LineGuard_Check(&s,at(39,-.5f),270,at(39,-30))==LINE_RISK);
    assert(LineGuard_Check(&s,at(1,.5f),270,origin)==LINE_RISK);
    assert(LineGuard_Check(&s,s.drop,180,at(40,-20))==LINE_RISK);
    assert(LineGuard_Check(&s,at(39,2),270,at(40,-20))==LINE_RISK);
    assert(LineGuard_Check(&s,at(20,1.2f),0,at(35,1.2f))==LINE_RISK);
    assert(LineGuard_Check(&s,at(20,2),0,at(35,2))==LINE_CLEAR);
    assert(LineGuard_Check(&s,at(20,2),0,at(35,-2))==LINE_RISK);
    assert(LineGuard_Check(&s,at(20,-20),135,origin)==LINE_CLEAR);
    assert(LineGuard_Check(&s,at(20,-20),NAN,origin)==LINE_UNKNOWN);
    g=fix(0,0,0);
    LineGuard_Begin(&s,&g,origin,0,.5f);
    g=fix(40,0,1); LineGuard_Drop(&s,&g);
    assert(LineGuard_Check(&s,s.drop,270,at(40,-20))==LINE_UNKNOWN);

    /* A displaced track and a taut line are independent hazards. */
    g=fix(0,0,0); LineGuard_Begin(&s,&g,at(0,-20),1,.5f);
    g=fix(20,10,1); LineGuard_Record(&s,&g);
    g=fix(40,0,2); LineGuard_Drop(&s,&g);
    assert(LineGuard_Check(&s,at(20,15),270,at(20,5))==LINE_RISK);
    assert(LineGuard_Check(&s,at(20,-15),90,at(20,-5))==LINE_RISK);
    assert(LineGuard_Check(&s,at(20,-5),90,at(20,5))==LINE_CLEAR);
    assert(LineGuard_Check(&s,s.drop,270,at(0,-50))==LINE_CLEAR);

    /* An earlier loop close to the drop still intersects the swept hull
       even though the GPS centreline just misses it. */
    g=fix(50,20,0); LineGuard_Begin(&s,&g,origin,1,.5f);
    g=fix(40.2f,1.5f,1); LineGuard_Record(&s,&g);
    g=fix(50,-10,2); LineGuard_Record(&s,&g);
    g=fix(40,0,3); LineGuard_Drop(&s,&g);
    assert(LineGuard_Check(&s,s.drop,90,at(40,30))==LINE_RISK);

    g=fix(0,0,0); LineGuard_Begin(&s,&g,origin,1,.5f);
    for(unsigned i=1;i<=1000;++i) {
        g=fix(i,i<500?i:1000-i,i);
        LineGuard_Record(&s,&g);
    }
    LineGuard_Drop(&s,&g);
    assert(s.count==AP_LINE_CAPACITY && sizeof s<640);
    assert(LineGuard_Check(&s,at(500,510),270,at(500,490))==LINE_RISK);
    assert(LineGuard_Check(&s,at(10,20),90,at(10,50))==LINE_CLEAR);
    LineGuard_Begin(&s,&g,origin,1,.5f);
    g=fix(990,0,999); LineGuard_Drop(&s,&g);
    assert(LineGuard_Check(&s,s.drop,90,origin)==LINE_UNKNOWN);
}
static GPS_Data moving(float n,float e,float course,float speed,uint32_t now) {
    GPS_Data g=fix(n,e,7);
    g.speed_mps=speed;
    g.course_deg=course;
    g.course_valid=g.motion_valid=g.fix_quality=1;
    g.satellites=12;
    g.hdop=.8f;
    g.last_new_fix_ms=g.gga_ms=now;
    g.rmc_ms=now-40;
    return g;
}
static void motion(void) {
    const AP_Settings c={.gps_max_age_ms=1500,.max_hdop=2.5f,.min_satellites=6,
        .min_gps_speed_mps=.7f,.max_speed_mps=5};
    const uint32_t now=UINT32_MAX-200;
    AP_LineGuard s;
    GPS_Data g=fix(0,0,0);
    LineGuard_Begin(&s,&g,origin,1,.5f);
    g=fix(10,0,1); LineGuard_Record(&s,&g);
    g=fix(39,0,2); LineGuard_Record(&s,&g);
    g=fix(40,0,3); LineGuard_Drop(&s,&g);

    /* The straight route is parallel, but the continued motion is not.
       Use COG independently of heading. Check the whole projected segment,
       including a crossing whose two endpoints are both outside. */
    NavPoint home=at(35,2);
    g=moving(20,2,270,1,now);
    assert(LineGuard_Check(&s,Nav_Position(&g),270,home)==LINE_CLEAR);
    assert(LineGuard_CheckMotion(&s,&g,270,home,&c,now)==LINE_RISK);
    assert(LineGuard_CheckMotion(&s,&g,0,home,&c,now)==LINE_RISK);
    g.speed_mps=4;
    assert(LineGuard_CheckMotion(&s,&g,0,home,&c,now)==LINE_RISK);
    g.course_deg=90;
    assert(LineGuard_CheckMotion(&s,&g,270,home,&c,now)==LINE_CLEAR);
    assert(LineGuard_CheckMotion(&s,&g,270,at(35,-2),&c,now)==LINE_RISK);

    /* A fix can be reused by the controller. The projection grows from
       the measurement timestamp, even with newer UART traffic and wrap. */
    g=moving(20,2.6f,270,1,now);
    assert(LineGuard_CheckMotion(&s,&g,0,home,&c,now)==LINE_CLEAR);
    g.last_rx_ms=now+500;
    assert(LineGuard_CheckMotion(&s,&g,0,home,&c,now+500)==LINE_RISK);
    g.course_valid=0;
    assert(LineGuard_CheckMotion(&s,&g,0,home,&c,now+500)==LINE_CLEAR);
    assert(LineGuard_CheckMotion(&s,&g,0,at(35,-2),&c,now+500)==LINE_RISK);
    g=moving(20,2,270,.6f,now);
    assert(LineGuard_CheckMotion(&s,&g,0,home,&c,now+500)==LINE_CLEAR);
    g.speed_mps=NAN;
    assert(LineGuard_CheckMotion(&s,&g,0,home,&c,now)==LINE_CLEAR);
    g=moving(20,2,NAN,1,now);
    assert(LineGuard_CheckMotion(&s,&g,0,home,&c,now)==LINE_CLEAR);
    assert(LineGuard_CheckMotion(&s,NULL,0,home,&c,now)==LINE_UNKNOWN);

    /* A short diverging projection inside the drop zone is legitimate.
       Backtracking or crossing the axis after drift must still fail. */
    home=at(40,-20);
    g=moving(40,0,270,1,now);
    assert(LineGuard_CheckMotion(&s,&g,270,home,&c,now)==LINE_CLEAR);
    /* Divergence does not require a perfect right angle, even with a
       second collinear track vertex one metre behind the drop. */
    g.course_deg=250;
    assert(LineGuard_CheckMotion(&s,&g,250,at(35,-20),&c,now)==LINE_CLEAR);
    g.course_deg=180;
    assert(LineGuard_CheckMotion(&s,&g,270,home,&c,now)==LINE_RISK);
    g=moving(40,-.5f,270,1,now);
    assert(LineGuard_CheckMotion(&s,&g,270,home,&c,now)==LINE_CLEAR);
    g.course_deg=90;
    assert(LineGuard_CheckMotion(&s,&g,270,home,&c,now)==LINE_RISK);
    g=moving(2,-2,135,2,now);
    assert(LineGuard_CheckMotion(&s,&g,135,origin,&c,now)==LINE_CLEAR);

    /* A displaced angler leaves two separate hazards. The short sweep
       must check every track edge even if it misses the direct line. */
    g=fix(0,0,0);
    LineGuard_Begin(&s,&g,at(0,-20),1,.5f);
    g=fix(40,0,1); LineGuard_Drop(&s,&g);
    g=moving(20,-2,90,1,now);
    assert(LineGuard_Check(&s,Nav_Position(&g),0,at(25,-2))==LINE_CLEAR);
    assert(LineGuard_CheckMotion(&s,&g,0,at(25,-2),&c,now)==LINE_RISK);
}
int main(void) {
    curves();
    guard();
    motion();
    puts("Curved approach and line guard tests passed");
}
