#include "autopilot.h"
#include "support/mock_orientation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define RAD .017453292519943295f
static const NavPoint origin={500000000,300000000};
static uint16_t channels[10]={1500,1500,1000,1500,1500,1000,1000,1000,2000,1000};
typedef struct {
    Autopilot a;
    GPS_Data gps;
    RcState rc;
    ActuatorState out;
    uint32_t now;
} Boat;
static void sample(Boat *b,NavPoint p,float speed,float course) {
    b->gps=(GPS_Data){.latitude_e7=p.lat_e7,.longitude_e7=p.lon_e7,.course_deg=course,
        .motion_valid=1,.course_valid=1,.speed_mps=speed,.valid=1,.fix_quality=1,
        .hdop=.9f,.satellites=10,.gga_ms=b->now,.rmc_ms=b->now,.epoch_tracked=1,
        .last_new_fix_ms=b->now,.fix_sequence=b->gps.fix_sequence+1};
}
static void step(Boat *b,float heading,float yaw,int rc_ok) {
    OrientationData o=MockOrientation(heading,yaw,b->now);
    Autopilot_Update(&b->a,&b->out,&actuator_config,&b->rc,channels,rc_ok,&b->gps,&o,b->now);
    if(b->rc.mode==RC_GO) assert(b->out.motor_us>=1500 && b->out.motor_us<=2000);
    b->now+=20;
}
static void setup(Boat *b,ApproachSide side,NavPoint home,unsigned flags) {
    memset(b,0,sizeof(*b));
    Autopilot *a=&b->a;
    Autopilot_Init(a,NULL,0);
    assert(!a->navigation.flags);
    Waypoints_SelectNearest(&a->waypoints,home,500);
    assert(Waypoints_Save(&a->waypoints,0,home,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&a->waypoints,1,Nav_Project(origin,50,0),side));
    NavigationOptions options={.flags=flags,.margin_m=1,.angler_known=1,.angler=origin};
    assert(Autopilot_ConfigureNavigation(a,&options)==AP_BAD_MODE);
    b->rc.mode=RC_SAVE;
    sample(b,origin,0,0); step(b,0,0,1);
    assert(Autopilot_ConfigureNavigation(a,&options)==AP_OK);
    assert(!a->pending_save);
    b->rc=(RcState){.mode=RC_GO,.command_count=1,.command_point=1,.last_command=3};
}
/* The only inputs to this deliberately simple plant are commanded PWM,
   first-order motor/yaw response and a uniform transverse current. */
static void simulate(ApproachSide side,float current,float gain,float full_speed,unsigned period) {
    Boat b;
    setup(&b,side,origin,AP_NAV_ALOS|AP_NAV_APPROACH|AP_NAV_ADAPTIVE);
    Mission *m=&b.a.mission;
    float n=0,e=0,yaw=0,h=0,v=0;
    for(;b.now<120000;) {
        float vn=v*cosf(h*RAD),ve=v*sinf(h*RAD)+current;
        if((b.now-20)%period==0)
            sample(&b,Nav_Project(origin,n,e),hypotf(vn,ve),Nav_Wrap360(atan2f(ve,vn)/RAD));
        step(&b,h,yaw,1);
        assert(m->curved && m->curve.turn==(side==APPROACH_RIGHT?-1:1));
        assert(m->state!=MISSION_STOPPED);
        if(m->state==MISSION_DROP) break;
        assert(!m->hopper_valid);
        v+=((b.out.motor_us-1500)*full_speed/500-v)*.02f/.8f;
        yaw+=((b.out.rudder_us-1500)*gain/500-yaw)*.02f/.5f;
        h=Nav_Wrap360(h+yaw*.02f); n+=vn*.02f; e+=ve*.02f;
    }
    assert(m->state==MISSION_DROP && m->curve.observed && m->curve.arc);
    assert(fabsf(Nav_Wrap180(h-m->curve.final_deg))<=25);
    assert(m->distance_m<=1 && b.out.motor_us==1500 && b.out.hopper_us==2000);
    assert(Nav_Distance(m->target,Waypoints_Get(&b.a.waypoints,1)->position)==0);
    assert(Nav_Distance(m->drop_position,Nav_Position(&b.gps))==0);
    unsigned open=1;
    for(unsigned i=1;i<=230;++i) {
        unsigned old=b.out.hopper_us;
        sample(&b,Nav_Project(origin,n,e+current*i*.02f),fabsf(current),90);
        step(&b,h,0,1);
        if(b.out.hopper_us==2000 && old!=2000) ++open;
        assert(b.out.motor_us==1500);
    }
    assert(open==2 && b.out.hopper_us==1000 && m->state==MISSION_RETURN);
    assert(!m->curved && m->point==0 && !m->delivery && m->unloaded);
    assert(Nav_Distance(m->leg_start,Nav_Position(&b.gps))==0);
    assert(Nav_Distance(m->target,origin)==0 && m->event_count==1);
}
static void approach_guards(void) {
    Boat b;
    setup(&b,APPROACH_LEFT,origin,AP_NAV_APPROACH);
    Mission *m=&b.a.mission;
    sample(&b,origin,0,0); step(&b,0,0,1);
    assert(m->state==MISSION_APPROACH && m->curved);
    assert(Waypoints_Save(&b.a.waypoints,2,Nav_Project(origin,5,0),APPROACH_RIGHT));
    ++b.rc.command_count; b.rc.command_point=2;
    sample(&b,origin,0,0); step(&b,0,0,1);
    assert(b.a.command_status.command_result==AP_APPROACH_UNSAFE);
    assert(m->point==1 && m->state==MISSION_APPROACH && m->curve.turn==1);
    /* Heading alone and a fix at the final point cannot prove an arc. */
    GPS_Data g=b.gps; g.latitude_e7=m->target.lat_e7; g.longitude_e7=m->target.lon_e7;
    ++g.fix_sequence;
    OrientationData o=MockOrientation(m->curve.final_deg,0,b.now);
    Mission_Update(m,&g,&o,&b.a.settings,1,1,b.now,.02f);
    assert(m->state==MISSION_STOPPED && m->reason==AP_APPROACH_UNSAFE && !m->hopper_valid && !m->motor);

    setup(&b,APPROACH_RIGHT,origin,AP_NAV_APPROACH);
    b.rc.last_command=4;
    sample(&b,origin,0,0); step(&b,0,0,1);
    /* The same geometry for a Go-left visit never opens the hopper. */
    for(int i=0;i<=10;++i) {
        float h=Nav_Wrap360(m->curve.entry_deg+m->curve.turn*i*.1f*m->curve.sweep_deg);
        float radial=(h-m->curve.turn*90)*RAD;
        NavPoint p=Nav_Project(m->curve.center,m->curve.radius_m*cosf(radial),m->curve.radius_m*sinf(radial));
        sample(&b,p,.8f,h); o=MockOrientation(h,0,b.now);
        Mission_Update(m,&b.gps,&o,&b.a.settings,1,1,b.now,.02f);
        b.now+=200;
        assert(!m->hopper_valid && m->state==MISSION_TRAVEL);
    }
    b.now+=1000;
    sample(&b,m->target,0,m->curve.final_deg); o=MockOrientation(m->curve.final_deg,0,b.now);
    Mission_Update(m,&b.gps,&o,&b.a.settings,1,1,b.now,.02f);
    assert(m->state==MISSION_COMPLETE && !m->hopper_valid && !m->motor);

    /* A trusted radius can enlarge a plan after starting at rest. */
    setup(&b,APPROACH_LEFT,origin,AP_NAV_APPROACH);
    b.a.maneuvers.bins[0][1][0][0]=(ManeuverBin){.count=4,.radius_m=7,
        .speed_mps=1,.rudder=.25f,.response_dps=80,.delay_s=.2f};
    sample(&b,origin,0,0); step(&b,0,0,1);
    assert(m->curve.radius_m==5);
    for(int i=1;i<=6;++i) {
        sample(&b,Nav_Project(origin,i,0),1,0); step(&b,0,0,1);
    }
    assert(m->curve.turn==1 && fabsf(m->curve.radius_m-7.2f)<.01f);
}
static void approach_repeated_fix(void) {
    Boat b;
    setup(&b,APPROACH_LEFT,origin,AP_NAV_APPROACH);
    Mission *m=&b.a.mission;
    sample(&b,origin,0,0); step(&b,0,0,1);
    AP_ApproachPlan *p=&m->curve;
    float final=p->final_deg;
    NavPoint near_goal=origin;
    for(int i=0;i<=19;++i) {
        float h=Nav_Wrap360(p->entry_deg+p->turn*i*.05f*p->sweep_deg);
        float radial=(h-p->turn*90)*RAD;
        near_goal=Nav_Project(p->center,p->radius_m*cosf(radial),p->radius_m*sinf(radial));
        sample(&b,near_goal,.8f,h);
        OrientationData o=MockOrientation(i<=6?Nav_Wrap360(h+50):i==19?final+25.1f:h,0,b.now);
        Mission_Update(m,&b.gps,&o,&b.a.settings,1,1,b.now,.02f);
        b.now+=20;
        if(i==6) {
            o=MockOrientation(h,0,b.now);
            Mission_Update(m,&b.gps,&o,&b.a.settings,1,1,b.now,.02f);
            assert(!p->observed);
            b.now+=20;
        }
    }
    assert(p->observed && m->state==MISSION_TRAVEL && !m->hopper_valid);
    /* Repeated crossings of the yaw gate cannot restart the motor or open
       the hopper until another real GPS epoch confirms the position. */
    for(int i=0;i<4;++i) {
        OrientationData o=MockOrientation(final+(i%2?25.1f:24.9f),0,b.now);
        Mission_Update(m,&b.gps,&o,&b.a.settings,1,1,b.now,.02f);
        assert(!m->motor && !m->hopper_valid && m->curve_wait_fix);
        b.now+=20;
    }
    sample(&b,near_goal,.8f,final);
    OrientationData o=MockOrientation(final,0,b.now);
    Mission_Update(m,&b.gps,&o,&b.a.settings,1,1,b.now,.02f);
    assert(!m->motor && m->state==MISSION_DROP && m->hopper_valid);
}
static void line_scenario(int loss,int path_clear) {
    Boat b;
    NavPoint home=path_clear?Nav_Project(origin,50,-30):origin;
    setup(&b,APPROACH_STRAIGHT,home,AP_NAV_LINE_GUARD);
    Mission *m=&b.a.mission;
    for(int i=0;i<=100;++i) {
        sample(&b,Nav_Project(origin,.5f*i,0),1,0);
        step(&b,i<96?0:270,0,1);
        if(m->state==MISSION_DROP) break;
    }
    assert(b.a.line.active && b.a.line.count==AP_LINE_CAPACITY);
    assert(m->state==MISSION_DROP && b.out.motor_us==1500 && b.out.hopper_us==2000);
    NavPoint drop=m->drop_position;
    if(loss==2) {
        b.gps.valid=0;
        step(&b,270,0,0);
        assert(m->state==MISSION_STOPPED && m->gps_lost && b.out.hopper_us==1000);
        sample(&b,drop,0,0); step(&b,270,0,0);
    } else {
        for(int i=0;i<230;++i) {
            sample(&b,drop,0,0); step(&b,270,0,!loss);
            assert(b.out.motor_us==1500);
        }
        if(loss) {
            assert(m->state==MISSION_WAIT_RC);
            for(int i=0;i<4500;++i) {
                sample(&b,drop,0,0); step(&b,270,0,0);
                if(i<4499) assert(m->state==MISSION_WAIT_RC);
            }
        }
    }
    assert(m->event_count==1 && b.out.hopper_us==1000);
    sample(&b,drop,0,0); step(&b,270,0,!loss);
    if(path_clear) {
        assert(b.a.line_status==LINE_CLEAR && m->state==MISSION_RETURN && b.out.motor_us>1500);
        assert(Nav_Distance(m->target,home)==0);
    } else {
        assert(m->state==MISSION_STOPPED && m->reason==AP_LINE_RISK && b.out.motor_us==1500);
        assert(b.a.failsafe_flags&AP_FAILSAFE_NAVIGATION);
        b.rc.command_point=0; ++b.rc.command_count;
        sample(&b,drop,0,0); step(&b,270,0,1);
        assert(m->state==MISSION_STOPPED && m->reason==AP_LINE_RISK && !m->motor);
    }
    b.rc.mode=RC_MANUAL;
    for(int i=0;i<10;++i) {
        sample(&b,drop,0,0); step(&b,270,0,1);
        assert(!m->session && b.out.motor_us==1500 && !b.a.line.active);
    }
    channels[1]=1700; step(&b,270,0,1);
    assert(b.out.motor_us==1700);
    channels[1]=1500;
}
static void stale_angler(void) {
    Boat b;
    setup(&b,APPROACH_STRAIGHT,origin,AP_NAV_LINE_GUARD);
    b.a.navigation.angler=Nav_Project(origin,b.a.settings.max_mission_distance_m+50,0);
    sample(&b,origin,0,0); step(&b,0,0,1);
    assert(b.a.command_status.command_result==AP_LINE_UNKNOWN);
    assert(!b.a.mission.session && !b.a.line.recording && b.out.motor_us==1500);
    b.rc.command_point=0; ++b.rc.command_count;
    sample(&b,origin,0,0); step(&b,0,0,1);
    assert(b.a.command_status.command_result==AP_OK);
}
int main(void) {
    approach_guards();
    approach_repeated_fix();
    stale_angler();
    for(int loss=0;loss<=2;++loss) for(int clear=0;clear<=1;++clear) line_scenario(loss,clear);
    for(int side=1;side<=2;++side) for(int i=-1;i<=1;++i)
        for(int gain=50;gain<=110;gain+=30) for(int speed=3;speed<=5;speed+=2) {
            simulate((ApproachSide)side,.08f*i,gain,speed,200);
            simulate((ApproachSide)side,.08f*i,gain,speed,1000);
        }
    printf("guided missions: 72 simulated approaches, line/RC/GPS recovery, arbitration PASS (Autopilot %zu bytes)\n",sizeof(Autopilot));
}
