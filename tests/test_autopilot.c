#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "autopilot.h"
#include "support/mock_orientation.h"
static const NavPoint origin={500000000,300000000};
static GPS_Data gps_at(float n,float e,uint32_t now) {
    NavPoint p=Nav_Project(origin,n,e);
    return (GPS_Data){.latitude_e7=p.lat_e7,.longitude_e7=p.lon_e7,.speed_mps=1,
        .course_deg=0,.hdop=1,.last_update_ms=now,.rmc_ms=now,.gga_ms=now,
        .valid=1,.fix_quality=1,.satellites=10,.motion_valid=1,.course_valid=1};
}
static void near(float a,float b,float tolerance) { assert(fabsf(a-b)<tolerance); }
static void navigation(void) {
    near(Nav_Wrap180(1-359),2,.001f); near(Nav_Wrap180(359-1),-2,.001f);
    NavPoint p=Nav_Project(origin,100,50); float n,e;
    Nav_Offset(origin,p,&n,&e); near(n,100,.02f); near(e,50,.02f);
    AP_Settings c; AP_SettingsDefault(&c); float cross;
    float heading=Nav_Guidance(origin,0,Nav_Project(origin,0,4),&c,&cross);
    near(cross,4,.02f); assert(Nav_Wrap180(heading)<0 && Nav_Wrap180(heading)>=-c.max_track_correction_deg);
    NavFixGuard guard={0}; GPS_Data g=gps_at(0,0,100);
    assert(Nav_CheckFix(&guard,&g,&c,100));
    g=gps_at(500,0,200); assert(!Nav_CheckFix(&guard,&g,&c,200));
    assert(!Nav_CheckFix(&guard,&g,&c,220));
    g=gps_at(500.1f,0,300); assert(Nav_CheckFix(&guard,&g,&c,300));
    assert(!Nav_CheckFix(&guard,&g,&c,2000));
    g.hdop=NAN; assert(!Nav_GpsValid(&g,&c,300));
    HeadingController ctl={0}; OrientationData o=MockOrientation(359,0,0);
    for(int i=0;i<200;++i) Heading_Update(&ctl,1,&o,&c,.02f);
    assert(ctl.output>0 && ctl.output<.2f && fabsf(ctl.integral)<=c.yaw_i_limit);
    o.yaw_rate_dps=100;
    for(int i=0;i<2000;++i) Heading_Update(&ctl,180,&o,&c,.02f);
    assert(fabsf(ctl.output)<=1 && fabsf(ctl.integral)<=c.yaw_i_limit);
}
static void sch_step(SmartCourseHold *s,AP_Settings *c,float n,float e,uint32_t t,float steer,int forward,int gps,int imu) {
    GPS_Data g=gps_at(n,e,t); OrientationData o=MockOrientation(0,0,t); o.heading_valid=imu;
    SCH_Update(s,c,&g,&o,1,1,gps,forward,steer,t,.02f);
}
static void capture(SmartCourseHold *s,AP_Settings *c,uint32_t base) {
    memset(s,0,sizeof(*s));
    for(unsigned i=0;i<=250;++i) sch_step(s,c,i*.02f,0,base+i*20,0,1,1,1);
    assert(s->state==SCH_TRACK_HOLD && s->active);
}
static void course_hold(void) {
    AP_Settings c; AP_SettingsDefault(&c); SmartCourseHold s={0};
    for(unsigned i=0;i<150;++i) sch_step(&s,&c,i*.02f,0,i*20,0,1,1,1);
    assert(!s.active && s.state==SCH_ACQUIRING);
    /* Oscillating noise accumulates path, but not four metres displacement. */
    memset(&s,0,sizeof(s));
    for(unsigned i=0;i<1000;++i) sch_step(&s,&c,i%2?.2f:0,0,i*20,0,1,1,1);
    assert(!s.active);
    capture(&s,&c,0);
    sch_step(&s,&c,5.1f,1,5020,0,1,1,1);
    assert(s.active && s.rudder<0 && fabsf(s.rudder)<=c.rudder_slew_per_s*.02f+.001f);
    sch_step(&s,&c,5.2f,1,5040,.5f,1,1,1);
    assert(s.state==SCH_MANUAL_OVERRIDE && !s.active && s.rudder==.5f);
    for(unsigned i=0;i<100;++i) sch_step(&s,&c,5.2f+i*.02f,1,5060+i*20,0,1,1,1);
    assert(!s.active);
    sch_step(&s,&c,7.2f,1,7060,0,1,1,1); assert(s.active);
    sch_step(&s,&c,7.2f,1,7080,.5f,1,1,1);
    sch_step(&s,&c,7.2f,1,7100,0,1,1,1);
    sch_step(&s,&c,7.2f,1,8100,.5f,1,1,1);
    sch_step(&s,&c,7.2f,1,8120,0,1,1,1);
    sch_step(&s,&c,8.2f,1,9120,0,1,1,1); assert(!s.active);
    capture(&s,&c,0); sch_step(&s,&c,5,0,5020,0,1,0,1); assert(!s.active && s.state==SCH_SUSPENDED);
    capture(&s,&c,0); sch_step(&s,&c,5,0,5020,0,1,1,0); assert(!s.active);
    capture(&s,&c,0); sch_step(&s,&c,5,0,5020,0,0,1,1); assert(!s.active && s.state==SCH_WAIT_MOVEMENT);
    capture(&s,&c,0); sch_step(&s,&c,5,6,5020,0,1,1,1); assert(!s.active && s.reason==SCH_REASON_CROSS_TRACK);
    capture(&s,&c,UINT32_MAX-3000U); assert(s.active);
    GPS_Data g=gps_at(5,0,100); OrientationData o=MockOrientation(0,0,100);
    SCH_Update(&s,&c,&g,&o,1,0,1,1,0,100,.02f); assert(!s.active && s.reason==SCH_REASON_RC);
    SCH_Update(&s,&c,&g,&o,0,1,1,1,0,100,.02f); assert(s.state==SCH_DISABLED);
    s=(SmartCourseHold){0}; g.speed_mps=0;
    SCH_Update(&s,&c,&g,&o,1,1,1,1,0,100,.02f); assert(!s.active);
    g.speed_mps=1; o.yaw_rate_dps=6;
    SCH_Update(&s,&c,&g,&o,1,1,1,1,0,100,.02f); assert(!s.active && !s.stable);
}
static void fill_points(WaypointStore *w) {
    Waypoints_Init(w); Waypoints_SelectNearest(w,origin,500);
    assert(Waypoints_Save(w,0,origin,APPROACH_LEFT));
    assert(Waypoints_Get(w,0)->side==APPROACH_STRAIGHT);
    assert(Waypoints_Save(w,1,Nav_Project(origin,20,0),APPROACH_STRAIGHT));
    assert(Waypoints_Save(w,2,Nav_Project(origin,30,0),APPROACH_RIGHT));
}
static void tick_mission(Mission *m,AP_Settings *c,float north,uint32_t t,int rc,int valid) {
    GPS_Data g=gps_at(north,0,t); OrientationData o=MockOrientation(0,0,t);
    Mission_Update(m,&g,&o,c,valid,rc,t,.02f);
}
static void missions(void) {
    AP_Settings c; AP_SettingsDefault(&c); Mission m={0}; WaypointStore w; fill_points(&w);
    GPS_Data g=gps_at(0,0,0); OrientationData o=MockOrientation(0,0,0);
    assert(Mission_Start(&m,&w,1,0,&g,&o,&c,1,0)==AP_OK);
    tick_mission(&m,&c,0,20,1,1); assert(m.motor>0 && m.motor<=.0041f);
    /* Invalid replacement leaves old mission intact; valid replaces and zeros thrust. */
    assert(Mission_Start(&m,&w,9,0,&g,&o,&c,1,0)==AP_NO_POINT && m.point==1);
    assert(Mission_Start(&m,&w,2,0,&g,&o,&c,1,0)==AP_OK && m.motor==0 && m.state==MISSION_APPROACH);
    assert(Mission_Start(&m,&w,1,0,&g,&o,&c,1,0)==AP_OK);
    tick_mission(&m,&c,20,20,1,1); assert(m.motor==0);
    tick_mission(&m,&c,20,1020,1,1); assert(m.state==MISSION_COMPLETE && !m.hopper_valid);
    tick_mission(&m,&c,30,1040,1,1); assert(m.motor==0); /* No anchor at point 1. */
    tick_mission(&m,&c,30,1060,0,1); assert(m.state==MISSION_WAIT_RC);
    tick_mission(&m,&c,30,91059,0,1); assert(m.state==MISSION_WAIT_RC);
    tick_mission(&m,&c,30,91060,0,1); assert(m.state==MISSION_RETURN);
    c.home_anchor_enabled=1; /* Optional legacy Home holding behaviour. */
    assert(Mission_Start(&m,&w,1,1,&g,&o,&c,1,0)==AP_OK);
    tick_mission(&m,&c,1,20,0,1); assert(m.motor>0); /* RC loss continues. */
    tick_mission(&m,&c,20,2000,0,1);
    assert(m.state==MISSION_DROP && m.hopper_us==2000);
    tick_mission(&m,&c,20,3000,0,1); assert(m.hopper_us==1000);
    tick_mission(&m,&c,20,4000,0,1); assert(m.hopper_us==2000);
    tick_mission(&m,&c,20,5000,0,1); assert(m.hopper_us==1000);
    tick_mission(&m,&c,20,6000,0,1); assert(m.state==MISSION_CONFIRM && m.hopper_us==1000);
    tick_mission(&m,&c,20,6600,0,1); assert(m.state==MISSION_WAIT_RC);
    tick_mission(&m,&c,20,96600,0,1); assert(m.state==MISSION_RETURN);
    tick_mission(&m,&c,0,97000,0,1); tick_mission(&m,&c,0,98000,0,1);
    assert(m.state==MISSION_ANCHOR && m.point==0 && !m.hopper_valid);
    tick_mission(&m,&c,2,98020,0,1); assert(m.motor==0);
    tick_mission(&m,&c,4,98040,0,1); assert(m.motor>0);
    tick_mission(&m,&c,4,98060,0,0); assert(m.motor==0 && m.state==MISSION_STOPPED);
    tick_mission(&m,&c,4,98080,0,1); assert(m.state==MISSION_RETURN); /* GPS recovery -> RTL. */
    tick_mission(&m,&c,4,98100,1,0); tick_mission(&m,&c,4,98120,1,1);
    assert(m.state==MISSION_STOPPED && m.motor==0); /* With RC: explicit restart. */
    assert(Mission_Start(&m,&w,0,1,&g,&o,&c,1,0)==AP_OK && !m.delivery);
    tick_mission(&m,&c,0,20,1,1); tick_mission(&m,&c,0,1020,1,1);
    assert(m.state==MISSION_ANCHOR && !m.hopper_valid);
    /* Lost RC after delivery, then recovered: resume the agreed return. */
    m.state=MISSION_WAIT_RC; m.delivery=1; m.point=1; m.phase_ms=0;
    tick_mission(&m,&c,20,100,1,1); assert(m.state==MISSION_RETURN && m.point==0);
    Mission_Cancel(&m); assert(!m.session && m.motor==0);
    o.heading_valid=0; assert(Mission_Start(&m,&w,1,0,&g,&o,&c,1,0)==AP_NO_ORIENTATION);
    o.heading_valid=1;
    assert(Mission_Start(&m,&w,1,0,&g,&o,&c,1,0)==AP_OK);
    tick_mission(&m,&c,0,300000,1,1); assert(m.state==MISSION_STOPPED && m.reason==AP_TIMEOUT);
}
static uint8_t slots[2][AP_RECORD_MAX]; static size_t lengths[2]; static int torn;
static size_t read_slot(void *ctx,unsigned slot,uint8_t *b,size_t cap) {
    (void)ctx; if(lengths[slot]>cap) return 0; memcpy(b,slots[slot],lengths[slot]); return lengths[slot];
}
static int write_slot(void *ctx,unsigned slot,const uint8_t *b,size_t n) {
    (void)ctx; lengths[slot]=torn?n/2:n; memcpy(slots[slot],b,lengths[slot]); return 1;
}
static void storage(void) {
    AP_Settings c,d; AP_SettingsDefault(&c); WaypointStore w,copy; fill_points(&w);
    uint8_t record[AP_RECORD_MAX]; uint32_t gen=0,loaded=0;
    assert(AP_SettingsValid(&c)); assert(!AP_SettingsSet(&c,19,NAN)); assert(!AP_SettingsSet(&c,999,1));
    assert(!AP_SettingsSet(&c,46,0)); assert(!AP_SettingsSet(&c,37,.5f));
    assert(AP_SettingsSet(&c,19,2));
    size_t n=AP_RecordEncode(record,sizeof(record),&c,&w,42); assert(n);
    assert(AP_RecordDecode(record,n,&d,&copy,&loaded)); assert(loaded==42 && d.heading_kp==2);
    assert(copy.lakes[0].points[1].position.lat_e7==w.lakes[0].points[1].position.lat_e7 && !copy.selected);
    record[100]^=1; assert(!AP_RecordDecode(record,n,&d,&copy,&loaded));
    AP_Storage io={0,read_slot,write_slot};
    assert(AP_StorageSave(&io,&c,&w,&gen) && gen==1);
    c.heading_kp=3; torn=1; assert(!AP_StorageSave(&io,&c,&w,&gen) && gen==1);
    assert(AP_StorageLoad(&io,&d,&copy,&loaded) && d.heading_kp==2);
    torn=0; assert(AP_StorageSave(&io,&c,&w,&gen) && gen==2);
    assert(AP_StorageLoad(&io,&d,&copy,&loaded) && d.heading_kp==3 && loaded==2);
    Waypoints_SelectNearest(&copy,origin,500); assert(copy.active==0 && Waypoints_Get(&copy,1));
}
static void scan(void) {
    ScanPlan plan={0};
    NavPoint corners[4]={origin,Nav_Project(origin,20,0),Nav_Project(origin,20,10),Nav_Project(origin,0,10)};
    assert(Scan_Build(&plan,corners,5,100)); assert(plan.active && plan.count>=6 && plan.count<=8);
    near(Nav_Distance(plan.route[0],origin),0,.01f);
    near(Nav_Distance(plan.route[1],corners[1]),0,.02f);
    uint16_t previous=plan.count;
    NavPoint crossed[4]={corners[0],corners[2],corners[1],corners[3]};
    assert(!Scan_Build(&plan,crossed,5,100) && plan.count==previous);
    assert(!Scan_Build(&plan,corners,NAN,100));
    assert(!Scan_Build(&plan,corners,5,5));
    Autopilot a; Autopilot_Init(&a,0,0); fill_points(&a.waypoints);
    a.mode=RC_GO; a.rc_ok=a.gps_ok=1;
    GPS_Data g=gps_at(0,0,0); OrientationData o=MockOrientation(0,0,0);
    assert(Autopilot_StartScan(&a,corners,&g,&o,0)==AP_OK && a.scan.active);
    ActuatorState output={0}; RcState rc={.mode=RC_GO};
    uint16_t ch[10]={1500,1500,1000,1500,1500,1000,1000,1000,2000,1000};
    uint32_t now=0;
    while(a.scan.active) {
        uint16_t index=a.scan.index;
        NavPoint target=a.scan.route[index];
        for(unsigned tick=0;tick<55 && a.scan.active && a.scan.index==index;++tick) {
            now+=20; g=gps_at(0,0,now); g.latitude_e7=target.lat_e7; g.longitude_e7=target.lon_e7;
            o=MockOrientation(0,0,now);
            /* Simulate arrival via an already validated slow track. */
            a.fix_guard=(NavFixGuard){.last=target,.last_ms=now,.last_sequence=GPS_FixSequence(&g),.seen=1,.good=1};
            Autopilot_Update(&a,&output,&actuator_config,&rc,ch,1,&g,&o,now);
        }
        assert(!a.scan.active || a.scan.index>index);
    }
    assert(a.mission.state==MISSION_COMPLETE && output.motor_us==1500 && !a.mission.hopper_valid);
    a.mode=RC_SAVE; assert(Autopilot_StartScan(&a,corners,&g,&o,now)==AP_BAD_MODE);
}
static void core(void) {
    Autopilot a; Autopilot_Init(&a,0,0); ActuatorState out={0}; ActuatorConfig limits=actuator_config;
    RcState rc={.mode=RC_MANUAL}; uint16_t ch[10]={1500,1500,1000,1500,1500,1000,1000,1000,1000,1000};
    GPS_Data g=gps_at(0,0,0); OrientationData o=MockOrientation(0,0,0);
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,0);
    g=gps_at(0,0,160); o=MockOrientation(0,0,160);
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,160); assert(out.armed);
    ch[2]=2000;
    for(unsigned i=0;i<300;++i) {
        uint32_t t=180+i*20; g=gps_at(i*.02f,0,t); o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,t);
    }
    assert(a.course_hold.active && out.motor_us==2000);
    ch[0]=1700;
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6161);
    assert(!a.course_hold.active && out.rudder_us==1700); /* Sub-20 ms override. */
    rc.mode=RC_SAVE;
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6162);
    assert(out.motor_us==1500 && out.rudder_us==1500 && !a.course_hold.active);
    rc.command_count=1; rc.last_command=1; rc.command_point=0;
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6163);
    assert(a.result==AP_OK && Waypoints_Get(&a.waypoints,0)->position.lat_e7==g.latitude_e7);
    assert(Autopilot_ApplySettings(&a,&a.settings)==AP_OK);
    assert(!Autopilot_Flush(&a) && a.storage_result==AP_STORAGE_UNAVAILABLE);
    Waypoints_Save(&a.waypoints,1,Nav_Project(origin,20,0),APPROACH_STRAIGHT);
    rc.mode=RC_GO;
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6164); assert(out.motor_us==1500 && !a.mission.session);
    rc.command_count=2; rc.last_command=4; rc.command_point=1;
    g=gps_at(6,0,6180); o=MockOrientation(0,0,6180);
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6180);
    assert(a.result==AP_OK && a.mission.session && out.motor_us<1510);
    ch[1]=1000; ch[2]=1000; g=gps_at(6,0,6200); o=MockOrientation(0,0,6200);
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6200); assert(out.motor_us>=1500 && out.motor_us<1510);
    rc.mode=RC_INVALID;
    g=gps_at(6,0,6220); o=MockOrientation(0,0,6220);
    Autopilot_Update(&a,&out,&limits,&rc,ch,0,&g,&o,6220); assert(a.mission.session && out.motor_us>1500);
    g.valid=0;
    Autopilot_Update(&a,&out,&limits,&rc,ch,0,&g,&o,6221); assert(out.motor_us==1500);
    rc.mode=RC_SAVE;
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6222); assert(!a.mission.session && out.motor_us==1500);
    /* CH2 alone can capture too, once manual throttle is safely rearmed. */
    rc.mode=RC_MANUAL; ch[0]=1500; ch[1]=1500;
    g=gps_at(6,0,6240); o=MockOrientation(0,0,6240);
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6240);
    g=gps_at(6,0,6400); o=MockOrientation(0,0,6400);
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,6400);
    ch[1]=1700;
    for(unsigned i=0;i<300;++i) {
        uint32_t t=6420+i*20; g=gps_at(6+i*.02f,0,t); o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,t);
    }
    assert(a.course_hold.active && out.motor_us==1700);
    out.esc_blocked=ESC_BLOCK_REVERSE;
    ch[1]=1300; Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,12401);
    assert(!a.course_hold.active && out.motor_us==1500);
    /* Invalid settings cannot turn a Manual error into automatic control. */
    a.settings.heading_kp=NAN;
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,12402);
    assert(a.result==AP_BAD_SETTINGS && !a.course_hold.active && out.motor_us==1500);
    assert(Autopilot_TraceRead(&a,0)->motor_us==1500);
    AP_SettingsDefault(&a.settings);
    out.esc_blocked=0;
    a.settings.auto_motor_max_us=1600; limits.auto_motor_max=1550;
    rc.mode=RC_GO; ch[0]=1500; rc.command_count=3; rc.command_point=1;
    g=gps_at(12,0,12420); o=MockOrientation(0,0,12420);
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,12420);
    for(unsigned i=1;i<100;++i) {
        uint32_t t=12420+i*20; g=gps_at(12,0,t); o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,t);
        assert(out.motor_us<=1550 && out.motor_us>=1500);
    }
    /* Cancel/replacement closes only an automatic dump, never opens it. */
    a.mission.state=MISSION_DROP; a.mission.hopper_valid=1; out.hopper_us=2000;
    rc.mode=RC_SAVE;
    Autopilot_Update(&a,&out,&limits,&rc,ch,1,&g,&o,14401);
    assert(out.hopper_us==1000 && out.motor_us==1500 && !a.mission.session);
}
static void reverse_to_go(void) {
    Autopilot a; Autopilot_Init(&a,0,0);
    ActuatorState out={0}; RcState rc={.mode=RC_MANUAL};
    uint16_t ch[10]={1500,1500,1000};
    Waypoints_SelectNearest(&a.waypoints,origin,500);
    assert(Waypoints_Save(&a.waypoints,0,origin,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&a.waypoints,1,Nav_Project(origin,40,0),APPROACH_STRAIGHT));
    for(uint32_t t=0;t<=700;t+=20) {
        GPS_Data g=gps_at(0,0,t); OrientationData o=MockOrientation(0,0,t);
        if(t==180) ch[1]=1300;
        if(t==200) { out.esc_blocked=ESC_BLOCK_FORWARD; ch[2]=2000; }
        if(t==220) rc.mode=RC_SAVE;
        if(t==240) { rc.mode=RC_GO; rc.command_count=1; rc.last_command=4; rc.command_point=1; }
        if(t==700) out.esc_blocked=0;
        Autopilot_Update(&a,&out,&actuator_config,&rc,ch,1,&g,&o,t);
        if(t==180) assert(out.motor_us==1300);
        if(t==200) assert(a.course_hold.reason==SCH_REASON_STOP && out.ch2_blocked);
        if(t>=200 && t<700) assert(out.motor_us==1500 && a.mission.motor==0);
        if(t>=240) assert(a.mission.session);
        if(t==660) assert(Autopilot_TraceRead(&a,0)->motor_us==1500);
    }
    /* A mission starts its normal slew from rest after the dwell. */
    assert(out.motor_us>1500 && out.motor_us<=1503);
}
int main(void) {
    navigation(); course_hold(); missions(); storage(); scan(); core(); reverse_to_go();
    puts("autopilot: navigation, SCH, missions, failsafe, settings, storage, arbitration PASS");
}
