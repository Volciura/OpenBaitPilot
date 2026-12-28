#include "autopilot.h"
#include "loop_guard.h"
#include "support/mock_orientation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static const NavPoint origin={500000000,300000000};
static GPS_Data fix(float n,float e,uint32_t t) {
    NavPoint p=Nav_Project(origin,n,e);
    return (GPS_Data){.latitude_e7=p.lat_e7,.longitude_e7=p.lon_e7,.speed_mps=3,
        .hdop=1,.rmc_ms=t,.gga_ms=t,.last_update_ms=t,.valid=1,.fix_quality=1,
        .satellites=10,.motion_valid=1,.course_valid=1};
}
static void power(PowerSafety *s,AP_Settings *c,float v,float a,uint32_t t) {
    Power_Data p={.valid=1,.voltage_v=v,.current_a=a};
    PowerSafety_Publish(s,&p,t); PowerSafety_Update(s,c,t);
}
static void power_tests(void) {
    AP_Settings c; AP_SettingsDefault(&c); PowerSafety s={0};
    assert(c.battery_rtl_v==0 && c.battery_stop_v==0 && c.overcurrent_a==0);
    PowerSafety_Update(&s,&c,0); assert(s.flags==POWER_SAFE);
    power(&s,&c,0,200,10000); assert(s.flags==POWER_SAFE);
    c.battery_rtl_v=11; c.battery_stop_v=10; c.battery_delay_ms=500; c.overcurrent_a=30;
    PowerSafety_Update(&s,&c,10001); assert(s.flags==POWER_UNAVAILABLE);
    power(&s,&c,10.8f,2,10100); assert(!s.flags);
    power(&s,&c,10.8f,2,10599); assert(!s.flags);
    power(&s,&c,10.8f,2,10600); assert(s.flags==POWER_LOW);
    power(&s,&c,11.1f,2,10601); assert(s.flags==POWER_LOW);
    power(&s,&c,11.4f,2,10602); assert(!s.flags);
    power(&s,&c,9.8f,2,11000); power(&s,&c,9.8f,2,11500);
    assert(s.flags==(POWER_LOW|POWER_CRITICAL));
    power(&s,&c,12,2,11600); assert(!s.flags); /* Advisory: no Save acknowledgement. */
    power(&s,&c,12,31,12000); power(&s,&c,12,31,13000);
    assert(s.flags==POWER_OVERCURRENT);
    power(&s,&c,12,28,13001); assert(s.flags==POWER_OVERCURRENT);
    power(&s,&c,12,26,13002); assert(!s.flags);
    PowerSafety_Update(&s,&c,13502); assert(s.flags==POWER_UNAVAILABLE);
    memset(&s,0,sizeof(s));
    power(&s,&c,10.8f,2,UINT32_MAX-200U);
    power(&s,&c,10.8f,2,299); assert(s.flags==POWER_LOW);
    c.battery_stop_v=12; assert(!AP_SettingsValid(&c));
}
static void start(Mission *m,AP_Settings *c,int delivery) {
    GPS_Data g=fix(0,0,0); OrientationData o=MockOrientation(0,0,0);
    Waypoint target={Nav_Project(origin,100,0),1,APPROACH_STRAIGHT},home={origin,1,APPROACH_STRAIGHT};
    assert(Mission_StartTarget(m,&target,&home,1,delivery,&g,&o,c,1,0)==AP_OK);
}
static void step(Mission *m,AP_Settings *c,float n,float e,uint32_t t) {
    GPS_Data g=fix(n,e,t); OrientationData o=MockOrientation(0,0,t);
    Mission_Update(m,&g,&o,c,1,1,t,.02f);
}
static void mission_tests(void) {
    AP_Settings c; AP_SettingsDefault(&c); Mission m={0};
    start(&m,&c,1); step(&m,&c,99.5f,0,20);
    assert(m.state==MISSION_DROP && m.motor==0 && m.hopper_valid && m.hopper_us==c.hopper_open_us);
    /* Credible position gates arrival, not speed; invalid GPS never opens. */
    start(&m,&c,1); GPS_Data g=fix(99.5f,0,20); OrientationData o=MockOrientation(0,0,20);
    Mission_Update(&m,&g,&o,&c,0,1,20,.02f);
    assert(m.state==MISSION_STOPPED && !m.hopper_valid && m.motor==0);
    start(&m,&c,0); step(&m,&c,99.5f,0,20);
    g=fix(99.5f,0,20); o=MockOrientation(0,0,1020);
    Mission_Update(&m,&g,&o,&c,1,1,1020,.02f);
    assert(m.state==MISSION_TRAVEL && m.motor==0); /* Same fix cannot satisfy dwell. */
    step(&m,&c,99.5f,0,1020); assert(m.state==MISSION_COMPLETE);
    start(&m,&c,0); step(&m,&c,10,c.mission_cross_track_m+1,20);
    assert(m.reason==AP_CROSS_TRACK && m.motor==0);
    g.valid=0; Mission_Update(&m,&g,&o,&c,0,0,40,.02f);
    step(&m,&c,10,0,60); assert(m.state==MISSION_STOPPED && m.reason==AP_CROSS_TRACK);
    start(&m,&c,0); step(&m,&c,1,0,20); step(&m,&c,1,0,30020);
    assert(m.reason==AP_NO_PROGRESS && m.motor==0);
    start(&m,&c,0); step(&m,&c,1,0,20); step(&m,&c,4,0,30000); step(&m,&c,4,0,30040);
    assert(m.state==MISSION_TRAVEL);
    start(&m,&c,0); step(&m,&c,c.max_mission_distance_m+10,0,20);
    assert(m.reason==AP_GEOFENCE && !m.motor);
    /* Throttle depends on fraction/heading, not measured GPS speed. */
    Mission other={0}; start(&m,&c,0); start(&other,&c,0);
    for(uint32_t t=20;t<=2000;t+=20) {
        g=fix(20,0,t); o=MockOrientation(0,0,t);
        Mission_Update(&m,&g,&o,&c,1,1,t,.02f);
        g.speed_mps=0; Mission_Update(&other,&g,&o,&c,1,1,t,.02f);
    }
    assert(m.motor==other.motor && fabsf(m.motor-c.cruise_fraction)<.0001f);
    o.simulated=1; assert(!Nav_OrientationValid(&o,&c,2000));
}
static void w32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i)); }
static void migration(void) {
    AP_Settings c,d; AP_SettingsDefault(&c); c.heading_kp=2.75f;
    WaypointStore w,copy; Waypoints_Init(&w); Waypoints_SelectNearest(&w,origin,500);
    assert(Waypoints_Save(&w,0,origin,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&w,1,Nav_Project(origin,50,0),APPROACH_LEFT));
    uint8_t b[AP_RECORD_MAX]; uint32_t gen;
    c.home_anchor_enabled=1;
    for(unsigned version=1;version<=2;++version) {
    size_t n=AP_RecordEncode(b,sizeof(b),&c,&w,123);
    size_t count=version==1?AP_SETTINGS_V1_COUNT:AP_SETTINGS_V2_COUNT;
    size_t cut=4*(ap_parameter_count-count),offset=20+4*count;
    memmove(b+offset,b+offset+cut,n-offset-cut); n-=cut;
    w32(b+4,version); w32(b+12,(uint32_t)n); w32(b+n-4,AP_Crc32(b,n-4));
    assert(AP_RecordDecode(b,n,&d,&copy,&gen));
    assert(gen==123 && d.heading_kp==2.75f && !d.battery_rtl_v && d.mission_cross_track_m==15);
    assert(d.home_anchor_enabled==0);
    assert(copy.lakes[0].points[1].side==APPROACH_LEFT);
    assert(copy.lakes[0].points[1].position.lat_e7==w.lakes[0].points[1].position.lat_e7);
    for(size_t i=0;i<n;++i) assert(!AP_RecordDecode(b,i,&d,&copy,&gen));
    b[n-1]^=1; assert(!AP_RecordDecode(b,n,&d,&copy,&gen));
    }
    size_t n=AP_RecordEncode(b,sizeof(b),&c,&w,124);
    assert(AP_RecordDecode(b,n,&d,&copy,&gen) && gen==124 && d.home_anchor_enabled==1);
}
static void home_arrival(void) {
    AP_Settings c; AP_SettingsDefault(&c);
    assert(c.home_anchor_enabled==0);
    assert(!AP_SettingsSet(&c,65,.5f) && !AP_SettingsSet(&c,65,NAN));
    for(unsigned anchor=0;anchor<=1;++anchor) for(unsigned rc=0;rc<=1;++rc) {
        assert(AP_SettingsSet(&c,65,(float)anchor));
        Mission m={0}; GPS_Data g=fix(0,0,0); OrientationData o=MockOrientation(0,0,0);
        Waypoint home={origin,1,APPROACH_STRAIGHT};
        assert(Mission_StartTarget(&m,&home,&home,0,1,&g,&o,&c,1,0)==AP_OK && !m.delivery);
        for(uint32_t t=20;t<=1020;t+=20) {
            g=fix(0,0,t); o=MockOrientation(0,0,t);
            Mission_Update(&m,&g,&o,&c,1,rc,t,.02f);
        }
        assert(m.state==(anchor?MISSION_ANCHOR:MISSION_HOME_REACHED));
        assert(m.event_count==1 && !m.motor && !m.hopper_valid);
        g=fix(5,0,1040); o=MockOrientation(0,0,1040);
        Mission_Update(&m,&g,&o,&c,1,0,1040,.02f);
        if(anchor) { assert(m.motor>0); continue; }
        assert(!m.motor);
        /* GPS loss/recovery, missing IMU, timeout, geofence and RC restoration
           cannot restart a completed Home arrival, even if the option changes. */
        c.home_anchor_enabled=1;
        for(uint32_t t=1060;t<200000;t+=20) {
            g=fix(1500,0,t); o=MockOrientation(0,0,t);
            unsigned valid=(t/1000)%2;
            if(!valid) o.heading_valid=0;
            Mission_Update(&m,&g,&o,&c,valid,(t/2000)%2,t,.02f);
            assert(m.state==MISSION_HOME_REACHED && !m.motor && !m.rudder && !m.hopper_valid);
            assert(m.event_count==1 && !m.gps_lost);
        }
        /* Only a fresh valid mission releases the latch. */
        Waypoint target={Nav_Project(origin,100,0),1,APPROACH_STRAIGHT};
        g=fix(0,0,200000); o=MockOrientation(0,0,200000);
        assert(Mission_StartTarget(&m,&target,&home,1,0,&g,&o,&c,1,200000)==AP_OK);
        Mission_Update(&m,&g,&o,&c,1,1,200000,.02f);
        assert(m.state==MISSION_TRAVEL && m.motor>0);
    }
    Autopilot a; Autopilot_Init(&a,0,0); ActuatorState out={0};
    RcState rc={.mode=RC_GO}; uint16_t ch[10]={1500,1500,1000,1500,1500,1000,1000,1000,2000,1000};
    GPS_Data g=fix(0,0,20); OrientationData o=MockOrientation(0,0,20);
    Autopilot_Update(&a,&out,&actuator_config,&rc,ch,0,&g,&o,20);
    assert(!a.mission.session && out.motor_us==1500 && a.failsafe_flags==AP_FAILSAFE_RC);
    Autopilot_Update(&a,&out,&actuator_config,&rc,ch,1,&g,&o,40);
    assert(!a.mission.session && out.motor_us==1500);
    assert(Waypoints_Save(&a.waypoints,0,origin,APPROACH_STRAIGHT));
    rc.command_count=1; rc.command_point=0; rc.last_command=3;
    for(uint32_t t=60;t<=1120;t+=20) {
        g=fix(0,0,t); o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&actuator_config,&rc,ch,1,&g,&o,t);
    }
    assert(a.mission.state==MISSION_HOME_REACHED && out.motor_us==1500);
    for(uint32_t t=1140;t<100000;t+=20) {
        g=fix(10,0,t); o=MockOrientation(0,0,t);
        if(t<3000) g.valid=0;
        Autopilot_Update(&a,&out,&actuator_config,&rc,ch,t>=90000,&g,&o,t);
        assert(a.mission.state==MISSION_HOME_REACHED && out.motor_us==1500);
        if(t<90000) assert(a.failsafe_flags==AP_FAILSAFE_RC);
    }
    rc.mode=RC_MANUAL;
    for(uint32_t t=100000;t<=100200;t+=20) {
        g=fix(10,0,t); o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&actuator_config,&rc,ch,1,&g,&o,t);
    }
    ch[1]=1700;
    Autopilot_Update(&a,&out,&actuator_config,&rc,ch,1,&g,&o,100220);
    assert(out.motor_us==1700 && out.armed && !a.mission.session);
}
static void power_is_advisory(void) {
    Autopilot a; Autopilot_Init(&a,0,0); ActuatorState out={0};
    RcState rc={.mode=RC_MANUAL}; uint16_t ch[10]={1500,1500,1000,1500,1500,1000,1000,1000,1000,1000};
    a.settings.overcurrent_a=30; a.settings.overcurrent_delay_ms=100;
    a.settings.battery_rtl_v=11; a.settings.battery_stop_v=10; a.settings.battery_delay_ms=500;
    for(uint32_t t=0;t<=800;t+=20) {
        Power_Data p={.valid=1,.voltage_v=t>=200?9.8f:12,.current_a=t>=200?35:0};
        Autopilot_PublishPower(&a,&p,t);
        if(t==180) ch[2]=1800;
        GPS_Data g=fix(0,0,t); OrientationData o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&actuator_config,&rc,ch,1,&g,&o,t);
        if(t>=180) assert(out.motor_us==1900 && out.armed && !a.failsafe_flags);
    }
    assert(a.power_safety.flags==(POWER_LOW|POWER_CRITICAL|POWER_OVERCURRENT));
    assert(Waypoints_Save(&a.waypoints,0,origin,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&a.waypoints,1,Nav_Project(origin,100,0),APPROACH_STRAIGHT));
    rc.mode=RC_GO; rc.command_count=1; rc.last_command=3; rc.command_point=1;
    for(uint32_t t=820;t<=900;t+=20) {
        Power_Data p={.valid=t<860,.voltage_v=9.8f,.current_a=35};
        Autopilot_PublishPower(&a,&p,t);
        GPS_Data g=fix(0,0,t); OrientationData o=MockOrientation(0,0,t);
        if(t==880) ++rc.command_count; /* Even unavailable power cannot veto Go. */
        Autopilot_Update(&a,&out,&actuator_config,&rc,ch,1,&g,&o,t);
        assert(a.result==AP_OK && a.mission.state==MISSION_TRAVEL && a.mission.point==1);
        assert(out.motor_us>1500 && a.mission.delivery && !a.failsafe_flags);
    }
    assert(a.power_safety.flags==POWER_UNAVAILABLE);
    assert(Autopilot_TraceRead(&a,0)->power_flags==POWER_UNAVAILABLE);
    GPS_Data g=fix(0,0,920); OrientationData o=MockOrientation(0,0,920);
    NavPoint corners[4]={origin,Nav_Project(origin,20,0),Nav_Project(origin,20,10),Nav_Project(origin,0,10)};
    assert(Autopilot_StartScan(&a,corners,&g,&o,920)==AP_BAD_MODE);
    assert(a.mission.delivery && a.mission.point==1 && !a.scan.active);
    Mission_Cancel(&a.mission);
    assert(Autopilot_StartScan(&a,corners,&g,&o,920)==AP_OK); /* Power still advisory. */
}
int main(void) {
    LoopGuard loop={0}; assert(LoopGuard_Check(&loop,5000));
    LoopGuard_Start(&loop,UINT32_MAX-50U); assert(LoopGuard_Complete(&loop,49));
    assert(!LoopGuard_Check(&loop,150)); assert(!LoopGuard_Complete(&loop,151) && loop.tripped);
    power_tests(); mission_tests(); migration(); home_arrival(); power_is_advisory();
    puts("safety: arrival/inertia, Home latch/anchor/manual, navigation, advisory power, watchdog, v1/v2 migration PASS");
}
