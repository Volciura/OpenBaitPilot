#include "autopilot.h"
#include "support/mock_orientation.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static const NavPoint origin={500000000,300000000};
static const uint16_t channels[10]={1500,1500,1000,1500,1500,1000,1000,1000,2000,1000};
static GPS_Data fix(NavPoint p,uint32_t t) {
    return (GPS_Data){.latitude_e7=p.lat_e7,.longitude_e7=p.lon_e7,.valid=1,.fix_quality=1,
        .satellites=10,.hdop=1,.motion_valid=1,.course_valid=1,.rmc_ms=t,.gga_ms=t,.last_update_ms=t};
}
static void init(Autopilot *a) {
    Autopilot_Init(a,0,0);
    Waypoints_SelectNearest(&a->waypoints,origin,500);
    assert(Waypoints_Save(&a->waypoints,0,origin,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&a->waypoints,1,Nav_Project(origin,15,0),APPROACH_STRAIGHT));
    a->mode=RC_GO; a->rc_ok=a->gps_ok=1;
}
static void scan_preflight(void) {
    Autopilot a; init(&a);
    a.settings.max_mission_distance_m=20;
    GPS_Data g=fix(origin,0); OrientationData o=MockOrientation(0,0,0);
    assert(Mission_Start(&a.mission,&a.waypoints,1,1,&g,&o,&a.settings,1,0)==AP_OK);
    a.mission.hopper_valid=1; a.mission.hopper_us=2000; a.mission.phase_ms=123;
    NavPoint corners[4]={origin,Nav_Project(origin,17,0),Nav_Project(origin,17,5),Nav_Project(origin,-8,5)};
    Mission before=a.mission; ScanPlan old=a.scan;
    assert(Autopilot_StartScan(&a,corners,&g,&o,0)==AP_BAD_MODE);
    assert(!memcmp(&before,&a.mission,sizeof(before)) && !memcmp(&old,&a.scan,sizeof(old)) && !a.close_hopper);
    /* B2: no scan may silently cancel an RC task, including a latched fault. */
    NavPoint good[4]={origin,Nav_Project(origin,15,0),Nav_Project(origin,15,5),Nav_Project(origin,0,5)};
    assert(Autopilot_StartScan(&a,good,&g,&o,0)==AP_BAD_MODE);
    assert(!memcmp(&before,&a.mission,sizeof(before)) && !a.close_hopper);
    MissionState busy[]={MISSION_APPROACH,MISSION_TRAVEL,MISSION_DROP,MISSION_CONFIRM,
        MISSION_RETURN,MISSION_WAIT_RC,MISSION_ANCHOR,MISSION_STOPPED};
    a.mission.hopper_valid=0;
    for(unsigned i=0;i<sizeof(busy)/sizeof(*busy);++i) {
        a.mission.state=busy[i]; before=a.mission;
        assert(Autopilot_StartScan(&a,good,&g,&o,0)==AP_BAD_MODE);
        Autopilot_StopScan(&a);
        assert(!memcmp(&before,&a.mission,sizeof(before)) && !a.scan.active && !a.close_hopper);
    }
    Mission_Cancel(&a.mission);
    assert(Autopilot_StartScan(&a,corners,&g,&o,0)==AP_TOO_FAR);
    assert(!a.mission.session && !a.scan.active);
    assert(Autopilot_StartScan(&a,good,&g,&o,0)==AP_OK);
    assert(Autopilot_StartScan(&a,good,&g,&o,0)==AP_OK);
    assert(a.scan.active && !a.close_hopper && a.command_status.trip_type==AP_TRIP_SCAN);
    before=a.mission; old=a.scan;
    assert(Autopilot_StartScan(&a,corners,&g,&o,0)==AP_TOO_FAR);
    assert(!memcmp(&before,&a.mission,sizeof(before)) && !memcmp(&old,&a.scan,sizeof(old)));
    /* Current position is inside Home's circle, but too far from first leg. */
    g=fix(Nav_Project(origin,-15,0),0);
    NavPoint away[4]={Nav_Project(origin,10,0),Nav_Project(origin,15,0),
        Nav_Project(origin,15,5),Nav_Project(origin,10,5)};
    assert(Autopilot_StartScan(&a,away,&g,&o,0)==AP_TOO_FAR);
    assert(!memcmp(&before,&a.mission,sizeof(before)) && !memcmp(&old,&a.scan,sizeof(old)));
}
static void scan_drift(void) {
    Autopilot a; init(&a); a.settings.max_mission_distance_m=20;
    NavPoint corners[4]={origin,Nav_Project(origin,19.5f,0),Nav_Project(origin,19.5f,2),Nav_Project(origin,0,2)};
    GPS_Data g=fix(origin,0); OrientationData o=MockOrientation(0,0,0);
    assert(Autopilot_StartScan(&a,corners,&g,&o,0)==AP_OK);
    /* Within arrival radius of first point, with enough drift to make the next
       leg exceed20m. Re-check from the measured position must stop the scan. */
    NavPoint drift=Nav_Project(origin,-.8f,0);
    g=fix(drift,20); o=MockOrientation(0,0,20);
    RcState rc={.mode=RC_GO}; ActuatorState out={0};
    Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,20);
    assert(!a.scan.active && a.scan.index==1);
    assert(a.mission.state==MISSION_STOPPED && a.mission.reason==AP_TOO_FAR);
    assert(out.motor_us==1500 && out.rudder_us==1500 && !a.mission.hopper_valid);
    assert(a.failsafe_flags&AP_FAILSAFE_NAVIGATION);
    for(uint32_t t=40;t<=200;t+=20) {
        g=fix(origin,t); o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&actuator_config,&rc,channels,0,&g,&o,t);
        assert(a.mission.state==MISSION_STOPPED && out.motor_us==1500 && a.scan.index==1);
    }
}
static void command_diagnostics(void) {
    Autopilot a; init(&a); ActuatorState out={0};
    RcState rc={.mode=RC_GO,.selected_point=1,.command_point=1,.last_command=3,.command_count=1};
    GPS_Data g=fix(origin,20); OrientationData o=MockOrientation(0,0,20);
    Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,20);
    assert(a.command_status.target_point==1 && a.command_status.trip_type==AP_TRIP_DELIVERY);
    rc.selected_point=rc.command_point=2; ++rc.command_count;
    for(uint32_t t=40;t<=100;t+=20) {
        g=fix(origin,t); o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,t);
        assert(a.command_status.selected_point==2 && a.command_status.target_point==1);
        assert(a.command_status.target_active && a.command_status.command_result==AP_NO_POINT);
        assert(a.command_status.command_type==3 && a.command_status.command_point==2);
        assert(a.command_status.command_sequence==2 && a.command_status.command_ms==40);
        assert(a.mission.reason==AP_OK && a.mission.delivery);
    }
    rc.selected_point=rc.command_point=0; ++rc.command_count;
    g=fix(origin,120); o=MockOrientation(0,0,120);
    Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,120);
    assert(a.command_status.target_point==0 && a.command_status.trip_type==AP_TRIP_RETURN);
    assert(a.command_status.command_result==AP_OK && !a.mission.delivery);
    for(uint32_t t=140;t<=1140;t+=20) {
        g=fix(origin,t); o=MockOrientation(0,0,t);
        Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,t);
    }
    assert(a.mission.state==MISSION_HOME_REACHED && !a.command_status.target_active);
    assert(a.command_status.trip_type==AP_TRIP_NONE && a.command_status.command_result==AP_OK);
    NavPoint corners[4]={origin,Nav_Project(origin,15,0),Nav_Project(origin,15,5),Nav_Project(origin,0,5)};
    assert(Autopilot_StartScan(&a,corners,&g,&o,1140)==AP_OK);
    assert(a.command_status.target_point==255 && a.command_status.target_active && a.command_status.trip_type==AP_TRIP_SCAN);
    /* Accepted RC replacement retains its precedence over scanning. */
    rc.selected_point=rc.command_point=1; rc.last_command=4; ++rc.command_count;
    g=fix(origin,1160); o=MockOrientation(0,0,1160);
    Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,1160);
    assert(!a.scan.active && a.command_status.target_point==1 && a.command_status.trip_type==AP_TRIP_GOTO);
    Autopilot_StopScan(&a); assert(a.mission.session && a.mission.point==1);
    a.mission.state=MISSION_COMPLETE;
    g=fix(origin,1180); o=MockOrientation(0,0,1180);
    Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,1180);
    assert(!a.command_status.target_active && a.command_status.trip_type==AP_TRIP_NONE);
}
static void sentinel_live_values(void) {
    Autopilot a; init(&a); ActuatorState out={0};
    RcState rc={.mode=RC_SAVE,.frame_tracked=1,.frame_seen=1};
    for(unsigned i=0;i<14;++i) rc.sampled_channels[i]=1500;
    rc.sampled_channels[2]=1000;
    GPS_Data g=fix(origin,20); OrientationData o=MockOrientation(0,0,20);
    Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,20);
    assert(a.last_rc_channels_valid==14);
    AP_Settings settings=a.settings;
    settings.ibus_fs_channel=14; settings.ibus_fs_value=1490; settings.ibus_fs_tolerance=10;
    assert(Autopilot_ApplySettings(&a,&settings)==AP_BAD_SETTINGS);
    assert(!a.settings.ibus_fs_channel);
    settings.ibus_fs_value=1510;
    assert(Autopilot_ApplySettings(&a,&settings)==AP_BAD_SETTINGS);
    settings.ibus_fs_value=1489;
    assert(Autopilot_ApplySettings(&a,&settings)==AP_OK);
    settings.ibus_fs_channel=0;
    assert(Autopilot_ApplySettings(&a,&settings)==AP_OK);
}
int main(void) {
    scan_preflight(); scan_drift(); command_diagnostics(); sentinel_live_values();
    puts("audit core: scan preflight, transactional replacement and command diagnostics PASS");
}
