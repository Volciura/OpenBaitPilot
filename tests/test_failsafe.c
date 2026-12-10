#include "autopilot.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const NavPoint origin = {500000000, 300000000};
static const uint16_t channels[10] = {1500,1500,1000,1500,1500,1000,1000,1000,2000,1000};

static GPS_Data gps_at(uint32_t now) {
    return (GPS_Data){.latitude_e7=origin.lat_e7, .longitude_e7=origin.lon_e7,
        .valid=1, .fix_quality=1, .satellites=10, .hdop=1,
        .motion_valid=1, .speed_mps=1, .rmc_ms=now, .gga_ms=now};
}
static OrientationData orientation_at(uint32_t now) {
    return (OrientationData){.heading_valid=1, .gyro_valid=1, .timestamp_ms=now};
}
static void tick(Autopilot *a, ActuatorState *out, RcState *rc, int linked, uint32_t now) {
    GPS_Data g=gps_at(now); OrientationData o=orientation_at(now);
    Autopilot_Update(a,out,&actuator_config,rc,channels,linked,&g,&o,now);
}
static void start_mission(Autopilot *a, uint32_t now) {
    Autopilot_Init(a,0,now);
    Waypoints_SelectNearest(&a->waypoints,origin,500);
    assert(Waypoints_Save(&a->waypoints,0,origin,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&a->waypoints,1,Nav_Project(origin,20,0),APPROACH_STRAIGHT));
    GPS_Data g=gps_at(now); OrientationData o=orientation_at(now);
    assert(Mission_Start(&a->mission,&a->waypoints,1,0,&g,&o,&a->settings,1,now)==AP_OK);
}
static void loss_without_mission(void) {
    for(unsigned mode=RC_MANUAL;mode<=RC_GO;++mode) {
        Autopilot a; Autopilot_Init(&a,0,100);
        ActuatorState out={0}; RcState rc={.mode=(RcMode)mode};
        tick(&a,&out,&rc,1,100); assert(!a.marker_on);
        tick(&a,&out,&rc,0,101);
        assert(a.marker_on && out.motor_us==1500 && out.rudder_us==1500);
        assert(a.failsafe_flags==AP_FAILSAFE_RC);
        for(uint32_t t=121;t<=1101;t+=20) {
            tick(&a,&out,&rc,0,t);
            assert(a.marker_on==((t-101)%1000<500));
        }
        tick(&a,&out,&rc,1,1102); assert(!a.marker_on && !a.failsafe_flags);
        rc.marker_lights_on=1;
        tick(&a,&out,&rc,0,1103); assert(a.marker_on);
        tick(&a,&out,&rc,0,1603); assert(!a.marker_on && rc.marker_lights_on);
        tick(&a,&out,&rc,1,1604); assert(a.marker_on && !a.failsafe_flags);
    }
}
static void rc_recovery(void) {
    Autopilot a; start_mission(&a,100);
    ActuatorState out={0}; RcState rc={.mode=RC_GO,.confirmed_mode=RC_GO,.candidate_mode=RC_GO};
    uint16_t ch[10]; for(unsigned i=0;i<10;++i) ch[i]=channels[i];
    tick(&a,&out,&rc,1,120);
    RC_Update(&rc,&rc_config,ch,0,140);
    tick(&a,&out,&rc,0,140); assert(a.mission.session);
    for(uint32_t t=160;t<=280;t+=20) {
        RC_Update(&rc,&rc_config,ch,1,t);
        tick(&a,&out,&rc,1,t);
        assert(a.mission.session && a.mission.state==MISSION_TRAVEL);
        assert((a.failsafe_flags==AP_FAILSAFE_RC)==(rc.mode!=RC_GO));
    }
    assert(rc.mode==RC_GO);
    /* A real SWC change must still cancel immediately, even during recovery. */
    RC_Update(&rc,&rc_config,ch,0,300); tick(&a,&out,&rc,0,300);
    ch[8]=1500;
    RC_Update(&rc,&rc_config,ch,1,320); tick(&a,&out,&rc,1,320);
    assert(!a.mission.session && !a.scan.active && out.motor_us==1500);
}
static void stopped_mission_stays_stopped(void) {
    Autopilot a; start_mission(&a,100);
    GPS_Data g=gps_at(120); OrientationData o=orientation_at(120); o.heading_valid=0;
    Mission_Update(&a.mission,&g,&o,&a.settings,1,0,120,.02f);
    assert(a.mission.state==MISSION_STOPPED && a.mission.reason==AP_NO_ORIENTATION);
    g=gps_at(140); o=orientation_at(140);
    Mission_Update(&a.mission,&g,&o,&a.settings,0,0,140,.02f);
    g=gps_at(160); o=orientation_at(160);
    Mission_Update(&a.mission,&g,&o,&a.settings,1,0,160,.02f);
    assert(a.mission.state==MISSION_STOPPED && a.mission.reason==AP_NO_ORIENTATION && a.mission.motor==0);
}
static void mixed_fault_permutations(void) {
    for(unsigned anchored=0;anchored<2;++anchored) {
        for(unsigned loss=0;loss<3;++loss) for(unsigned recovery=0;recovery<3;++recovery) {
            Autopilot a; start_mission(&a,0);
            GPS_Data g=gps_at(0); NavPoint here=Nav_Project(origin,10,0);
            g.latitude_e7=here.lat_e7; g.longitude_e7=here.lon_e7;
            OrientationData o=orientation_at(0);
            a.settings.home_anchor_enabled=(float)anchored;
            if(anchored) {
                a.mission.state=MISSION_ANCHOR; a.mission.target=origin;
                a.mission.point=0; a.mission.anchor_moving=1;
            }
            ActuatorState out={0}; RcState rc={.mode=RC_GO};
            for(uint32_t t=20;t<=100;t+=20) {
                g.rmc_ms=g.gga_ms=t; g.valid=1; o=orientation_at(t);
                if(t==40 || (t==20 && loss!=1) || (t==60 && recovery==1)) g.valid=0;
                if(t==40 || (t==20 && loss!=0) || (t==60 && recovery==0)) o.heading_valid=0;
                Autopilot_Update(&a,&out,&actuator_config,&rc,channels,0,&g,&o,t);
                if(t>=40) {
                    assert(a.mission.state==MISSION_STOPPED && a.mission.reason==AP_NO_ORIENTATION);
                    assert(!a.mission.gps_lost && out.motor_us==1500 && out.rudder_us==1500);
                    assert(a.failsafe_flags==(AP_FAILSAFE_RC|AP_FAILSAFE_ORIENTATION));
                }
            }
            /* A fresh, explicit valid command clears the latched stop. */
            assert(Mission_Start(&a.mission,&a.waypoints,1,0,&g,&o,&a.settings,1,100)==AP_OK);
            Mission_Update(&a.mission,&g,&o,&a.settings,1,0,100,.02f);
            assert(a.mission.state==MISSION_TRAVEL && a.mission.motor>0);
            a.mission.state=MISSION_HOME_REACHED;
            g.valid=0; o.heading_valid=0;
            Mission_Update(&a.mission,&g,&o,&a.settings,0,0,120,.02f);
            g.valid=1; o.heading_valid=1;
            Mission_Update(&a.mission,&g,&o,&a.settings,1,0,140,.02f);
            assert(a.mission.state==MISSION_HOME_REACHED && a.mission.motor==0);
        }
    }
}
static void navigation_failures(void) {
    for(unsigned failure=0;failure<4;++failure) {
        Autopilot a; start_mission(&a,100);
        ActuatorState out={0}; RcState rc={.mode=RC_GO};
        tick(&a,&out,&rc,1,120); assert(out.motor_us>1500);
        GPS_Data g=gps_at(121); OrientationData o=orientation_at(121);
        uint32_t now=121;
        if(failure==0) g.valid=0;
        if(failure==1) o.heading_valid=0;
        if(failure==2) { now=221; g=gps_at(now); o=orientation_at(now); }
        if(failure==3) { a.mission.leg_ms=121-(uint32_t)a.settings.leg_timeout_ms; now=140; g=gps_at(now); o=orientation_at(now); }
        Autopilot_Update(&a,&out,&actuator_config,&rc,channels,1,&g,&o,now);
        unsigned flag=failure==0?AP_FAILSAFE_GPS:failure==1?AP_FAILSAFE_ORIENTATION:AP_FAILSAFE_TIMEOUT;
        assert(a.mission.state==MISSION_STOPPED && out.motor_us==1500 && out.rudder_us==1500);
        assert(a.failsafe_flags==flag && a.marker_on);
        tick(&a,&out,&rc,1,now+500);
        assert(a.mission.state==MISSION_STOPPED && a.failsafe_flags==flag && !a.marker_on);
        /* Later GPS loss/recovery cannot restart a stop latched with RC. */
        g.valid=0;
        Autopilot_Update(&a,&out,&actuator_config,&rc,channels,0,&g,&o,now+520);
        tick(&a,&out,&rc,0,now+540);
        assert(a.mission.state==MISSION_STOPPED && out.motor_us==1500);
        assert(a.failsafe_flags==(flag|AP_FAILSAFE_RC));
        rc.mode=RC_SAVE; tick(&a,&out,&rc,1,now+560);
        assert(!a.failsafe_flags && !a.mission.session && !a.marker_on);
    }
    /* The agreed GPS-only recovery to Home without RC still works. */
    Autopilot a; start_mission(&a,100);
    ActuatorState out={0}; RcState rc={.mode=RC_GO};
    tick(&a,&out,&rc,0,120);
    GPS_Data g=gps_at(121); g.valid=0; OrientationData o=orientation_at(121);
    Autopilot_Update(&a,&out,&actuator_config,&rc,channels,0,&g,&o,121);
    assert(a.failsafe_flags==(AP_FAILSAFE_RC|AP_FAILSAFE_GPS) && out.motor_us==1500);
    tick(&a,&out,&rc,0,140);
    assert(a.mission.state==MISSION_RETURN && a.failsafe_flags==AP_FAILSAFE_RC);
}
static void light_priority_and_wrap(void) {
    Autopilot a; start_mission(&a,100);
    RcState rc={.mode=RC_GO,.marker_lights_on=1};
    a.mission.marker_override=1; a.mission.marker_on=0;
    Autopilot_UpdateIndicators(&a,&rc,1,100); assert(!a.marker_on);
    uint32_t start=UINT32_MAX-200U;
    Autopilot_UpdateIndicators(&a,&rc,0,start); assert(a.marker_on);
    Autopilot_UpdateIndicators(&a,&rc,0,start+499U); assert(a.marker_on);
    a.mission.marker_on=1;
    Autopilot_UpdateIndicators(&a,&rc,0,start+500U); assert(!a.marker_on);
    Autopilot_UpdateIndicators(&a,&rc,0,start+1000U); assert(a.marker_on);
    Autopilot_UpdateIndicators(&a,&rc,1,start+1001U); assert(a.marker_on && !a.failsafe_flags);
    a.mission.marker_override=0; rc.marker_lights_on=0;
    Autopilot_UpdateIndicators(&a,&rc,1,start+1002U); assert(!a.marker_on);
    /* Parked bench mode skips Autopilot_Update: a stale recovery flag must
       not keep blinking after RC_Update has reconfirmed Go. */
    a.rc_recovering=1; rc.confirmed_mode=rc.candidate_mode=RC_GO;
    Autopilot_UpdateIndicators(&a,&rc,1,start+1003U);
    assert(!a.failsafe_flags && !a.marker_on);
}
static void settings_failure(void) {
    Autopilot a; start_mission(&a,100);
    ActuatorState out={0}; RcState rc={.mode=RC_GO};
    tick(&a,&out,&rc,1,120);
    a.settings.heading_kp=NAN;
    tick(&a,&out,&rc,1,121);
    assert(!a.mission.session && out.motor_us==1500 && a.marker_on);
    assert(a.failsafe_flags==AP_FAILSAFE_SETTINGS);
    rc.mode=RC_SAVE; tick(&a,&out,&rc,0,621);
    assert(!a.rc_ok && a.mode==RC_SAVE && !a.marker_on);
    assert(a.failsafe_flags==(AP_FAILSAFE_SETTINGS|AP_FAILSAFE_RC));
    AP_SettingsDefault(&a.settings); tick(&a,&out,&rc,1,622);
    assert(!a.failsafe_flags && !a.marker_on);
    ActuatorConfig limits=actuator_config; limits.auto_motor_max=1500;
    GPS_Data g=gps_at(640); OrientationData o=orientation_at(640);
    Autopilot_Update(&a,&out,&limits,&rc,channels,1,&g,&o,640);
    assert(a.failsafe_flags==AP_FAILSAFE_SETTINGS && a.marker_on && out.motor_us==1500);
}
int main(void) {
    loss_without_mission(); rc_recovery(); stopped_mission_stays_stopped();
    navigation_failures(); mixed_fault_permutations(); light_priority_and_wrap(); settings_failure();
    puts("failsafe: lights, mode recovery, GPS/IMU/timeouts, latched stops, settings, tick wrap PASS");
    return 0;
}
