#include "bench_simulator.h"
#include "autopilot_state.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static RcFrame radio;
static void tick(Autopilot *a,uint32_t now,uint8_t valid,uint16_t mode,uint16_t ch3) {
    radio.valid=valid;
    radio.received_ms=now;
    ++radio.sequence;
    radio.channels[8]=mode;
    radio.channels[2]=ch3;
    RC_UpdateFrame(&rc_state,&rc_config,&radio,now);
    BenchSimulator_Process(a,now);
    if(!bench_simulator_enabled) {
        GPS_Data gps={0}; OrientationData imu={0};
        Autopilot_Update(a,&actuator_state,&actuator_config,&rc_state,radio.channels,
                         rc_state.frame_valid,&gps,&imu,now);
    }
}
static void fixture(Autopilot *a) {
    Autopilot_Init(a,0,0);
    NavPoint base={500000000,300000000};
    Waypoints_SelectNearest(&a->waypoints,base,500);
    assert(Waypoints_Save(&a->waypoints,0,base,APPROACH_STRAIGHT));
    assert(Waypoints_Save(&a->waypoints,1,Nav_Project(base,40,0),APPROACH_RIGHT));
    a->waypoints.dirty=0;
    a->mode=RC_MANUAL;
    rc_state=(RcState){.mode=RC_MANUAL,.confirmed_mode=RC_MANUAL,.command_count=5};
    a->command_seen=5;
    actuator_state=(ActuatorState){.manual=1,.armed=1,.motor_us=1800,
        .rudder_us=1600,.hopper_us=2000,.hopper_source=2};
    radio=(RcFrame){.channels={1500,1500,1000,1500,1500,1000,1500,1500,1000,1000},.valid=1};
}
int main(void) {
    Autopilot a;
    fixture(&a);
    WaypointStore old=a.waypoints;
    bench_simulator_enabled=1;
    BenchSimulator_Process(&a,10);
    assert(!actuator_state.armed && actuator_state.motor_us==1500);
    assert(actuator_state.hopper_us==0);
    assert(orientation_data.simulated);
    /* A genuine Save gesture is decoded while the control update is parked. */
    for(uint32_t t=20;t<=500;t+=10) tick(&a,t,1,1500,1000);
    radio.channels[0]=1900;
    for(uint32_t t=510;t<=620;t+=10) tick(&a,t,1,1500,1000);
    assert(rc_state.command_count==6);
    bench_simulator_enabled=0;
    tick(&a,630,1,1500,1000);
    assert(a.command_seen==rc_state.command_count && a.result_count==0);
    assert(memcmp(&old,&a.waypoints,sizeof(old))==0);
    assert(!actuator_state.armed && actuator_state.motor_us==1500 && !actuator_state.hopper_us);
    RC_UpdateFrame(&rc_state,&rc_config,&radio,631);
    assert(rc_state.mode==RC_INVALID && !rc_state.frame_fresh);
    /* Held CH3 cannot inherit the pre-bench manual permit. */
    radio.channels[0]=1500;
    for(uint32_t t=640;t<=1000;t+=10) {
        tick(&a,t,1,1000,1800);
        assert(!actuator_state.armed && actuator_state.motor_us==1500);
    }
    for(uint32_t t=1010;t<=1170;t+=10) tick(&a,t,1,1000,1000);
    assert(actuator_state.armed);
    tick(&a,1180,1,1000,1800);
    assert(actuator_state.motor_us==1900);
    /* A previously running automatic session must not resume after the bench;
       missing RC and an old opened hopper still produce parked outputs. */
    fixture(&a);
    a.mission.session=1; a.mission.state=MISSION_TRAVEL; a.mission.motor=.4f;
    a.mission.hopper_valid=1;
    bench_simulator_enabled=1; BenchSimulator_Process(&a,1200);
    rc_state.command_count+=2;
    bench_simulator_enabled=0; tick(&a,1210,0,2000,1800);
    assert(!a.mission.session && !a.scan.active);
    assert(a.command_seen==rc_state.command_count);
    assert(!actuator_state.armed && actuator_state.motor_us==1500 && !actuator_state.hopper_us);
    puts("bench transitions: held throttle, queued Save, hopper, missing RC/session PASS");
    return 0;
}
