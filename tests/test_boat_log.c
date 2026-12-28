#include "boat_log.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

_Static_assert(BOAT_LOG_TRACE_SIZE==60 && BOAT_LOG_SIZE==100,"onboard record layout");

static uint16_t u16(const uint8_t *p) { return p[0]|(uint16_t)p[1]<<8; }
static uint32_t u32(const uint8_t *p) { return u16(p)|(uint32_t)u16(p+2)<<16; }
static float f32(const uint8_t *p) {
    uint32_t bits=u32(p);
    float f;
    memcpy(&f,&bits,4);
    return f;
}
static void sentence(GPS_Parser *p,const char *body,uint32_t now) {
    unsigned sum=0;
    for(const char *q=body;*q;++q) sum^=(unsigned char)*q;
    char line[128];
    snprintf(line,sizeof line,"$%s*%02X\r\n",body,sum);
    for(const char *q=line;*q;++q) GPS_Feed(p,(uint8_t)*q,now);
}
static void test_measurements(void) {
    Autopilot a;
    Autopilot_Init(&a,NULL,0);
    a.settings.heading_offset_deg=12;
    a.settings.declination_deg=-3;
    a.command_status.trip_type=AP_TRIP_DELIVERY;
    a.command_status.target_point=6;
    a.mission.delivery=1;
    GPS_Parser parser={0};
    sentence(&parser,"GNRMC,235959.999999999,A,5000.000,S,03000.000,W,1.6,278.5,311226,,,A",UINT32_MAX-99);
    sentence(&parser,"GNGGA,235959.999999999,5000.000,S,03000.000,W,1,09,0.9,115.0,M,0.0,M,,",UINT32_MAX-19);
    GPS_Data *g=&parser.data;
    assert(g->valid && g->epoch_tracked && GPS_FixTime(g)!=g->rmc_ms);
    OrientationData o={.heading_deg=357,.yaw_rate_dps=-8.5f,.heading_valid=1,.gyro_valid=1,.timestamp_ms=11};
    Power_Data power={.voltage_v=11.25f,.current_a=2.75f,.valid=1};
    uint8_t buf[BOAT_LOG_SIZE+2],*out=buf+1;
    memset(buf,0xac,sizeof buf);
    uint32_t last=0;
    assert(!BoatLog_PackNext(out,&last,&a,g,&o,&power,20) && !last);
    for(unsigned i=0;i<sizeof buf;++i) assert(buf[i]==0xac);
    a.trace.sequence=0x12345678;
    a.trace.next=1; a.trace.count=1;
    a.trace.records[0]=(AP_TraceRecord){.sequence=a.trace.sequence,.timestamp_ms=20,
        .latitude_e7=g->latitude_e7,.longitude_e7=g->longitude_e7,.speed_mps=1.25f,
        .heading_deg=357,.desired_deg=345,.cross_track_m=-1.5f,.distance_m=19.25f,
        .motor_us=1501,.rudder_us=1700,.hopper_us=1900,.gps_age_ms=120,.imu_age_ms=9,
        .mode=RC_GO,.rc_ok=1,.gps_ok=1,.mission_state=MISSION_TRAVEL,.mission_reason=AP_OK,
        .failsafe_flags=0,.power_flags=POWER_LOW,.orientation_ok=1};
    Autopilot saved;
    memcpy(&saved,&a,sizeof a);
    assert(BoatLog_PackNext(out,&last,&a,g,&o,&power,20));
    assert(!memcmp(&saved,&a,sizeof a));
    assert(last==0x12345678 && u32(out)==last && u32(out+4)==last && u16(out+8)==1 && u32(out+10)==20);
    assert((int32_t)u32(out+14)==-500000000 && (int32_t)u32(out+18)==-300000000);
    assert(f32(out+22)==1.25f && f32(out+26)==357 && f32(out+30)==345);
    assert(f32(out+34)==-1.5f && f32(out+38)==19.25f);
    assert(u16(out+42)==1501 && u16(out+44)==1700 && u16(out+46)==1900);
    assert(u16(out+48)==120 && u16(out+50)==9);
    const uint8_t status[]={RC_GO,1,1,MISSION_TRAVEL,AP_OK,0,POWER_LOW,1};
    assert(!memcmp(out+52,status,sizeof status));
    assert(f32(out+60)==6 && f32(out+64)==-8.5f && f32(out+68)==278.5f && f32(out+72)==.9f);
    assert(f32(out+76)==11.25f && f32(out+80)==2.75f);
    assert(u32(out+84)==40 && u32(out+88)==20261231 && u32(out+92)==86399999);
    assert(out[96]==9 && out[97]==MANEUVER_LOADED && out[98]==AP_TRIP_DELIVERY && out[99]==6);
    assert(buf[0]==0xac && buf[sizeof buf-1]==0xac);
    uint8_t saved_packet[BOAT_LOG_SIZE];
    memcpy(saved_packet,out,sizeof saved_packet);
    a.mission.unloaded=1;
    o.yaw_rate_dps=7;
    assert(!BoatLog_PackNext(out,&last,&a,g,&o,&power,30) && !memcmp(out,saved_packet,sizeof saved_packet));
    a.trace.next=2; a.trace.count=2;
    a.trace.records[1]=a.trace.records[0];
    a.trace.records[1].sequence=++a.trace.sequence;
    a.trace.records[1].timestamp_ms=40;
    a.trace.records[1].gps_age_ms=140;
    a.trace.records[1].imu_age_ms=29;
    assert(BoatLog_PackNext(out,&last,&a,g,&o,&power,40) && out[97]==MANEUVER_EMPTY && f32(out+64)==7);
    /* GET_TRACE retains the requested historical record and reports the live head. */
    BoatLog_PackTrace(out,&a.trace,&a.trace.records[0]);
    assert(u32(out)==last-1 && u32(out+4)==last && u16(out+8)==2);
    assert(!memcmp(out+10,saved_packet+10,50) && f32(out+64)==7);
}
static void test_invalid_and_wrap(void) {
    Autopilot a;
    Autopilot_Init(&a,NULL,0);
    GPS_Data g={.rmc_ms=57,.course_valid=1,.course_deg=7,.hdop=1,.satellites=4};
    OrientationData o={.heading_valid=1,.gyro_valid=1,.timestamp_ms=90000,.simulated=1};
    Power_Data power={.voltage_v=11,.current_a=2};
    uint32_t last=UINT32_MAX;
    uint8_t out[BOAT_LOG_SIZE];
    a.trace.sequence=1; a.trace.count=1; a.trace.next=1; a.trace.records[0].sequence=1;
    assert(BoatLog_PackNext(out,&last,&a,&g,&o,&power,90000) && last==1);
    for(unsigned i=60;i<=80;i+=4) assert(isnan(f32(out+i)));
    assert(u32(out+84)==89943 && !u32(out+88) && !u32(out+92));
    assert(out[96]==4 && out[97]==MANEUVER_UNKNOWN);
    power.valid=g.valid=1;
    g.course_deg=360; g.hdop=INFINITY; power.voltage_v=-1; power.current_a=NAN;
    o.simulated=0;
    a.trace.records[0].sequence=++a.trace.sequence;
    assert(BoatLog_PackNext(out,&last,&a,&g,&o,&power,91000));
    for(unsigned i=60;i<=80;i+=4) assert(isnan(f32(out+i)));
    g.course_deg=0; g.hdop=8; power.voltage_v=INFINITY; power.current_a=0;
    a.trace.records[0].sequence=++a.trace.sequence;
    assert(BoatLog_PackNext(out,&last,&a,&g,&o,&power,92000));
    assert(f32(out+68)==0 && f32(out+72)==8 && isnan(f32(out+76)) && f32(out+80)==0);
}
static void test_control_loop(void) {
    Autopilot a;
    Autopilot_Init(&a,NULL,0);
    ActuatorState actuators={0};
    RcState rc={.mode=RC_SAVE};
    GPS_Data g={0};
    OrientationData o={0};
    Power_Data power={.valid=1,.voltage_v=12};
    uint16_t ch[10]={1500,1500,1000,1500,1500,1000,1000,1000,1500,1000};
    uint32_t last=0;
    uint8_t out[BOAT_LOG_SIZE];
    for(uint32_t t=0;t<=14000;t+=20) {
        Autopilot_PublishPower(&a,&power,t);
        Autopilot_Update(&a,&actuators,&actuator_config,&rc,ch,1,&g,&o,t);
        int packed=BoatLog_PackNext(out,&last,&a,&g,&o,&power,t);
        assert(packed==(t%200==0));
        if(packed) assert(u32(out+10)==t && u32(out)==t/200+1 && f32(out+76)==12);
    }
    assert(u16(out+8)==AP_TRACE_CAPACITY && last==71);
    Autopilot_Update(&a,&actuators,&actuator_config,&rc,ch,0,&g,&o,14001);
    assert(BoatLog_PackNext(out,&last,&a,&g,&o,&power,14001) && last==72);
    assert(out[57]==AP_FAILSAFE_RC && u32(out+10)==14001);
}
int main(void) {
    test_measurements();
    test_invalid_and_wrap();
    test_control_loop();
    puts("Boat log: GET_TRACE layout, UTC, validity, ring rollover and failsafe OK");
}
