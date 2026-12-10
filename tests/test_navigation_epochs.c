#include "gps.h"
#include "mission.h"
#include "smart_course_hold.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const NavPoint origin={500000000,300000000};
static void sentence(GPS_Parser *p,const char *body,uint32_t now) {
    unsigned sum=0;
    for(const char *q=body;*q;++q) sum^=(unsigned char)*q;
    char line[160]; snprintf(line,sizeof line,"$%s*%02X\r\n",body,sum);
    for(const char *q=line;*q;++q) GPS_Feed(p,(uint8_t)*q,now);
}
static void rmc(GPS_Parser *p,const char *utc,const char *date,uint32_t now) {
    char body[140]; snprintf(body,sizeof body,
        "GNRMC,%s,A,5000.000,N,03000.000,E,1.6,0.0,%s,,,A",utc,date);
    sentence(p,body,now);
}
static void gga(GPS_Parser *p,const char *utc,unsigned sats,uint32_t now) {
    char body[140]; snprintf(body,sizeof body,
        "GNGGA,%s,5000.000,N,03000.000,E,1,%02u,0.9,115.0,M,0.0,M,,",utc,sats);
    sentence(p,body,now);
}
static void pair(GPS_Parser *p,const char *utc,const char *date,uint32_t now,int reverse) {
    if(reverse) { gga(p,utc,10,now); rmc(p,utc,date,now); }
    else { rmc(p,utc,date,now); gga(p,utc,10,now); }
}
static OrientationData imu(uint32_t now) {
    return (OrientationData){.heading_valid=1,.gyro_valid=1,.timestamp_ms=now};
}
static void parser_order_and_age(void) {
    AP_Settings c; AP_SettingsDefault(&c);
    for(int reverse=0;reverse<2;++reverse) {
        GPS_Parser p={0}; pair(&p,"120000.100000001","101226",100,reverse);
        assert(p.data.valid && p.data.fix_sequence==1 && p.data.measurement_date==20261210);
        assert(p.data.measurement_utc_ns==UINT64_C(43200100000001));
        assert(p.data.last_new_fix_ms==100 && Nav_GpsValid(&p.data,&c,100));
        for(uint32_t t=200;t<=4000;t+=100) {
            pair(&p,"120000.100000001","101226",t,!reverse);
            assert(p.data.fix_sequence==1 && p.data.rmc_ms==100 && p.data.gga_ms==100);
            assert(p.data.last_new_fix_ms==100 && p.data.last_rx_ms==t);
            if(t>1600) assert(!Nav_GpsValid(&p.data,&c,t));
        }
        assert(!p.data.valid && p.data.satellites==10); /* live no-fix telemetry */
        pair(&p,"120001.1","101226",4100,reverse);
        assert(p.data.valid && p.data.fix_sequence==2);
        pair(&p,"120001.100000001","101226",4120,!reverse);
        assert(p.data.fix_sequence==3); /* sub-millisecond UTC is not rounded away */
        pair(&p,"120001.100000000","101226",4140,reverse);
        assert(p.data.fix_sequence==3 && p.data.last_new_fix_ms==4120);
        /* Fresh GGA quality cannot be attached to the previous position. */
        gga(&p,"120002",20,4200);
        assert(p.data.fix_sequence==3 && p.data.satellites==10);
        rmc(&p,"120001.5","101226",4220);
        assert(p.data.fix_sequence==3 && p.data.satellites==10);
        rmc(&p,"120002","101226",4240);
        assert(p.data.fix_sequence==4 && p.data.satellites==20);
        pair(&p,"120001","101226",4300,reverse);
        pair(&p,"235959","091226",4320,reverse);
        assert(p.data.fix_sequence==4 && p.data.rmc_ms==4240 && p.backward_date_rejections);
        GPS_Refresh(&p,7000); assert(!p.data.valid && !Nav_GpsValid(&p.data,&c,7000));
        /* One missing sentence never renews a coherent solution. */
        rmc(&p,"120010","101226",7100); assert(!p.data.valid);
        rmc(&p,"120010","101226",10000); gga(&p,"120010",10,10000);
        assert(!p.data.valid && p.data.fix_sequence==4);
        pair(&p,"120011","101226",10020,reverse);
        assert(p.data.valid && p.data.fix_sequence==5);
    }
}
static void midnight_restart_and_invalid(void) {
    for(int reverse=0;reverse<2;++reverse) {
        GPS_Parser same_time={0}; pair(&same_time,"120000","101226",100,reverse);
        if(reverse) {
            gga(&same_time,"120000",11,110);
            assert(same_time.data.fix_sequence==1);
            rmc(&same_time,"120000","111226",120);
        } else {
            rmc(&same_time,"120000","111226",110);
            assert(same_time.data.fix_sequence==1); /* no reuse of yesterday's GGA */
            gga(&same_time,"120000",11,120);
        }
        assert(same_time.data.fix_sequence==2 && same_time.data.satellites==11);
        GPS_Parser p={0}; uint32_t before=UINT32_MAX-100U;
        pair(&p,"235959.900","311226",before,reverse);
        pair(&p,"000000.100","010127",99,!reverse);
        assert(p.data.valid && p.data.measurement_date==20270101 && p.data.fix_sequence==2);
        assert(p.data.last_new_fix_ms==99);
        GPS_Refresh(&p,500); assert(p.data.valid);
        pair(&p,"235959.950","311226",600,reverse);
        assert(p.data.fix_sequence==2);
        GPS_Discard(&p); assert(!p.data.valid);
        pair(&p,"000000.100","010127",700,reverse);
        assert(!p.data.valid && p.data.fix_sequence==2);
        pair(&p,"000000.200","010127",720,!reverse);
        assert(p.data.valid && p.data.fix_sequence==3);
        /* Same UTC on the following date, including GGA-first after restart. */
        GPS_Discard(&p);
        pair(&p,"000000.200","020127",86400720U,reverse);
        assert(p.data.valid && p.data.fix_sequence==4 && p.data.measurement_date==20270102);
        /* Backward dated clock reset is diagnosed, never silently rebased. */
        GPS_Discard(&p);
        pair(&p,"000001","010127",86400740U,reverse);
        pair(&p,"000002","010127",86404740U,reverse);
        assert(!p.data.valid && p.data.fix_sequence==4 && p.backward_date_rejections);
        pair(&p,"000001","020127",86404760U,reverse);
        assert(p.data.valid && p.data.fix_sequence==5);
        /* Explicit parser reset, only after the receiver clock is corrected. */
        p=(GPS_Parser){0}; pair(&p,"000003","010127",100,reverse);
        assert(p.data.valid && p.data.fix_sequence==1);
        sentence(&p,"GNRMC,,V,,,,,,,,,,N",120);
        assert(!p.data.valid);
        sentence(&p,"GNGGA,,,,,,0,07,99.9,,,,,,",140);
        assert(!p.data.valid && p.data.satellites==7);
        pair(&p,"000004","010127",160,reverse); assert(p.data.valid);
        sentence(&p,"GNRMC,000005,V,,,,,,,010127,,,N",180); assert(!p.data.valid);
        pair(&p,"000005","010127",200,reverse); assert(!p.data.valid);
        pair(&p,"000006","010127",220,reverse); assert(p.data.valid);
        sentence(&p,"GNGGA,000007,,,,,0,06,99.9,,,,,,",240); assert(!p.data.valid);
        pair(&p,"000008","010127",260,reverse); assert(p.data.valid);
        uint32_t errors=p.parse_errors, seq=p.data.fix_sequence;
        rmc(&p,"246001","010127",280); rmc(&p,"000009","310227",300);
        assert(p.parse_errors==errors+2 && p.data.fix_sequence==seq);
        p.data.fix_sequence=UINT32_MAX;
        pair(&p,"000010","010127",320,reverse);
        assert(p.data.fix_sequence==0 && p.data.valid);
    }
}
static void arrival_uses_new_epochs(void) {
    AP_Settings c; AP_SettingsDefault(&c); GPS_Parser p={0};
    NavFixGuard guard={0}; Mission m={0}; Waypoint h={origin,1,APPROACH_STRAIGHT};
    pair(&p,"123519","101226",100,0); OrientationData o=imu(100);
    assert(Nav_CheckFix(&guard,&p.data,&c,100));
    assert(Mission_StartTarget(&m,&h,&h,0,0,&p.data,&o,&c,1,100)==AP_OK);
    for(uint32_t t=100;t<=1100;t+=20) {
        if(t==1100) pair(&p,"123519","101226",t,1);
        o=imu(t); GPS_Refresh(&p,t);
        Mission_Update(&m,&p.data,&o,&c,Nav_CheckFix(&guard,&p.data,&c,t),1,t,.02f);
        assert(m.state!=MISSION_HOME_REACHED && m.motor==0);
    }
    pair(&p,"123520","101226",1120,0); o=imu(1120);
    Mission_Update(&m,&p.data,&o,&c,Nav_CheckFix(&guard,&p.data,&c,1120),1,1120,.02f);
    assert(m.state==MISSION_HOME_REACHED); /* same position, new epoch */
    /* Go-right keeps its immediate neutral + opening on the first valid fix. */
    Waypoint target={origin,1,APPROACH_STRAIGHT};
    assert(Mission_StartTarget(&m,&target,&h,1,1,&p.data,&o,&c,1,1120)==AP_OK);
    p.data.speed_mps=4;
    Mission_Update(&m,&p.data,&o,&c,1,1,1120,.02f);
    assert(m.state==MISSION_DROP && m.motor==0 && m.hopper_valid && m.hopper_us==2000);
}
static GPS_Data moving_fix(float north,uint32_t sample) {
    NavPoint p=Nav_Project(origin,north,0);
    return (GPS_Data){.latitude_e7=p.lat_e7,.longitude_e7=p.lon_e7,.valid=1,
        .fix_quality=1,.satellites=10,.hdop=1,.speed_mps=.8f,
        .course_valid=1,.motion_valid=1,.rmc_ms=sample,.gga_ms=sample};
}
static void sch_capture_rules(void) {
    AP_Settings c; AP_SettingsDefault(&c); SmartCourseHold s={0};
    for(uint32_t t=0;t<=6000;t+=20) {
        uint32_t sample=t/200*200; GPS_Data g=moving_fix(.8f*sample*.001f,sample);
        OrientationData o=imu(t);
        SCH_Update(&s,&c,&g,&o,1,1,1,1,t==0?.6f:0,t,.02f);
        if(Nav_Distance(s.start,Nav_Position(&g))<c.capture_distance_m) assert(!s.active);
    }
    assert(s.active && s.initial_capture_completed);
    GPS_Data g=moving_fix(4.8f,6000); OrientationData o=imu(6020);
    SCH_Update(&s,&c,&g,&o,1,1,1,1,.6f,6020,.02f); assert(!s.active && s.reacquiring);
    for(uint32_t t=6040;t<=8240;t+=20) {
        uint32_t sample=t/200*200; g=moving_fix(4.8f+.8f*(sample-6000)*.001f,sample); o=imu(t);
        SCH_Update(&s,&c,&g,&o,1,1,1,1,0,t,.02f);
        if(t<8040) assert(!s.active);
    }
    assert(s.active); /* retained >=2 s reacquire, without a second 4 m */
    /* Stop, reverse and any quality loss start a new initial acquisition. */
    for(unsigned cause=0;cause<5;++cause) {
        SmartCourseHold q=s; g=moving_fix(6.6f,8260); o=imu(8260);
        if(cause==2) g.course_valid=0;
        if(cause==3) o.heading_valid=0;
        SCH_Update(&q,&c,&g,&o,1,cause!=4,1,cause>1,0,8260,.02f);
        assert(!q.active && !q.initial_capture_completed);
        for(uint32_t t=8280;t<=11080;t+=20) {
            uint32_t sample=t/200*200; g=moving_fix(6.6f+.8f*(sample-8200)*.001f,sample); o=imu(t);
            SCH_Update(&q,&c,&g,&o,1,1,1,1,t==8280?.6f:0,t,.02f);
            assert(!q.active); /* still less than 4 m, despite initial turn */
        }
    }
    /* A replay cannot accumulate distance or satisfy stable GPS time. */
    GPS_Parser p={0}; pair(&p,"120000","101226",100,0);
    SmartCourseHold q={.initial_capture_completed=1,.reacquiring=1,.released_ms=100};
    for(uint32_t t=100;t<=1400;t+=20) {
        if(t%100==0) pair(&p,"120000","101226",t,0);
        o=imu(t); SCH_Update(&q,&c,&p.data,&o,1,1,1,1,0,t,.02f);
        assert(!q.active && q.distance_m==0);
    }
}
int main(void) {
    parser_order_and_age(); midnight_restart_and_invalid();
    arrival_uses_new_epochs(); sch_capture_rules();
    printf("navigation epochs: duplicate/order/date/midnight/restart, Home/delivery, SCH capture PASS (GPS parser %zu bytes)\n",sizeof(GPS_Parser));
    return 0;
}
