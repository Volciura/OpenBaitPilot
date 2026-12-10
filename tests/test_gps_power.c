#include "gps.h"
#include "power_monitor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static void feed(GPS_Parser *p,const char *body,uint32_t ms) {
    unsigned sum=0; for(const char *s=body;*s;++s) sum^=(unsigned char)*s;
    char line[256]; snprintf(line,sizeof line,"$%s*%02X\r\n",body,sum);
    for(const char *s=line;*s;++s) GPS_Feed(p,(uint8_t)*s,ms);
}
static void feed_at(GPS_Parser *p,const char *body,const char *utc,uint32_t ms) {
    const char *comma=strchr(body,','); assert(comma);
    const char *rest=strchr(comma+1,','); assert(rest);
    char line[256]; snprintf(line,sizeof line,"%.*s,%s%s",(int)(comma-body),body,utc,rest);
    feed(p,line,ms);
}
static const char *rmc="GNRMC,123519,A,4807.038,N,01131.000,E,22.4,84.4,230394,,,A";
static const char *gga="GNGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
int main(void) {
    GPS_Parser p={0}; feed(&p,gga,100); feed(&p,rmc,100);
    assert(p.data.valid && p.data.satellites==8 && p.data.motion_valid);
    assert(p.data.latitude_e7==481173000 && p.data.longitude_e7==115166667);
    assert(fabs(p.data.speed_mps-11.52356)<0.001 && fabs(p.data.hdop-0.9)<0.001);
    GPS_Refresh(&p,2600); assert(!p.data.valid && !p.data.motion_valid && !p.data.satellites);
    feed(&p,rmc,2700); assert(!p.data.valid); feed(&p,gga,2700); assert(!p.data.valid);
    assert(p.data.rmc_ms==100 && p.data.gga_ms==100 && p.data.fix_sequence==1);
    feed_at(&p,rmc,"123520",2710); feed_at(&p,gga,"123520",2710);
    assert(p.data.valid && p.data.motion_valid);
    feed(&p,"GPRMC,123521,V,,,,,,,230394,,,N",2800); assert(!p.data.valid);
    feed_at(&p,rmc,"123522",2900); feed_at(&p,gga,"123522",2900); assert(p.data.valid);
    feed(&p,"GPGGA,123523,,,,,0,00,99.99,,,,,,",3000); assert(!p.data.valid);
    feed_at(&p,gga,"123524",3100); feed(&p,"GPRMC,123524,A,4807.038,S,01131.000,W,0,,230394,,,A",3100);
    assert(p.data.valid && p.data.latitude_e7==-481173000 && p.data.longitude_e7==-115166667 && !p.data.course_valid);
    uint32_t errors=p.parse_errors;
    feed(&p,"GPRMC,123525,A,4867.038,N,01131.000,E,22.4,84.4,230394,,,A",3200);
    assert(p.parse_errors==errors+1 && p.data.rmc_ms==3100);
    const char *bad="$GPRMC,bad*ZZ\n";
    for(const char *c=bad;*c;++c) GPS_Feed(&p,*c,3200);
    assert(p.checksum_errors==1);
    GPS_Feed(&p,'$',3300); for(int i=0;i<200;++i) GPS_Feed(&p,'x',3300);
    assert(p.overflows==1); feed_at(&p,rmc,"123525",3400); feed_at(&p,gga,"123525",3400); assert(p.data.valid);
    GPS_Discard(&p); assert(!p.data.valid); feed_at(&p,gga,"123526",UINT32_MAX-100); feed_at(&p,rmc,"123526",UINT32_MAX-100);
    GPS_Refresh(&p,100); assert(p.data.valid); GPS_Refresh(&p,3000); assert(!p.data.valid);
    PowerMonitor m={0}; Power_Config c=power_config; c.filter_tau_ms=0;
    Power_Update(&m,&c,1474,1022,100);
    assert(m.data.valid && fabs(m.data.voltage_v-12.0)<0.01 && fabs(m.data.current_a-14.0)<0.01);
    for(unsigned t=150;t<=1100;t+=50) Power_Update(&m,&c,1474,1022,t);
    assert(fabs(m.data.consumed_mah-14.0/3.6)<0.01);
    float used=m.data.consumed_mah; Power_Refresh(&m,&c,2000); assert(!m.data.valid);
    Power_Update(&m,&c,1474,1022,2100); assert(m.data.consumed_mah==used);
    c.current_offset_v=1.0f; Power_Update(&m,&c,1474,0,2150); assert(m.data.current_a==0);
    Power_Update(&m,&c,4095,0,2200); assert(!m.data.valid);
    c.adc_reference_voltage=NAN; Power_Update(&m,&c,1000,1000,2300); assert(!m.data.valid);
    c=power_config; m=(PowerMonitor){0}; Power_Update(&m,&c,1000,1000,UINT32_MAX-20);
    Power_Update(&m,&c,2000,2000,29); assert(m.data.valid && m.data.consumed_mah>0);
    assert(m.data.voltage_v>8.13 && m.data.voltage_v<16.28);
    puts("GPS and power tests passed");
}
