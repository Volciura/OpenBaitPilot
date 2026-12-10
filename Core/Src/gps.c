#include "gps.h"
#include <string.h>
#include <math.h>
uint32_t gps_timeout_ms = 2500;
static int hex(char c) {
    if(c>='0' && c<='9') return c-'0';
    if(c>='A' && c<='F') return c-'A'+10;
    if(c>='a' && c<='f') return c-'a'+10;
    return -1;
}
/* Bounded decimal parser: no heap allocation, exponent, NaN or locale dependency. */
static int number(const char *s, double *v) {
    unsigned digits=0; int negative=0, dot=0; double value=0, scale=1;
    if(*s=='-') { negative=1; ++s; }
    for(;*s;++s) {
        if(*s=='.' && !dot) { dot=1; continue; }
        if(*s<'0' || *s>'9' || ++digits>18) return 0;
        value=value*10+(*s-'0'); if(dot) scale*=10;
    }
    if(!digits) return 0;
    *v=(negative?-value:value)/scale; return 1;
}
static int coordinate(const char *s, const char *hem, int lat, int32_t *out) {
    double x;
    if(strlen(hem)!=1 || !number(s,&x) || x<0 || x>18000) return 0;
    int deg=(int)(x/100); double min=x-deg*100;
    if(min>=60 || deg>(lat?90:180) || (deg==(lat?90:180) && min>0)) return 0;
    if(hem[0]!=(lat?'N':'E') && hem[0]!=(lat?'S':'W')) return 0;
    double result=(deg+min/60)*1e7;
    if(hem[0]=='S' || hem[0]=='W') result=-result;
    *out=(int32_t)(result+(result<0?-0.5:0.5)); return 1;
}
void GPS_Refresh(GPS_Parser *p, uint32_t now) {
    int r=p->rmc_seen && (uint32_t)(now-p->data.rmc_ms)<gps_timeout_ms;
    int g=p->gga_seen && (uint32_t)(now-p->data.gga_ms)<gps_timeout_ms;
    p->data.valid=r && g && p->rmc_fix && (p->data.fix_quality==1 || p->data.fix_quality==2);
    p->data.motion_valid=p->data.valid && p->rmc_motion;
    p->data.course_valid=p->data.valid && p->rmc_course;
    if(!g) p->data.satellites=0;
}
void GPS_Discard(GPS_Parser *p) {
    p->length=0; p->rmc_seen=0; p->gga_seen=0;
    p->data.valid=0; p->data.motion_valid=0; p->data.course_valid=0;
    p->data.satellites=0;
}
static void parse(GPS_Parser *p, uint32_t now) {
    char *s=p->sentence, *star=strchr(s,'*');
    if(!star || strlen(star)!=3 || hex(star[1])<0 || hex(star[2])<0) { ++p->checksum_errors; return; }
    unsigned sum=0;
    for(char *c=s+1;c<star;++c) sum^=(uint8_t)*c;
    if(sum!=(unsigned)(hex(star[1])*16+hex(star[2]))) { ++p->checksum_errors; return; }
    ++p->sentences; *star=0;
    char *f[24]; unsigned n=1; f[0]=s+1;
    for(char *c=s+1;*c;++c) if(*c==',') { *c=0; if(n==24) { ++p->parse_errors; return; } f[n++]=c+1; }
    if(strlen(f[0])!=5) return;
    GPS_Data d=p->data;
    if(!strcmp(f[0]+2,"RMC")) {
        if(n<10 || (strcmp(f[2],"A") && strcmp(f[2],"V"))) goto bad;
        if(!strcmp(f[2],"V") || (n>12 && (!strcmp(f[12],"N") || !strcmp(f[12],"E")))) {
            p->rmc_fix=0; d.motion_valid=0; d.course_valid=0;
        } else {
            if(!coordinate(f[3],f[4],1,&d.latitude_e7) || !coordinate(f[5],f[6],0,&d.longitude_e7)) goto bad;
            double speed=0,course=0;
            if(*f[7] && (!number(f[7],&speed) || speed<0 || speed>2000)) goto bad;
            if(*f[8] && (!number(f[8],&course) || course<0 || course>=360)) goto bad;
            d.speed_mps=(float)(speed*0.514444444444);
            d.course_deg=(float)course; d.motion_valid=!!*f[7]; d.course_valid=!!*f[8];
            p->rmc_fix=1;
        }
        p->rmc_motion=d.motion_valid; p->rmc_course=d.course_valid;
        d.rmc_ms=now; p->rmc_seen=1;
    } else if(!strcmp(f[0]+2,"GGA")) {
        double fix,sats,hdop=0,alt=0;
        if(n<11 || !number(f[6],&fix) || fix<0 || fix>8 || fix!=(int)fix ||
           !number(f[7],&sats) || sats<0 || sats>255 || sats!=(int)sats) goto bad;
        if(*f[8] && (!number(f[8],&hdop) || hdop<0 || hdop>1000)) goto bad;
        if(*f[9] && (!number(f[9],&alt) || fabs(alt)>100000)) goto bad;
        if(fix==1 || fix==2) {
            int32_t lat,lon;
            if(!*f[8] || !coordinate(f[2],f[3],1,&lat) || !coordinate(f[4],f[5],0,&lon)) goto bad;
            /* Position comes from RMC; never mix GGA coordinates with old RMC motion. */
        }
        d.fix_quality=(uint8_t)fix; d.satellites=(uint8_t)sats;
        d.hdop=(float)hdop; d.altitude_m=(float)alt;
        d.gga_ms=now; p->gga_seen=1;
    } else return;
    d.last_update_ms=now; p->data=d; GPS_Refresh(p,now); return;
bad: ++p->parse_errors;
}
void GPS_Feed(GPS_Parser *p, uint8_t byte, uint32_t now) {
    if(byte=='$') { p->length=0; p->sentence[p->length++]=(char)byte; return; }
    if(!p->length) return;
    if(byte=='\r' || byte=='\n') {
        p->sentence[p->length]=0; parse(p,now); p->length=0; return;
    }
    if(byte<32 || byte>126 || p->length>=sizeof p->sentence-1) {
        ++p->overflows; p->length=0; return;
    }
    p->sentence[p->length++]=(char)byte;
}
