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
/* UTC is only an epoch identifier. All age limits use local uint32 ticks. */
static int utc(const char *s,uint64_t *out) {
    size_t n=strlen(s);
    if(n<6) return 0;
    for(unsigned i=0;i<6;++i) if(s[i]<'0' || s[i]>'9') return 0;
    unsigned h=(unsigned)(s[0]-'0')*10+(unsigned)(s[1]-'0');
    unsigned m=(unsigned)(s[2]-'0')*10+(unsigned)(s[3]-'0');
    unsigned sec=(unsigned)(s[4]-'0')*10+(unsigned)(s[5]-'0');
    if(h>23 || m>59 || sec>59) return 0;
    uint32_t fraction=0, scale=100000000;
    if(n>6) {
        if(s[6]!='.' || n==7 || n>16) return 0;
        for(size_t i=7;i<n;++i) {
            if(s[i]<'0' || s[i]>'9') return 0;
            fraction+=(uint32_t)(s[i]-'0')*scale; scale/=10;
        }
    }
    *out=((uint64_t)h*3600+m*60+sec)*UINT64_C(1000000000)+fraction;
    return 1;
}
static int date(const char *s,uint32_t *out) {
    if(strlen(s)!=6) return 0;
    for(unsigned i=0;i<6;++i) if(s[i]<'0' || s[i]>'9') return 0;
    unsigned d=(unsigned)(s[0]-'0')*10+(unsigned)(s[1]-'0');
    unsigned m=(unsigned)(s[2]-'0')*10+(unsigned)(s[3]-'0');
    unsigned y=(unsigned)(s[4]-'0')*10+(unsigned)(s[5]-'0');
    y+=y>=80?1900:2000;
    static const uint8_t days[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    if(m<1 || m>12) return 0;
    unsigned max=days[m-1]+(m==2 && y%4==0 && (y%100!=0 || y%400==0));
    if(d<1 || d>max) return 0;
    *out=y*10000+m*100+d; return 1;
}
static int epoch_compare(uint32_t a_date,uint64_t a_utc,uint32_t b_date,uint64_t b_utc) {
    if(a_date!=b_date) return a_date>b_date?1:-1;
    return a_utc==b_utc?0:a_utc>b_utc?1:-1;
}
static void invalidate(GPS_Parser *p) {
    p->invalidated=1; p->data.valid=0;
    p->data.motion_valid=0; p->data.course_valid=0;
}
void GPS_Refresh(GPS_Parser *p,uint32_t now) {
    int fresh=p->epoch_seen && (uint32_t)(now-p->data.rmc_ms)<gps_timeout_ms &&
        (uint32_t)(now-p->data.gga_ms)<gps_timeout_ms &&
        (uint32_t)(now-p->data.last_new_fix_ms)<gps_timeout_ms;
    p->data.valid=fresh && !p->invalidated;
    p->data.motion_valid=p->data.valid && p->rmc_motion;
    p->data.course_valid=p->data.valid && p->rmc_course;
    /* Keep no-fix satellite telemetry without lending that fresh quality to
       the previous position: navigation validity remains false. */
    if(!p->data.valid) p->data.satellites=p->gga_seen &&
        (uint32_t)(now-p->gga.received_ms)<gps_timeout_ms?p->gga.satellites:0;
}
void GPS_Discard(GPS_Parser *p) {
    p->length=0; p->rmc_seen=0; p->gga_seen=0;
    invalidate(p); p->data.satellites=0;
    /* A UART/DMA restart must not turn a cached epoch into a new fix. Keep
       the high-water mark; the next later dated epoch can recover normally. */
}
static void publish_pair(GPS_Parser *p,uint32_t now) {
    if(!p->rmc_seen || !p->gga_seen || !p->gga.time_valid || p->rmc.utc_ns!=p->gga.utc_ns ||
       (p->gga.paired_date && p->gga.paired_date!=p->rmc.date) ||
       (uint32_t)(now-p->rmc.received_ms)>=gps_timeout_ms ||
       (uint32_t)(now-p->gga.received_ms)>=gps_timeout_ms) return;
    if(p->epoch_seen) {
        int order=epoch_compare(p->rmc.date,p->rmc.utc_ns,p->data.measurement_date,p->data.measurement_utc_ns);
        if(order<=0) { if(!order) ++p->duplicate_epochs; else ++p->stale_epochs; return; }
    }
    if(!p->rmc.fix || (p->gga.fix_quality!=1 && p->gga.fix_quality!=2)) { invalidate(p); return; }
    GPS_Data *d=&p->data;
    d->latitude_e7=p->rmc.latitude_e7; d->longitude_e7=p->rmc.longitude_e7;
    d->speed_mps=p->rmc.speed_mps; d->course_deg=p->rmc.course_deg;
    d->fix_quality=p->gga.fix_quality; d->satellites=p->gga.satellites;
    d->hdop=p->gga.hdop; d->altitude_m=p->gga.altitude_m;
    d->rmc_ms=p->rmc.received_ms; d->gga_ms=p->gga.received_ms;
    d->last_new_fix_ms=now; ++d->fix_sequence;
    d->measurement_date=p->rmc.date; d->measurement_utc_ns=p->rmc.utc_ns;
    p->gga.paired_date=p->rmc.date;
    p->rmc_motion=p->rmc.motion; p->rmc_course=p->rmc.course; p->rmc_fix=1;
    p->epoch_seen=1; p->invalidated=0;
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
    if(!strcmp(f[0]+2,"RMC")) {
        GPS_Rmc r={0}; r.received_ms=now;
        if(n<10 || (strcmp(f[2],"A") && strcmp(f[2],"V"))) goto bad;
        r.fix=!strcmp(f[2],"A") && !(n>12 && (!strcmp(f[12],"N") || !strcmp(f[12],"E")));
        if(!r.fix && (!*f[1] || !*f[9])) {
            /* Receiver startup can report V before it knows UTC/date. */
            invalidate(p); p->rmc_seen=0; p->rmc_fix=0;
            p->data.last_valid_sentence_ms=p->data.last_update_ms=now;
            GPS_Refresh(p,now); return;
        }
        if(!utc(f[1],&r.utc_ns) || !date(f[9],&r.date)) goto bad;
        if(r.fix) {
            if(!coordinate(f[3],f[4],1,&r.latitude_e7) || !coordinate(f[5],f[6],0,&r.longitude_e7)) goto bad;
            double speed=0,course=0;
            if(*f[7] && (!number(f[7],&speed) || speed<0 || speed>2000)) goto bad;
            if(*f[8] && (!number(f[8],&course) || course<0 || course>=360)) goto bad;
            r.speed_mps=(float)(speed*0.514444444444);
            r.course_deg=(float)course; r.motion=!!*f[7]; r.course=!!*f[8];
        }
        int order=p->epoch_seen?epoch_compare(r.date,r.utc_ns,p->data.measurement_date,p->data.measurement_utc_ns):1;
        p->data.last_valid_sentence_ms=p->data.last_update_ms=now;
        if(order<0) {
            ++p->stale_epochs;
            if(r.date<p->data.measurement_date) ++p->backward_date_rejections;
            return;
        }
        if(!r.fix) invalidate(p);
        if(!order) { ++p->duplicate_epochs; return; }
        if(p->rmc_seen && epoch_compare(r.date,r.utc_ns,p->rmc.date,p->rmc.utc_ns)<0) {
            ++p->stale_epochs; return;
        }
        /* Never refresh a pending sentence merely because it was repeated. */
        if(p->rmc_seen && r.date==p->rmc.date && r.utc_ns==p->rmc.utc_ns) {
            if(!r.fix) p->rmc.fix=0;
            ++p->duplicate_epochs; return;
        }
        p->rmc=r; p->rmc_seen=1;
    } else if(!strcmp(f[0]+2,"GGA")) {
        GPS_Gga g={0}; g.received_ms=now;
        double fix,sats,hdop=0,alt=0;
        if(n<11 || !number(f[6],&fix) || fix<0 || fix>8 || fix!=(int)fix ||
           !number(f[7],&sats) || sats<0 || sats>255 || sats!=(int)sats) goto bad;
        g.time_valid=utc(f[1],&g.utc_ns);
        if(!g.time_valid && (*f[1] || fix==1 || fix==2)) goto bad;
        if(*f[8] && (!number(f[8],&hdop) || hdop<0 || hdop>1000)) goto bad;
        if(*f[9] && (!number(f[9],&alt) || fabs(alt)>100000)) goto bad;
        if(fix==1 || fix==2) {
            int32_t lat,lon;
            if(!*f[8] || !coordinate(f[2],f[3],1,&lat) || !coordinate(f[4],f[5],0,&lon)) goto bad;
        }
        g.fix_quality=(uint8_t)fix; g.satellites=(uint8_t)sats;
        g.hdop=(float)hdop; g.altitude_m=(float)alt;
        p->data.last_valid_sentence_ms=p->data.last_update_ms=now;
        if(g.time_valid && p->gga_seen && p->gga.time_valid) {
            /* GGA carries no date, so the same time of day can be a new day.
               A new receipt can be staged, but only a strictly newer dated
               RMC can publish it or refresh navigation timestamps. Do not
               infer date/order from GGA alone across midnight or restarts. */
            if(g.utc_ns==p->gga.utc_ns) ++p->duplicate_epochs;
        }
        if(fix!=1 && fix!=2) invalidate(p);
        p->gga=g; p->gga_seen=1;
    } else return;
    publish_pair(p,now); GPS_Refresh(p,now); return;
bad: ++p->parse_errors;
}
void GPS_Feed(GPS_Parser *p, uint8_t byte, uint32_t now) {
    p->data.epoch_tracked=1; p->data.last_rx_ms=now;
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
