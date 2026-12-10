#include "bno086_protocol.h"
#include <math.h>
#include <string.h>
#define DEG 57.29577951308232f
static uint16_t u16(const uint8_t *p) { return (uint16_t)p[0]|(uint16_t)p[1]<<8; }
static uint32_t u32(const uint8_t *p) { return (uint32_t)u16(p)|(uint32_t)u16(p+2)<<16; }
static float q16(const uint8_t *p,float scale) { return (int16_t)u16(p)/scale; }
void BNO086_Reset(BNO086_Protocol *s) {
    uint32_t packets=s->packets,errors=s->errors,resets=s->resets;
    memset(s,0,sizeof(*s)); s->packets=packets; s->errors=errors; s->resets=resets+1;
}
static int invalid(BNO086_Protocol *s) {
    ++s->errors; s->orientation.heading_valid=s->orientation.gyro_valid=0; return -1;
}
static int newer(uint8_t seq,uint8_t old,uint8_t seen) {
    uint8_t delta=(uint8_t)(seq-old);
    return !seen || (delta>0 && delta<128);
}
static void rotation(BNO086_Protocol *s,const uint8_t *p,uint32_t stamp) {
    if(!newer(p[1],s->rotation_seq,s->rotation_seen)) return;
    s->rotation_seq=p[1]; s->rotation_seen=1; s->rotation_ms=stamp;
    s->orientation.heading_valid=0;
    float x=q16(p+4,16384),y=q16(p+6,16384),z=q16(p+8,16384),w=q16(p+10,16384);
    float norm=x*x+y*y+z*z+w*w;
    s->accuracy_deg=q16(p+12,4096)*DEG;
    if((p[2]&3)<2 || norm<.9f || norm>1.1f || s->accuracy_deg<0 || s->accuracy_deg>15) return;
    float scale=1/sqrtf(norm); x*=scale; y*=scale; z*=scale; w*=scale;
    s->roll_rad=atan2f(2*(w*x+y*z),1-2*(x*x+y*y));
    s->pitch_rad=asinf(Nav_Clamp(2*(w*y-z*x),-1,1));
    s->orientation.roll_deg=s->roll_rad*DEG; s->orientation.pitch_deg=s->pitch_rad*DEG;
    if(fabsf(s->orientation.roll_deg)>70 || fabsf(s->orientation.pitch_deg)>70) return;
    float yaw=atan2f(2*(w*z+x*y),1-2*(y*y+z*z))*DEG;
    s->orientation.heading_deg=Nav_Wrap360(90-yaw);
    s->orientation.heading_valid=1;
}
static void gyro(BNO086_Protocol *s,const uint8_t *p,uint32_t stamp) {
    if(!newer(p[1],s->gyro_seq,s->gyro_seen)) return;
    s->gyro_seq=p[1]; s->gyro_seen=1; s->gyro_ms=stamp;
    s->orientation.gyro_valid=(p[2]&3)>=2;
    s->gyro_y=q16(p+6,512); s->gyro_z=q16(p+8,512);
}
int BNO086_Packet(BNO086_Protocol *s,const uint8_t *p,size_t n,uint32_t received_ms) {
    if(n<4 || u16(p)!=n || p[2]>5) return invalid(s);
    ++s->packets;
    if(p[2]==1 && n==5 && p[4]==1) { BNO086_Reset(s); return 2; }
    if(p[2]!=3) return 0;
    if(s->channel_seen && p[3]==s->channel_seq) return 0;
    if(!newer(p[3],s->channel_seq,s->channel_seen)) return invalid(s);
    s->channel_seen=1; s->channel_seq=p[3];
    /* SH-2 timestamps: reference and report delay are in 100 us units.
       Polling adds <=5 ms transport uncertainty; no timestamp from GPS. */
    int64_t reference=0; int have_base=0, reports=0;
    for(size_t pos=4;pos<n;) {
        uint8_t id=p[pos]; size_t len=id==0xfb || id==0xfa?5:id==5?14:id==2?10:0;
        if(!len || len>n-pos) return invalid(s);
        const uint8_t *r=p+pos;
        if(id==0xfb) { reference=-(int64_t)u32(r+1); have_base=1; }
        else if(id==0xfa) reference+=(int32_t)u32(r+1);
        else {
            if(!have_base) return invalid(s);
            int64_t age=-(reference+((r[2]&0xfcU)<<6)+r[3]);
            if(age<0 || age>10*BNO086_REPORT_MAX_AGE_MS) return invalid(s);
            uint32_t stamp=received_ms-(uint32_t)((age+9)/10);
            if(id==5) rotation(s,r,stamp); else gyro(s,r,stamp);
            ++reports;
        }
        pos+=len;
    }
    return reports?1:0;
}
OrientationData BNO086_Orientation(BNO086_Protocol *s,uint32_t now) {
    OrientationData o=s->orientation;
    uint32_t rotation_age=now-s->rotation_ms,gyro_age=now-s->gyro_ms;
    o.timestamp_ms=rotation_age>=gyro_age?s->rotation_ms:s->gyro_ms;
    o.heading_valid &= s->rotation_seen && rotation_age<BNO086_REPORT_MAX_AGE_MS;
    o.gyro_valid &= s->gyro_seen && gyro_age<BNO086_REPORT_MAX_AGE_MS;
    if(o.heading_valid && o.gyro_valid) {
        o.yaw_rate_dps=-(s->gyro_y*sinf(s->roll_rad)+s->gyro_z*cosf(s->roll_rad))/cosf(s->pitch_rad)*DEG;
        if(!isfinite(o.yaw_rate_dps) || fabsf(o.yaw_rate_dps)>500) o.gyro_valid=0;
    }
    return o;
}
size_t BNO086_SetFeature(uint8_t out[21],uint8_t sequence,uint8_t report) {
    memset(out,0,21); out[0]=21; out[2]=2; out[3]=sequence;
    out[4]=0xfd; out[5]=report;
    /* 20,000 us = 50 Hz, batching disabled. */
    out[9]=0x20; out[10]=0x4e; return 21;
}
