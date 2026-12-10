#include "bno086_protocol.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static void w16(uint8_t *p,int16_t v) { p[0]=(uint8_t)v; p[1]=(uint16_t)v>>8; }
static void sample(uint8_t p[33],uint8_t seq,float yaw,float rate) {
    memset(p,0,33); p[0]=33; p[2]=3; p[3]=seq; p[4]=0xfb;
    p[9]=5; p[10]=seq; p[11]=3;
    w16(p+17,(int16_t)lroundf(sinf(yaw*.00872664626f)*16384));
    w16(p+19,(int16_t)lroundf(cosf(yaw*.00872664626f)*16384));
    w16(p+21,100); /* accuracy 1.4 deg */
    p[23]=2; p[24]=seq; p[25]=3; w16(p+31,(int16_t)lroundf(rate*512));
}
int main(void) {
    BNO086_Protocol s={0}; uint8_t p[33]; AP_Settings c; AP_SettingsDefault(&c);
    const float yaws[]={0,90,180,-90},headings[]={90,0,270,180};
    for(unsigned i=0;i<4;++i) {
        sample(p,(uint8_t)i,yaws[i],-.5f); assert(BNO086_Packet(&s,p,33,100+20*i)==1);
        OrientationData o=BNO086_Orientation(&s,100+20*i);
        assert(Nav_OrientationValid(&o,&c,100+20*i));
        assert(fabsf(Nav_Wrap180(o.heading_deg-headings[i]))<.01f && o.yaw_rate_dps>28 && o.yaw_rate_dps<29);
    }
    /* Repeated SHTP packet/report cannot refresh a stale orientation. */
    assert(BNO086_Packet(&s,p,33,240)==0);
    p[3]++; assert(BNO086_Packet(&s,p,33,250)==1);
    OrientationData o=BNO086_Orientation(&s,260); assert(!o.heading_valid && !o.gyro_valid);
    sample(p,5,90,0); p[11]=1; BNO086_Packet(&s,p,33,300);
    o=BNO086_Orientation(&s,300); assert(!o.heading_valid);
    sample(p,6,90,0); w16(p+19,0); w16(p+17,0); BNO086_Packet(&s,p,33,320);
    o=BNO086_Orientation(&s,320); assert(!o.heading_valid);
    sample(p,7,90,0); w16(p+21,2000); BNO086_Packet(&s,p,33,340);
    o=BNO086_Orientation(&s,340); assert(!o.heading_valid);
    sample(p,8,90,0); p[5]=0xd0; p[6]=0x07; /* 200 ms old batch */
    assert(BNO086_Packet(&s,p,33,500)==-1);
    sample(p,9,90,0); p[5]=200; /* 20 ms old */
    assert(BNO086_Packet(&s,p,33,520)==1);
    o=BNO086_Orientation(&s,520); assert(o.timestamp_ms==500 && o.heading_valid);
    sample(p,10,90,0); p[1]=0x80; assert(BNO086_Packet(&s,p,33,540)==-1);
    for(size_t n=0;n<33;++n) { sample(p,11,90,0); assert(BNO086_Packet(&s,p,n,560)==-1); }
    sample(p,12,90,0); p[23]=0xff; assert(BNO086_Packet(&s,p,33,580)==-1);
    uint8_t reset[]={5,0,1,0,1}; assert(BNO086_Packet(&s,reset,5,600)==2);
    o=BNO086_Orientation(&s,600); assert(!o.heading_valid && !o.gyro_valid);
    sample(p,255,90,0); BNO086_Packet(&s,p,33,UINT32_MAX-30U);
    sample(p,0,90,0); BNO086_Packet(&s,p,33,10);
    o=BNO086_Orientation(&s,50); assert(o.heading_valid && o.gyro_valid && o.timestamp_ms==10);
    uint8_t cmd[21]; assert(BNO086_SetFeature(cmd,7,5)==21);
    assert(cmd[0]==21 && cmd[2]==2 && cmd[3]==7 && cmd[4]==0xfd && cmd[5]==5 && cmd[9]==0x20 && cmd[10]==0x4e);
    /* A level board rolled around X must retain clockwise world-yaw sign. */
    BNO086_Reset(&s); sample(p,1,0,0); float roll=.5235987756f;
    w16(p+13,(int16_t)lroundf(sinf(roll/2)*16384)); w16(p+19,(int16_t)lroundf(cosf(roll/2)*16384));
    w16(p+29,-128); w16(p+31,-222); BNO086_Packet(&s,p,33,100);
    o=BNO086_Orientation(&s,100); assert(fabsf(o.roll_deg-30)<.01f && o.yaw_rate_dps>28 && o.yaw_rate_dps<29);
    puts("BNO086: SHTP reports, axes/yaw sign, quality, stale/duplicate/malformed/reset/wrap PASS");
}
