#include "rc_mapping.h"
#include "ibus_sens.h"
#include <assert.h>
#include <stdio.h>
/* Synthetic calibration used ONLY by tests, not firmware defaults. */
static RcConfig c = {{1100,1450,1550,1900,1},{1100,1450,1550,1900,1},1200,1400,1600,1800,30,20,30,1,{1300,1480,1520,1700,1}};
static RcState s;
static uint16_t ch[10] = {1500,1500,1500,1500,1500,1500,1500,1500,1500,1500};
static uint32_t t;
static void tick(unsigned ms) { while(ms--) RC_Update(&s,&c,ch,1,t++); }
static void center(void) { ch[0]=ch[1]=1500; tick(80); }
static void step(int up) { center(); ch[1]=up?2000:1000; tick(80); }
static void test_lights(void) {
 c=rc_config; s=(RcState){0}; ch[8]=1000; ch[3]=1300;
 tick(500); assert(!s.headlight_on);
 ch[3]=1500; tick(200); ch[3]=1300; tick(500);
 assert(s.headlight_on && !s.marker_lights_on);
 ch[3]=1700; tick(200); assert(!s.marker_lights_on);
 ch[3]=1500; tick(200); ch[3]=1700; tick(500);
 assert(s.headlight_on && s.marker_lights_on);
 ch[8]=1500; tick(500); ch[3]=1500; tick(200); ch[3]=1300; tick(200);
 ch[8]=1000; tick(500); assert(s.headlight_on && s.marker_lights_on);
 ch[3]=1500; tick(200); RC_Update(&s,&c,ch,0,t++); ch[3]=1300; tick(500);
 assert(s.headlight_on && s.marker_lights_on);
 ch[3]=1500; tick(200); ch[3]=1300; tick(200);
 assert(!s.headlight_on && s.marker_lights_on);
 ch[3]=1500; tick(200); ch[3]=1700; tick(200);
 assert(!s.headlight_on && !s.marker_lights_on);
}
int main(void) {
 tick(150); assert(s.mode==RC_SAVE && s.ready);
 step(1); assert(s.selected_point==1); tick(3000); assert(s.selected_point==1);
 ch[1]=1000; tick(100); assert(s.selected_point==1);
 step(0); assert(s.selected_point==0); step(0); assert(s.selected_point==0);
 for(int i=0;i<12;i++) step(1); assert(s.selected_point==9);
 center(); ch[0]=ch[1]=2000; tick(100); assert(s.command_count==0);
 ch[1]=1500; tick(100); assert(s.command_count==0);
 center(); ch[0]=2000; tick(100); assert(s.command_count==1 && s.command_point==9 && s.last_command==1);
 tick(500); assert(s.command_count==1);
 ch[8]=2000; tick(100); assert(s.mode==RC_GO && !s.ready && s.command_count==1 && s.selected_point==0);
 center(); ch[0]=1000; tick(100); assert(s.last_command==4 && s.command_count==2);
 RC_Update(&s,&c,ch,0,t++); tick(100); assert(!s.ready && s.command_count==2);
 center(); ch[0]=2000; tick(100); assert(s.command_count==3);
 c.calibrated=0; tick(100); assert(s.mode==RC_INVALID);
 c.calibrated=1; c.ch2.positive=-1; center(); s.selected_point=4; unsigned before=s.selected_point; ch[1]=2000; tick(100); assert(s.selected_point==before-1);
 uint8_t r[4]={4,0x91,0x6a,0xff}, o[8]; int32_t v[11]={0};
 assert(IBUS_SENS_Reply(r,v,o)==6 && o[2]==0x0b && o[3]==2 && o[4]==0x5b && o[5]==0xff);
 v[0]=IBUS_SENS_GpsStatus(9,12); r[1]=0xa1; r[2]=0x5a;
 assert(IBUS_SENS_Reply(r,v,o)==6 && o[2]==9 && o[3]==12);
 for(unsigned address=0;address<16;address++) for(unsigned command=0x80;command<=0xa0;command+=0x10) {
  r[1]=command|address; uint16_t sum=0xffff-4-r[1]; r[2]=sum; r[3]=sum>>8;
  unsigned n=IBUS_SENS_Reply(r,v,o);
  assert((n!=0)==(address>=1 && address<=11));
  if(n) { sum=0xffff; for(unsigned i=0;i<n-2;i++) sum-=o[i]; assert(o[n-2]==(uint8_t)sum && o[n-1]==sum>>8); }
 }
 r[2]^=1; assert(IBUS_SENS_Reply(r,v,o)==0);
 /* Exercise production calibration and inclusive boundaries. */
 c=rc_config; s=(RcState){0}; ch[8]=1500; ch[0]=1488; ch[1]=1500;
 tick(400); assert(s.ready);
 ch[1]=1699; tick(200); assert(s.selected_point==0);
 ch[1]=1700; tick(200); assert(s.selected_point==1);
 ch[1]=1300; tick(200); assert(s.selected_point==1);
 ch[1]=1480; tick(200); ch[1]=1300; tick(200); assert(s.selected_point==0);
 ch[1]=1520; ch[0]=1480; tick(200); ch[0]=1700; tick(200);
 assert(s.command_count==1 && s.last_command==1);
 tick(300); assert(s.command_count==1);
 ch[0]=1520; tick(200); ch[0]=1300; tick(200);
 assert(s.command_count==2 && s.last_command==2);
 /* All six stable mode transitions reset selection, never launch commands. */
 for (int from=1; from<=3; ++from) for (int to=1; to<=3; ++to) {
  if (from==to) continue;
  ch[0]=ch[1]=1500; ch[8]=500+500*from; tick(400);
  s.selected_point=7; unsigned count=s.command_count;
  ch[8]=500+500*to; tick(50); assert(s.selected_point==7);
  tick(350); assert(s.selected_point==0 && s.command_count==count);
 }
 s.selected_point=6;
 RC_Update(&s,&c,ch,0,t++); tick(400); assert(s.selected_point==6);
 /* Legacy signed 32-bit coordinate serialization. */
 r[0]=4; r[1]=0xaa; r[2]=0x51; r[3]=0xff; v[9]=-1;
 assert(IBUS_SENS_Reply(r,v,o)==8);
 assert(o[2]==255 && o[3]==255 && o[4]==255 && o[5]==255);
 test_lights();
 puts("RC gestures and legacy telemetry protocol: PASS");
}
