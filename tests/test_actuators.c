#include <assert.h>
#include <stdio.h>
#include "actuators.h"

static void frame_neutral(void) {
 ActuatorState out={0}; RcState rc={.mode=RC_MANUAL,.confirmed_mode=RC_MANUAL};
 RcFrame f={.channels={1500,1500,1000,1500,1500,1000,1500,1500,1000,1000},.valid=1};
 for(unsigned t=0;t<=140;t+=10) {
  ++f.sequence; f.received_ms=t;
  RC_UpdateFrame(&rc,&rc_config,&f,t);
  Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,t);
 }
 assert(!out.armed);
 for(unsigned t=141;t<=159;++t) {
  RC_UpdateFrame(&rc,&rc_config,&f,t);
  Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,t);
  assert(!out.armed); /* Cached neutral cannot finish the 150 ms hold. */
 }
 ++f.sequence; f.received_ms=160;
 RC_UpdateFrame(&rc,&rc_config,&f,160);
 Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,160);
 assert(out.armed);
 /* Cached neutral endpoints remain neutral; freshness gates only unlatching. */
 for(unsigned end=0;end<2;++end) {
  f.channels[1]=end?1520:1480;
  ++f.sequence; f.received_ms=161+end*2;
  RC_UpdateFrame(&rc,&rc_config,&f,f.received_ms);
  Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,f.received_ms);
  assert(out.motor_us==1500);
  RC_UpdateFrame(&rc,&rc_config,&f,f.received_ms+1);
  Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,f.received_ms+1);
  assert(!rc.frame_fresh && out.motor_us==1500);
 }
 f.channels[1]=1500;
 f.channels[2]=1800; ++f.sequence; f.received_ms=170;
 RC_UpdateFrame(&rc,&rc_config,&f,170);
 Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,170);
 assert(out.motor_us==1900);
 /* Release CH3 with neutral CH2, then hold reverse through the dwell. */
 out.esc_blocked=ESC_BLOCK_REVERSE;
 f.channels[2]=1000;
 for(unsigned t=180;t<=670;t+=10) {
  if(t>180) f.channels[1]=1200;
  ++f.sequence; f.received_ms=t;
  RC_UpdateFrame(&rc,&rc_config,&f,t);
  Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,t);
  assert(out.motor_us==1500 && !out.ch2_blocked);
 }
 out.esc_blocked=0;
 RC_UpdateFrame(&rc,&rc_config,&f,680);
 Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,680);
 assert(!rc.frame_fresh && out.motor_us==1500);
 ++f.sequence; f.received_ms=690; f.channels[1]=1300;
 RC_UpdateFrame(&rc,&rc_config,&f,690);
 Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,690);
 assert(out.motor_us==1300);
 RC_UpdateFrame(&rc,&rc_config,&f,790);
 Actuators_UpdateFrame(&out,&actuator_config,&rc,f.channels,1,790);
 assert(!out.armed && out.motor_us==1500);
}
int main(void) {
 ActuatorState s={0}; ActuatorConfig c=actuator_config;
 uint16_t ch[10]={1500,1500,1000,1500,1500,1000,1000,1000,1000,1000};
 Actuators_Update(&s,&c,RC_MANUAL,ch,1,0);
 assert(!s.armed && s.motor_us==1500 && s.hopper_us==0);
 Actuators_Update(&s,&c,RC_MANUAL,ch,1,150); assert(s.armed);
 ch[2]=2000; Actuators_Update(&s,&c,RC_MANUAL,ch,1,151); assert(s.motor_us==2000);
 ch[1]=1300; Actuators_Update(&s,&c,RC_MANUAL,ch,1,152); assert(s.motor_us==2000);
 ch[1]=1520; ch[2]=1020; ch[0]=1480;
 Actuators_Update(&s,&c,RC_MANUAL,ch,1,153); assert(s.motor_us==1500 && s.rudder_us==1500);
 ch[2]=1500; ch[0]=1240; Actuators_Update(&s,&c,RC_MANUAL,ch,1,154); assert(s.motor_us==1750 && s.rudder_us==1240);
 ch[9]=2000; Actuators_Update(&s,&c,RC_MANUAL,ch,1,155); assert(s.hopper_us==2000);
 ch[5]=1020; Actuators_Update(&s,&c,RC_MANUAL,ch,1,156); assert(s.hopper_source==2);
 ch[5]=1300; ch[9]=1000; Actuators_Update(&s,&c,RC_MANUAL,ch,1,157); assert(s.hopper_source==1 && s.hopper_us==1300);
 Actuators_Update(&s,&c,RC_SAVE,ch,1,158); assert(s.motor_us==1500 && s.rudder_us==1500 && s.hopper_us==1300);
 Actuators_Update(&s,&c,RC_GO,ch,1,159); assert(s.motor_us==1500);
 Actuators_Update(&s,&c,RC_MANUAL,ch,1,160); assert(!s.armed && s.motor_us==1500);
 ch[2]=1000; Actuators_Update(&s,&c,RC_MANUAL,ch,1,170);
 Actuators_Update(&s,&c,RC_MANUAL,ch,1,320); assert(s.armed);
 Actuators_Update(&s,&c,RC_MANUAL,ch,0,321); assert(!s.armed && s.motor_us==1500);
 /* Exercise both forward and reverse held on CH2 during CH3 takeover. */
 for (unsigned i=0;i<2;++i) {
  uint16_t demand=i?1700:1300;
  s=(ActuatorState){0}; ch[1]=1500; ch[2]=1000;
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,0);
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,150);
  ch[1]=demand; Actuators_Update(&s,&c,RC_MANUAL,ch,1,151);
  assert(s.motor_us==demand);
  /* TIM3 still requires a dwell if CH3 takes over from reverse. */
  s.esc_blocked=i?ESC_BLOCK_REVERSE:ESC_BLOCK_FORWARD;
  ch[2]=1500; Actuators_Update(&s,&c,RC_MANUAL,ch,1,152);
  assert(s.motor_us==(i?1750:1500) && s.ch2_blocked);
  ch[1]=1500; Actuators_Update(&s,&c,RC_MANUAL,ch,1,153);
  assert(s.motor_us==(i?1750:1500) && s.ch2_blocked);
  ch[1]=demand; ch[2]=1020;
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,154);
  assert(s.motor_us==1500 && s.ch2_blocked);
  s.esc_blocked=0; /* Long stop clears the PWM block, not the CH2 latch. */
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,1000);
  assert(s.motor_us==1500); /* No timed automatic release. */
  ch[1]=i?1520:1480;
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,1001);
  assert(s.motor_us==1500 && !s.ch2_blocked);
  ch[1]=demand; Actuators_Update(&s,&c,RC_MANUAL,ch,1,1002);
  assert(s.motor_us==demand);
  s.esc_blocked=i?ESC_BLOCK_REVERSE:ESC_BLOCK_FORWARD;
  ch[2]=2100; Actuators_Update(&s,&c,RC_MANUAL,ch,1,1003);
  assert(s.motor_us==(i?2000:1500));
  s.esc_blocked=0;
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,1503);
  assert(s.motor_us==2000); /* Existing CH3 upper clamp after the dwell. */
  Actuators_Update(&s,&c,RC_MANUAL,ch,0,1504);
  assert(s.motor_us==1500 && !s.armed);
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,2000);
  assert(s.motor_us==1500 && !s.armed);
 }
 frame_neutral();
 puts("actuators: passed");
}
