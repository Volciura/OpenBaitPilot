#include <assert.h>
#include <stdio.h>
#include "actuators.h"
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
  ch[2]=1500; Actuators_Update(&s,&c,RC_MANUAL,ch,1,152);
  assert(s.motor_us==1750 && s.ch2_blocked);
  ch[1]=1500; Actuators_Update(&s,&c,RC_MANUAL,ch,1,153);
  assert(s.motor_us==1750 && s.ch2_blocked);
  ch[1]=demand; ch[2]=1020;
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,154);
  assert(s.motor_us==1500 && s.ch2_blocked);
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,1000);
  assert(s.motor_us==1500); /* No timed automatic release. */
  ch[1]=i?1520:1480;
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,1001);
  assert(s.motor_us==1500 && !s.ch2_blocked);
  ch[1]=demand; Actuators_Update(&s,&c,RC_MANUAL,ch,1,1002);
  assert(s.motor_us==demand);
  ch[2]=2100; Actuators_Update(&s,&c,RC_MANUAL,ch,1,1003);
  assert(s.motor_us==2000); /* Existing CH3 upper clamp. */
  Actuators_Update(&s,&c,RC_MANUAL,ch,0,1004);
  assert(s.motor_us==1500 && !s.armed);
  Actuators_Update(&s,&c,RC_MANUAL,ch,1,2000);
  assert(s.motor_us==1500 && !s.armed);
 }
 puts("actuators: passed");
}
