#include "actuators.h"
ActuatorConfig actuator_config = {1500,20,1000,2000,2000,1000,2000,1000,2000,150};
ActuatorState actuator_state;
static unsigned distance(uint16_t a,uint16_t b) { return a>b?a-b:b-a; }
static void update(ActuatorState *s,const ActuatorConfig *c,RcMode mode,
                   const uint16_t *ch,uint8_t valid,uint32_t now,uint8_t fresh) {
    uint8_t was_neutral=s->motor_us==c->center_us;
    s->motor_us=c->center_us;
    s->rudder_us=c->center_us;
    if (!valid || mode!=RC_MANUAL) {
        s->manual=s->armed=s->timing=0;
        s->ch2_blocked=1;
        /* Hold the last commanded hopper position; no unsolicited dump. */
        return;
    }
    if (!s->manual) {
        s->manual=1; s->armed=s->timing=0;
        s->ch2_blocked=1;
        s->vrb_anchor=ch[5]; s->swd_anchor=ch[9]; s->hopper_source=0;
    }
    s->rudder_us=distance(ch[0],c->center_us)<=c->tolerance?c->center_us:ch[0];
    /* Require both throttle controls at rest after boot/mode change/RC loss. */
    if (!s->armed && fresh) {
        if (distance(ch[1],c->center_us)<=c->tolerance &&
            distance(ch[2],c->ch3_min)<=c->tolerance) {
            if (!s->timing) { s->timing=1; s->neutral_since=now; }
            if ((uint32_t)(now-s->neutral_since)>=c->neutral_ms) s->armed=1;
        } else s->timing=0;
    }
    if(s->armed) {
        if(distance(ch[2],c->ch3_min)>c->tolerance) {
            /* Ignore CH2, including neutral, until CH3 has been released. */
            s->ch2_blocked=1;
            if(ch[2]>c->ch3_min+c->tolerance && c->ch3_max>c->ch3_min && c->forward_us>=c->center_us) {
                uint16_t v=ch[2]>c->ch3_max?c->ch3_max:ch[2];
                s->motor_us=c->center_us+(uint32_t)(v-c->ch3_min)*(c->forward_us-c->center_us)/(c->ch3_max-c->ch3_min);
            }
        } else if(distance(ch[1],c->center_us)<=c->tolerance) {
            if(fresh) s->ch2_blocked=0;
        } else if(!s->ch2_blocked) {
            s->motor_us=ch[1];
        }
    }
    /* A dwell can expire between i-BUS frames. Never start from a cached stick. */
    if(was_neutral && !fresh) s->motor_us=c->center_us;
    else s->motor_us=Actuators_LimitMotor(s->motor_us,c->center_us,s->esc_blocked);
    unsigned vrb=distance(ch[5],s->vrb_anchor)>c->tolerance;
    unsigned swd=distance(ch[9],s->swd_anchor)>c->tolerance;
    if(swd) { s->swd_anchor=ch[9]; s->hopper_source=2; }
    if(vrb) { s->vrb_anchor=ch[5]; s->hopper_source=1; }
    if(s->hopper_source==1) s->hopper_us=ch[5];
    else if(s->hopper_source==2) s->hopper_us=ch[9];
}

void Actuators_Update(ActuatorState *s,const ActuatorConfig *c,RcMode mode,
                      const uint16_t *ch,uint8_t valid,uint32_t now) {
    update(s,c,mode,ch,valid,now,1);
}
void Actuators_UpdateFrame(ActuatorState *s,const ActuatorConfig *c,const RcState *rc,
                           const uint16_t *ch,uint8_t valid,uint32_t now) {
    if(!rc->frame_tracked) {
        /* Existing pure logic fixtures explicitly supply new synthetic samples. */
        Actuators_Update(s,c,rc->mode,ch,valid,now);
        return;
    }
    if(rc->frame_reset) s->timing=0;
    update(s,c,rc->mode,ch,valid,rc->frame_ms,rc->frame_fresh);
}
