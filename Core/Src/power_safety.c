#include "power_safety.h"
#include <math.h>
#include <string.h>
static void alarm_update(PowerAlarm *s,int enabled,int trip,int clear,uint32_t delay,uint32_t now) {
    if(!enabled) { memset(s,0,sizeof(*s)); return; }
    if(s->active) { if(clear) s->active=s->timing=0; return; }
    if(!trip) { s->timing=0; return; }
    if(!s->timing) { s->timing=1; s->since_ms=now; }
    if((uint32_t)(now-s->since_ms)>=delay) s->active=1;
}
void PowerSafety_Publish(PowerSafety *s,const Power_Data *sample,uint32_t now) {
    s->sample=*sample; s->sample_ms=now; s->seen=1;
}
void PowerSafety_Update(PowerSafety *s,const AP_Settings *c,uint32_t now) {
    int enabled=c->battery_rtl_v>0 || c->battery_stop_v>0 || c->overcurrent_a>0;
    if(!enabled) { memset(s,0,sizeof(*s)); return; }
    const Power_Data *p=&s->sample;
    if(!s->seen || !p->valid || (uint32_t)(now-s->sample_ms)>=500 ||
       !isfinite(p->voltage_v) || p->voltage_v<=0 || !isfinite(p->current_a) || p->current_a<0) {
        s->low.timing=s->critical.timing=s->current.timing=0;
        s->flags=POWER_UNAVAILABLE;
        return;
    }
    alarm_update(&s->low,c->battery_rtl_v>0,p->voltage_v<=c->battery_rtl_v,
        p->voltage_v>=c->battery_rtl_v+c->battery_hysteresis_v,(uint32_t)c->battery_delay_ms,now);
    alarm_update(&s->critical,c->battery_stop_v>0,p->voltage_v<=c->battery_stop_v,
        p->voltage_v>=c->battery_stop_v+c->battery_hysteresis_v,(uint32_t)c->battery_delay_ms,now);
    alarm_update(&s->current,c->overcurrent_a>0,p->current_a>=c->overcurrent_a,
        p->current_a<c->overcurrent_a*.9f,(uint32_t)c->overcurrent_delay_ms,now);
    s->flags=(s->low.active?POWER_LOW:0) | (s->critical.active?POWER_CRITICAL:0) |
        (s->current.active?POWER_OVERCURRENT:0);
}
