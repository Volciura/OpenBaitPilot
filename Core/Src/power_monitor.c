#include "power_monitor.h"
#include <math.h>
Power_Config power_config={POWER_VOLTAGE_MULTIPLIER,POWER_CURRENT_PER_VOLT,POWER_CURRENT_OFFSET_V,3.3f,200.0f,50,500};
void Power_Refresh(PowerMonitor *p,const Power_Config *c,uint32_t now) {
    if((uint32_t)(now-p->last_ms)>=c->timeout_ms) p->data.valid=0;
}
void Power_Update(PowerMonitor *p,const Power_Config *c,uint16_t voltage,uint16_t current,uint32_t now) {
    uint32_t dt=now-p->last_ms;
    if(voltage>=4095 || current>=4095 || !isfinite(c->adc_reference_voltage) || c->adc_reference_voltage<=0 ||
       !isfinite(c->voltage_multiplier) || c->voltage_multiplier<=0 ||
       !isfinite(c->current_per_volt) || c->current_per_volt<=0 || !isfinite(c->current_offset_v) ||
       !isfinite(c->filter_tau_ms) || c->filter_tau_ms<0) { p->data.valid=0; return; }
    float v=voltage*c->adc_reference_voltage/4095.0f*c->voltage_multiplier;
    float a=(current*c->adc_reference_voltage/4095.0f-c->current_offset_v)*c->current_per_volt;
    if(a<0) a=0;
    if(p->data.valid && dt<c->timeout_ms) {
        float alpha=dt/(c->filter_tau_ms+dt);
        if(!dt) alpha=0;
        float previous=p->data.current_a;
        p->data.voltage_v+=alpha*(v-p->data.voltage_v);
        p->data.current_a+=alpha*(a-p->data.current_a);
        p->data.consumed_mah+=(previous+p->data.current_a)*0.5f*dt/3600.0f;
    } else { p->data.voltage_v=v; p->data.current_a=a; }
    p->last_ms=now; p->data.power_w=p->data.voltage_v*p->data.current_a; p->data.valid=1;
}
