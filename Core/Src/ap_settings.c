#include "ap_settings.h"
#include <math.h>
const AP_Parameter ap_parameters[]={
#define AP_PARAM(id, name, def, min, max, unit) {id,#name,unit,def,min,max,offsetof(AP_Settings,name)},
#include "ap_settings.def"
#undef AP_PARAM
};
const size_t ap_parameter_count=sizeof(ap_parameters)/sizeof(ap_parameters[0]);
void AP_SettingsDefault(AP_Settings *s) {
#define AP_PARAM(id, name, def, min, max, unit) s->name=def;
#include "ap_settings.def"
#undef AP_PARAM
}
int AP_SettingsValid(const AP_Settings *s) {
    for(size_t i=0;i<ap_parameter_count;++i) {
        const AP_Parameter *p=&ap_parameters[i];
        float v=*(const float *)((const char *)s+p->offset);
        if(!isfinite(v) || v<p->min || v>p->max) return 0;
    }
    return (s->sch_enabled==0 || s->sch_enabled==1) &&
        (s->home_anchor_enabled==0 || s->home_anchor_enabled==1) &&
        (s->rudder_direction==1 || s->rudder_direction==-1) &&
        s->min_satellites==floorf(s->min_satellites) &&
        s->ibus_fs_channel==floorf(s->ibus_fs_channel) &&
        s->ibus_fs_value==floorf(s->ibus_fs_value) &&
        s->ibus_fs_tolerance==floorf(s->ibus_fs_tolerance) &&
        (!s->battery_rtl_v || !s->battery_stop_v || s->battery_stop_v<s->battery_rtl_v) &&
        s->max_speed_mps>s->min_gps_speed_mps &&
        s->slowdown_distance_m>s->arrival_radius_m &&
        s->approach_radius_m>s->arrival_radius_m &&
        s->anchor_exit_radius_m>s->arrival_radius_m &&
        s->approach_fraction<=s->cruise_fraction && s->departure_fraction<=s->cruise_fraction &&
        s->hopper_open_us!=s->hopper_closed_us;
}
int AP_SettingsSet(AP_Settings *s,uint16_t id,float v) {
    for(size_t i=0;i<ap_parameter_count;++i) if(ap_parameters[i].id==id) {
        AP_Settings copy=*s;
        *(float *)((char *)&copy+ap_parameters[i].offset)=v;
        if(!AP_SettingsValid(&copy)) return 0;
        *s=copy; return 1;
    }
    return 0;
}
