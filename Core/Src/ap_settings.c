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
int AP_SettingsFailsafeSafe(const AP_Settings *s) {
    if(!isfinite(s->ibus_fs_channel) || s->ibus_fs_channel<0 || s->ibus_fs_channel>14 ||
       s->ibus_fs_channel!=floorf(s->ibus_fs_channel) || !isfinite(s->ibus_fs_value) ||
       !isfinite(s->ibus_fs_tolerance)) return 0;
    if(!s->ibus_fs_channel) return 1;
    float low=0,high=0;
    switch((unsigned)s->ibus_fs_channel) {
    case 1: case 2: case 4: low=1480; high=1520; break;
    case 3: low=980; high=1020; break;
    case 9: low=1400; high=1600; break;
    default: return 1;
    }
    return s->ibus_fs_value+s->ibus_fs_tolerance<low ||
        s->ibus_fs_value-s->ibus_fs_tolerance>high;
}
int AP_SettingsFailsafeMatches(const AP_Settings *s,const uint16_t *channels,size_t count) {
    if(!channels || !AP_SettingsFailsafeSafe(s) || !s->ibus_fs_channel || s->ibus_fs_channel>count) return 0;
    return fabsf((float)channels[(unsigned)s->ibus_fs_channel-1]-s->ibus_fs_value)<=s->ibus_fs_tolerance;
}
static int hopper_valid(const AP_Settings *s) {
    return isfinite(s->hopper_open_us) && isfinite(s->hopper_closed_us) &&
        s->hopper_open_us>=1000 && s->hopper_open_us<=2000 &&
        s->hopper_closed_us>=1000 && s->hopper_closed_us<=2000 &&
        s->hopper_open_us==floorf(s->hopper_open_us) &&
        s->hopper_closed_us==floorf(s->hopper_closed_us) &&
        s->hopper_open_us!=s->hopper_closed_us;
}
uint8_t AP_SettingsRepairLegacy(AP_Settings *s) {
    uint8_t repaired=0;
    /* Only repair values the old validator accepted; corrupt/nonfinite values
       still invalidate the record instead of hiding arbitrary corruption. */
    if(isfinite(s->hopper_open_us) && isfinite(s->hopper_closed_us) &&
       s->hopper_open_us>=1000 && s->hopper_open_us<=2000 &&
       s->hopper_closed_us>=1000 && s->hopper_closed_us<=2000 && !hopper_valid(s)) {
        s->hopper_open_us=2000; s->hopper_closed_us=1000;
        repaired|=AP_SETTINGS_REPAIRED_HOPPER;
    }
    if(isfinite(s->ibus_fs_channel) && s->ibus_fs_channel>=1 && s->ibus_fs_channel<=14 &&
       s->ibus_fs_channel==floorf(s->ibus_fs_channel) &&
       isfinite(s->ibus_fs_value) && s->ibus_fs_value>=0 && s->ibus_fs_value<=4095 &&
       isfinite(s->ibus_fs_tolerance) && s->ibus_fs_tolerance>=0 && s->ibus_fs_tolerance<=100 &&
       !AP_SettingsFailsafeSafe(s)) {
        s->ibus_fs_channel=0;
        repaired|=AP_SETTINGS_REPAIRED_FAILSAFE;
    }
    return repaired;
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
        hopper_valid(s) && AP_SettingsFailsafeSafe(s);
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
