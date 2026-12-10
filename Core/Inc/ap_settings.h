#ifndef AP_SETTINGS_H
#define AP_SETTINGS_H
#include <stdint.h>
#include <stddef.h>
#define AP_SETTINGS_VERSION 3U
#define AP_SETTINGS_V1_COUNT 52U
#define AP_SETTINGS_V2_COUNT 64U
enum {
    AP_PARAMETER_COUNT = 0
#define AP_PARAM(id, name, def, min, max, unit) +1
#include "ap_settings.def"
#undef AP_PARAM
};
typedef struct {
#define AP_PARAM(id, name, def, min, max, unit) float name;
#include "ap_settings.def"
#undef AP_PARAM
} AP_Settings;
typedef struct { uint16_t id; const char *name, *unit; float initial, min, max; size_t offset; } AP_Parameter;
extern const AP_Parameter ap_parameters[];
extern const size_t ap_parameter_count;
void AP_SettingsDefault(AP_Settings *s);
int AP_SettingsValid(const AP_Settings *s);
/* Reject overlap with the approved neutral/Save windows. Does not assign a
   transmitter channel or infer radio loss from unchanging channel values. */
int AP_SettingsFailsafeSafe(const AP_Settings *s);
int AP_SettingsFailsafeMatches(const AP_Settings *s,const uint16_t *channels,size_t count);
/* Repairs only legacy hopper/sentinel conflicts; caller still validates all
   remaining settings and records the returned AP_SETTINGS_REPAIRED_* bits. */
enum { AP_SETTINGS_REPAIRED_HOPPER=1, AP_SETTINGS_REPAIRED_FAILSAFE=2 };
uint8_t AP_SettingsRepairLegacy(AP_Settings *s);
/* Transactional: caller supplies a copy and commits only when stopped. */
int AP_SettingsSet(AP_Settings *s, uint16_t id, float value);
#endif
