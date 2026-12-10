#ifndef POWER_SAFETY_H
#define POWER_SAFETY_H
#include "power_monitor.h"
#include "ap_settings.h"
typedef enum { POWER_SAFE=0, POWER_LOW=1, POWER_CRITICAL=2,
    POWER_OVERCURRENT=4, POWER_UNAVAILABLE=8 } PowerSafetyFlags;
typedef struct { uint32_t since_ms; uint8_t timing, active; } PowerAlarm;
typedef struct {
    PowerAlarm low, critical, current;
    Power_Data sample;
    uint32_t sample_ms;
    uint8_t seen, flags;
} PowerSafety;
void PowerSafety_Publish(PowerSafety *s,const Power_Data *sample,uint32_t now);
/* Advisory telemetry only. Never stops/returns/disarms the boat. Legacy names
   and parameter IDs remain for storage/wire compatibility; thresholds default 0. */
void PowerSafety_Update(PowerSafety *s,const AP_Settings *c,uint32_t now);
#endif
