#ifndef POWER_MONITOR_H
#define POWER_MONITOR_H
#include <stdint.h>
#define POWER_VOLTAGE_MULTIPLIER 10.1f
#define POWER_CURRENT_PER_VOLT 17.0f
#define POWER_CURRENT_OFFSET_V 0.0f
typedef struct { float voltage_v,current_a,power_w,consumed_mah; uint8_t valid; } Power_Data;
typedef struct {
    float voltage_multiplier,current_per_volt,current_offset_v,adc_reference_voltage;
    float filter_tau_ms;
    uint32_t sample_period_ms,timeout_ms;
} Power_Config;
typedef struct { Power_Data data; uint32_t last_ms; } PowerMonitor;
extern Power_Config power_config;
void Power_Update(PowerMonitor *p, const Power_Config *c, uint16_t voltage, uint16_t current, uint32_t now);
void Power_Refresh(PowerMonitor *p, const Power_Config *c, uint32_t now);
#endif
