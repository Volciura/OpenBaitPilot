#ifndef ORIENTATION_EMULATOR_H
#define ORIENTATION_EMULATOR_H
#include "navigation.h"
/* Software provider, not an emulation of the SHTP electrical/I2C protocol.
   Enable explicitly in the debugger for dry bench tests. Never persisted. */
typedef struct {
    uint8_t enabled, heading_valid, gyro_valid, freeze;
    float heading_deg, yaw_rate_dps, roll_deg, pitch_deg;
    uint32_t last_ms, samples;
} OrientationEmulator;
extern OrientationEmulator bno086_emulator;
void OrientationEmulator_Process(OrientationEmulator *e,uint32_t now);
#endif
