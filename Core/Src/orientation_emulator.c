#include "orientation_emulator.h"
OrientationEmulator bno086_emulator={.heading_valid=1,.gyro_valid=1};
void OrientationEmulator_Process(OrientationEmulator *e,uint32_t now) {
    if(!e->enabled) {
        if(e->samples) { orientation_data.heading_valid=orientation_data.gyro_valid=0; e->samples=0; }
        e->last_ms=now; return;
    }
    uint32_t elapsed=now-e->last_ms;
    if(elapsed<20 || e->freeze) return;
    e->last_ms=now;
    /* A long scheduling pause must not invent a full rotation. */
    if(elapsed<=100) e->heading_deg=Nav_Wrap360(e->heading_deg+e->yaw_rate_dps*elapsed*.001f);
    OrientationData data={e->heading_deg,e->yaw_rate_dps,e->roll_deg,e->pitch_deg,now,e->heading_valid,e->gyro_valid,1};
    Orientation_Publish(&data); ++e->samples;
}
