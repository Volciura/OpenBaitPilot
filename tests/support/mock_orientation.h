#ifndef MOCK_ORIENTATION_H
#define MOCK_ORIENTATION_H
#include "navigation.h"
/* Test-only: never linked into the firmware. */
static inline OrientationData MockOrientation(float heading,float yaw,uint32_t now) {
    return (OrientationData){.heading_deg=heading,.yaw_rate_dps=yaw,
        .timestamp_ms=now,.heading_valid=1,.gyro_valid=1};
}
#endif
