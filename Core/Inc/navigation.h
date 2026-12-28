#ifndef NAVIGATION_H
#define NAVIGATION_H
#include "gps.h"
#include "ap_settings.h"
typedef struct { int32_t lat_e7, lon_e7; } NavPoint;
/* Boat frame: heading clockwise from true north, positive yaw = right turn.
   Hardware provider must transform axes and supply magnetic heading before
   configured offset/declination; never synthesize heading from GPS COG. */
typedef struct {
    float heading_deg, yaw_rate_dps, roll_deg, pitch_deg;
    uint32_t timestamp_ms;
    uint8_t heading_valid, gyro_valid, simulated;
} OrientationData;
typedef struct { float integral, output, target, gain_trim; uint8_t initialized; } HeadingController;
typedef struct { NavPoint last; uint32_t last_ms, last_sequence; uint8_t seen, good; } NavFixGuard;
extern OrientationData orientation_data;
void Orientation_Publish(const OrientationData *data);
int Nav_PointValid(NavPoint p);
NavPoint Nav_Position(const GPS_Data *g);
float Nav_Wrap180(float angle);
float Nav_Wrap360(float angle);
float Nav_Clamp(float v,float low,float high);
void Nav_Offset(NavPoint origin,NavPoint point,float *north,float *east);
NavPoint Nav_Project(NavPoint origin,float north,float east);
float Nav_Distance(NavPoint a,NavPoint b);
float Nav_Bearing(NavPoint a,NavPoint b);
float Nav_Guidance(NavPoint origin,float track,NavPoint current,const AP_Settings *c,float *cross);
int Nav_GpsValid(const GPS_Data *g,const AP_Settings *c,uint32_t now);
int Nav_OrientationValid(const OrientationData *o,const AP_Settings *c,uint32_t now);
int Nav_CheckFix(NavFixGuard *s,const GPS_Data *g,const AP_Settings *c,uint32_t now);
float Nav_Heading(const OrientationData *o,const AP_Settings *c);
void Heading_Reset(HeadingController *s,float output);
float Heading_Update(HeadingController *s,float desired,const OrientationData *o,const AP_Settings *c,float dt);
float Heading_UpdateScheduled(HeadingController *s,float desired,const OrientationData *o,
    const AP_Settings *c,float dt,float trim);
#endif
