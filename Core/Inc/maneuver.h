#ifndef MANEUVER_H
#define MANEUVER_H
#include "navigation.h"

/* RAM only. Load describes the mission phase, not a hopper mass sensor. */
typedef enum { MANEUVER_UNKNOWN, MANEUVER_LOADED, MANEUVER_EMPTY } ManeuverLoad;
typedef struct {
    NavPoint origin;
    uint32_t fix_ms, sequence;
    float track_deg, beta_rad;
    uint8_t active;
} ALOSState;

typedef struct {
    float radius_m, width_m, coast_m, delay_s, settle_s, sigma_m;
    uint16_t count, coast_count;
    uint8_t trusted;
} ManeuverEstimate;
typedef struct {
    float radius_m, radius_m2, width_m, coast_m, delay_s, settle_s;
    float speed_mps, rudder, angle_deg, response_dps;
    uint16_t count, coast_count;
} ManeuverBin;
typedef struct {
    NavPoint origin, last;
    uint32_t start_ms, last_ms, fix_ms, sequence, released_ms, settled_ms, coast_ms;
    float start_deg, last_deg, angle_deg, gyro_deg, rudder_seconds, drive_s;
    float travel_m, width_m, coast_m, delay_s, speed_mps, turn_deg;
    int8_t sign;
    uint8_t load, fixes, turning, released, settling, coasting;
} ManeuverTurn;

#define MANEUVER_LOG_CAPACITY 64U
typedef struct {
    uint32_t timestamp_ms, fix_ms, sequence, imu_ms;
    NavPoint position;
    float speed_mps, course_deg, heading_deg, yaw_rate_dps, hdop;
    uint16_t motor_us, rudder_us, hopper_us;
    uint8_t load, valid, course_valid;
} ManeuverRecord;
typedef struct {
    ManeuverBin bins[2][2][2][2]; /* phase, turn sign, speed, rudder */
    ManeuverTurn turn;
    ManeuverRecord records[MANEUVER_LOG_CAPACITY];
    uint32_t accepted, rejected;
    uint8_t next, count, armed;
} ManeuverModel;

/* Call after command arbitration. valid requires an uninterrupted automatic
   manoeuvre with RC, real IMU, checked GPS and no faults. Right is positive.
   Cancel on replacement, bench transitions or manual takeover. */
void Maneuver_Update(ManeuverModel *m,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint32_t now,float rudder,uint16_t motor_us,
    uint16_t rudder_us,uint16_t hopper_us,ManeuverLoad load,int valid);
void Maneuver_Cancel(ManeuverModel *m);
/* Untrusted estimates have zero radius. Always retain the planning margin. */
ManeuverEstimate Maneuver_Estimate(const ManeuverModel *m,float speed_mps,
    float rudder,ManeuverLoad load);
/* Only for straight legs after Nav_CheckFix. Reset at leg boundaries and faults. */
float ALOS_Guidance(ALOSState *s,NavPoint origin,float track,const GPS_Data *g,
    const AP_Settings *c,uint32_t now,float *cross);
float Maneuver_Heading(HeadingController *s,float desired,const OrientationData *o,
    const AP_Settings *c,float dt,const ManeuverModel *m,float speed_mps,ManeuverLoad load);
#endif
