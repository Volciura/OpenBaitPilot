#ifndef MISSION_H
#define MISSION_H
#include "waypoints.h"
#include "approach.h"
#include "maneuver.h"
typedef enum { MISSION_IDLE, MISSION_APPROACH, MISSION_TRAVEL, MISSION_DROP,
    MISSION_CONFIRM, MISSION_WAIT_RC, MISSION_RETURN, MISSION_ANCHOR,
    MISSION_COMPLETE, MISSION_STOPPED, MISSION_HOME_REACHED } MissionState;
typedef enum { AP_OK, AP_BAD_MODE, AP_NO_GPS, AP_NO_ORIENTATION, AP_NO_POINT,
    AP_NO_HOME, AP_BAD_SETTINGS, AP_TIMEOUT, AP_BAD_COMMAND, AP_TOO_FAR,
    AP_STORAGE_UNAVAILABLE, AP_BAD_RECORD, AP_CROSS_TRACK, AP_NO_PROGRESS,
    AP_GEOFENCE, AP_BATTERY_LOW, AP_BATTERY_CRITICAL, AP_OVERCURRENT, AP_NO_POWER,
    AP_APPROACH_UNSAFE, AP_LINE_RISK, AP_LINE_UNKNOWN } AP_Result;
/* Session options are separate from the v1-v3 flash records. */
enum {
    AP_NAV_ALOS=1U, AP_NAV_APPROACH=2U, AP_NAV_ADAPTIVE=4U, AP_NAV_LINE_GUARD=8U
};
typedef struct {
    uint8_t flags, angler_known;
    NavPoint angler;
    float margin_m;
} NavigationOptions;
typedef struct {
    MissionState state;
    AP_Result reason;
    NavPoint target, home, approach, leg_start;
    uint8_t home_valid, point, delivery, session, gps_lost, arrive_timing;
    uint8_t drop_phase, hopper_valid, marker_override, marker_on, anchor_moving;
    uint16_t hopper_us;
    uint32_t phase_ms, leg_ms, arrive_ms, event_count;
    uint8_t event; /* 1 point reached, 2 Home reached */
    float motor, rudder, distance_m, cross_track_m, desired_deg;
    uint32_t progress_ms, progress_fix_sequence;
    float progress_distance_m;
    uint8_t progress_seen;
    HeadingController controller;
    AP_ApproachPlan curve;
    ALOSState alos;
    uint32_t curve_fix;
    uint8_t curved, nav_flags, unloaded, curve_fix_seen, radius_checked, curve_wait_fix;
    NavPoint drop_position;
} Mission;
void Mission_Cancel(Mission *s);
void Mission_Stop(Mission *s,AP_Result reason);
AP_Result Mission_Start(Mission *s,const WaypointStore *w,uint8_t point,uint8_t delivery,
    const GPS_Data *g,const OrientationData *o,const AP_Settings *c,uint8_t gps_ok,uint32_t now);
AP_Result Mission_StartTarget(Mission *s,const Waypoint *target,const Waypoint *home,
    uint8_t point,uint8_t delivery,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint32_t now);
AP_Result Mission_StartGuided(Mission *s,const Waypoint *target,const Waypoint *home,
    uint8_t point,uint8_t delivery,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint32_t now,
    const NavigationOptions *options,const ManeuverModel *model);
ManeuverLoad Mission_Load(const Mission *s);
void Mission_UpdateGuided(Mission *s,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint8_t rc_ok,uint32_t now,float dt,
    const ManeuverModel *model);
void Mission_Update(Mission *s,const GPS_Data *g,const OrientationData *o,
    const AP_Settings *c,uint8_t gps_ok,uint8_t rc_ok,uint32_t now,float dt);
#endif
