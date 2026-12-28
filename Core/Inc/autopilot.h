#ifndef AUTOPILOT_H
#define AUTOPILOT_H
#include "actuators.h"
#include "smart_course_hold.h"
#include "mission.h"
#include "ap_storage.h"
#include "smart_scan.h"
#include "power_safety.h"
typedef enum {
    AP_FAILSAFE_NONE = 0,
    AP_FAILSAFE_RC = 1U << 0,
    AP_FAILSAFE_GPS = 1U << 1,
    AP_FAILSAFE_ORIENTATION = 1U << 2,
    AP_FAILSAFE_TIMEOUT = 1U << 3,
    AP_FAILSAFE_SETTINGS = 1U << 4,
    AP_FAILSAFE_HOME = 1U << 5,
    AP_FAILSAFE_NAVIGATION = 1U << 6,
    AP_FAILSAFE_POWER = 1U << 7
} AP_Failsafe;
#define AP_TRACE_CAPACITY 64U
typedef enum {
    AP_POINT_SAVE_NONE, AP_POINT_SAVE_ACCEPTED, AP_POINT_SAVE_STORED,
    AP_POINT_SAVE_ERROR, AP_POINT_SAVE_DRAFT
} AP_PointSaveState;
typedef enum {
    AP_TRIP_NONE, AP_TRIP_GOTO, AP_TRIP_DELIVERY, AP_TRIP_RETURN,
    AP_TRIP_SCAN, AP_TRIP_ANCHOR
} AP_TripType;
/* RAM diagnostics only. Existing STATUS/TRACE and transmitter bytes stay fixed. */
typedef struct {
    uint32_t command_sequence, command_ms;
    AP_Result command_result;
    uint8_t selected_point, target_point, target_active, trip_type;
    uint8_t command_type, command_point;
} AP_CommandStatus;
typedef struct {
    uint32_t sequence, timestamp_ms;
    int32_t latitude_e7, longitude_e7;
    float speed_mps, heading_deg, desired_deg, cross_track_m, distance_m;
    uint16_t motor_us, rudder_us, hopper_us, gps_age_ms, imu_age_ms;
    uint8_t mode, rc_ok, gps_ok, mission_state, mission_reason, failsafe_flags, power_flags, orientation_ok;
} AP_TraceRecord;
typedef struct {
    AP_TraceRecord records[AP_TRACE_CAPACITY];
    uint32_t sequence;
    uint16_t next, count;
} AP_Trace;
typedef struct {
    AP_Settings settings;
    WaypointStore waypoints;
    SmartCourseHold course_hold;
    Mission mission;
    ScanPlan scan;
    SmartScan smart_scan;
    NavigationOptions navigation;
    ManeuverModel maneuvers;
    AP_LineGuard line;
    AP_LineStatus line_status;
    NavFixGuard fix_guard;
    AP_Storage storage;
    PowerSafety power_safety;
    AP_Trace trace;
    AP_CommandStatus command_status;
    uint32_t point_save_sequence, point_stored_sequence, point_storage_error_sequence, point_stored_count;
    uint8_t point_save_state;
    uint16_t last_rc_channels[14];
    uint8_t last_rc_channels_valid;
    uint32_t last_control_ms, command_seen, result_count, event_count, storage_generation;
    AP_Result result, storage_result;
    uint8_t initialized, gps_ok, rc_ok, mode, event, marker_on;
    uint8_t pending_save, close_hopper;
    uint8_t settings_ok, rc_recovering, failsafe_flags;
    uint32_t failsafe_since_ms;
    float home_distance_m;
} Autopilot;
extern Autopilot autopilot;
void Autopilot_PublishPower(Autopilot *a,const Power_Data *power,uint32_t now);
/* Read-only RAM history; sequence=0 selects newest. Reset clears history. */
const AP_TraceRecord *Autopilot_TraceRead(const Autopilot *a,uint32_t sequence);
void Autopilot_Init(Autopilot *a,const AP_Storage *storage,uint32_t now);
void Autopilot_Update(Autopilot *a,ActuatorState *out,const ActuatorConfig *limits,
    const RcState *rc,const uint16_t channels[10],uint8_t rc_ok,const GPS_Data *gps,
    const OrientationData *orientation,uint32_t now);
/* Failsafe overrides mission confirmation and the saved manual light setting.
   Also called by the parked bench simulator, which skips control updates. */
void Autopilot_UpdateIndicators(Autopilot *a,const RcState *rc,uint8_t rc_ok,uint32_t now);
/* Android calls this with a complete validated transaction; only stopped Save.
   Persistence status is reported separately; RAM success is not durable success. */
AP_Result Autopilot_ApplySettings(Autopilot *a,const AP_Settings *settings);
/* Volatile navigation profile. Only while stopped in Save with live RC. */
AP_Result Autopilot_ConfigureNavigation(Autopilot *a,const NavigationOptions *options);
AP_Result Autopilot_StartScan(Autopilot *a,const NavPoint corners[4],const GPS_Data *gps,
    const OrientationData *orientation,uint32_t now);
AP_Result Autopilot_StartSmartScan(Autopilot *a,const SmartScanProfile *profile,const GPS_Data *gps,
    const OrientationData *orientation,uint32_t now);
void Autopilot_StopScan(Autopilot *a);
int Autopilot_Flush(Autopilot *a);
#endif
