#include "bench_simulator.h"
#include "autopilot_state.h"
#include <string.h>

volatile uint8_t bench_simulator_enabled;
static uint8_t active;
static Autopilot saved_autopilot;
static OrientationData saved_orientation;

/* Fixed map fixture. Coordinates rounded to the firmware's 1e-7 degree units. */
static const NavPoint points[4] = {
    {503406916, 285363592},
    {503408524, 285352076},
    {503403537, 285338247},
    {503398221, 285351253}
};

void BenchSimulator_Process(Autopilot *a, uint32_t now) {
    if (!bench_simulator_enabled) {
        if (active) {
            *a = saved_autopilot;
            orientation_data = saved_orientation;
            memset(&a->fix_guard, 0, sizeof(a->fix_guard));
            memset(&a->course_hold, 0, sizeof(a->course_hold));
            Mission_Cancel(&a->mission);
            Maneuver_Cancel(&a->maneuvers);
            a->line.recording=0;
            a->scan.active=0;
            a->command_seen=rc_state.command_count;
            a->last_control_ms=now;
            a->close_hopper=0;
            a->gps_ok = 0;
            /* Simulation cannot lend permission or deferred RC commands to
               real outputs. Require entirely new samples after returning. */
            RC_ResetInput(&rc_state);
            actuator_state=(ActuatorState){.motor_us=actuator_config.center_us,
                .rudder_us=actuator_config.center_us,.ch2_blocked=1};
            active = 0;
        }
        return;
    }
    if (!active) {
        saved_autopilot = *a;
        saved_orientation = orientation_data;
        a->command_seen=rc_state.command_count;
        RC_ResetInput(&rc_state);
        actuator_state=(ActuatorState){.motor_us=actuator_config.center_us,
            .rudder_us=actuator_config.center_us,.ch2_blocked=1};
        Waypoints_Init(&a->waypoints);
        a->waypoints.selected = 1;
        a->waypoints.lakes[0].used = 1;
        for (unsigned i = 0; i < 4; ++i)
            a->waypoints.lakes[0].points[i] = (Waypoint){points[i], 1, APPROACH_STRAIGHT};
        a->waypoints.revision = saved_autopilot.waypoints.revision + 1;
        a->pending_save = 0;
        active = 1;
    }
    autopilot_state.gps = (GPS_Data){
        .latitude_e7 = 503403635, .longitude_e7 = 285354903,
        .hdop = 0.8f, .valid = 1, .fix_quality = 1, .satellites = 12,
        .motion_valid = 1, .course_valid = 0,
        .rmc_ms = now, .gga_ms = now, .last_update_ms = now
    };
    orientation_data = (OrientationData){
        .heading_deg = 135, .timestamp_ms = now,
        .heading_valid = 1, .gyro_valid = 1, .simulated = 1
    };
    a->gps_ok = 1;
    a->home_distance_m = Nav_Distance(points[0], Nav_Position(&autopilot_state.gps));
}
