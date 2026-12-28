#ifndef SMART_SCAN_H
#define SMART_SCAN_H

#include "scan_planner.h"

#define SMART_SCAN_BANDS 8U
#define SMART_SCAN_PROFILE_AGE_MS 30000U

/* Input from a trusted, georeferenced survey. Each equal-width strip spans
   both long edges, ordered from edge 0-1 towards 3-2. Use conservative depth
   below the transducer and a lower bound on usable sample rate after losses.
   No sonar format, sensor characteristics or Wi-Fi command are implied. */
typedef struct {
    float depth_m, quality; /* quality 0..1, values below .5 are unusable */
} SmartScanBand;

typedef struct {
    NavPoint corners[4]; /* exact sector AND sweep order */
    uint32_t timestamp_ms; /* oldest observation, local monotonic clock */
    float beam_deg, samples_hz; /* full down-looking beam angle */
    float max_speed_mps; /* calibrated survey speed limit */
    float turn_radius_m; /* conservative outer radius at survey speed */
    float max_length_m; /* planned passes and connectors, excludes transit */
    uint8_t band_count; /* zero disables adaptation */
    SmartScanBand bands[SMART_SCAN_BANDS];
    float missed_fraction[SMART_SCAN_BANDS]; /* prior coverage gaps 0..1, zero if unknown */
} SmartScanProfile;

typedef struct {
    float length_m, survey_seconds; /* ideal straight pass time, excludes turns */
    float min_step_m, max_step_m;
    float coverage_shortfall_m; /* worst planned gap above desired step */
    uint16_t speed_cm_s[SCAN_MAX_POINTS/2]; /* one setpoint per survey pass */
    uint8_t adaptive;
    uint8_t controlling;
    uint16_t leg;
    uint32_t fix_sequence, fix_ms;
    float fraction, last_error;
} SmartScan;

/* Foreground only. Use candidate buffers and validate every leg with the
   regular mission checks before atomically accepting BOTH outputs. Missing
   or stale observations select Scan_Build. An infeasible surveyed plan fails.
   The accepted plan is self-contained and requires no live sonar connection. */
int SmartScan_Build(ScanPlan *plan,SmartScan *scan,const NavPoint corners[4],
    const AP_Settings *settings,const SmartScanProfile *profile,uint32_t now);

/* A temporary ceiling for the normal mission controller, never a PWM command.
   Apply only to a scan. Transit and connecting legs use the original limit. */
float SmartScan_Throttle(SmartScan *scan,const ScanPlan *plan,
    const AP_Settings *settings,const GPS_Data *gps,uint32_t now);

#endif
