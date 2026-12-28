# Source from the repository root. Link no hardware, radio, or network driver.
BBX_CONTROLLER='Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c Core/Src/approach.c Core/Src/maneuver.c Core/Src/smart_scan.c'
BBX_REPLAY="Core/Src/bbx_state.c Core/Src/bbx_step.c $BBX_CONTROLLER"
BBX_DEMO="Core/Src/bbx_sink.c Core/Src/blackbox.c Core/Src/boat_log.c Core/Src/fatfs_volume.c Core/Src/obp_archive.c Core/Src/sd_logger.c $BBX_REPLAY"
