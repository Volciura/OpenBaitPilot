#!/bin/sh
set -eu
export UBSAN_OPTIONS=halt_on_error=1
cd "$(dirname "$0")/.."
BUILD_DIR=$(mktemp -d /tmp/openbait-tests.XXXXXX)
trap 'rm -rf "$BUILD_DIR"' EXIT HUP INT TERM
CC=${CC:-cc}
FLAGS='-std=c11 -Wall -Wextra -Werror -fsanitize=undefined -g -ICore/Inc'
P7_HAL='-DSTM32F407xx -DUSE_HAL_DRIVER -isystem Drivers/STM32F4xx_HAL_Driver/Inc -isystem Drivers/CMSIS/Device/ST/STM32F4xx/Include -isystem Drivers/CMSIS/Include'
python3 tests/check_p7_pinout.py
$CC $FLAGS $P7_HAL tests/test_p7_board.c Core/Src/gps.c Core/Src/power_monitor.c -lm -o "$BUILD_DIR/p7_board"
"$BUILD_DIR/p7_board"
$CC $FLAGS $P7_HAL tests/test_bridge_uart.c -o "$BUILD_DIR/bridge_uart"
"$BUILD_DIR/bridge_uart"
. tools/blackbox/host_sources.sh
AUTOPILOT=$BBX_CONTROLLER
$CC $FLAGS tests/test_gps_power.c Core/Src/gps.c Core/Src/power_monitor.c -lm -o "$BUILD_DIR/gps"
$CC $FLAGS tests/test_rc_sens.c Core/Src/rc_mapping.c Core/Src/ibus_sens.c -o "$BUILD_DIR/rc"
$CC $FLAGS tests/test_actuators.c Core/Src/actuators.c Core/Src/rc_mapping.c -o "$BUILD_DIR/actuators"
$CC -Itests/pwm_stubs $FLAGS tests/test_actuator_pwm.c Core/Src/actuators.c Core/Src/actuator_pwm.c -o "$BUILD_DIR/actuator_pwm"
$CC $FLAGS tests/test_autopilot.c $AUTOPILOT -lm -o "$BUILD_DIR/autopilot"
$CC $FLAGS tests/test_failsafe.c $AUTOPILOT Core/Src/rc_mapping.c -lm -o "$BUILD_DIR/failsafe"
$CC $FLAGS -Itests/stubs tests/test_ibus_failsafe.c Core/Src/ibus.c $AUTOPILOT Core/Src/rc_mapping.c -lm -o "$BUILD_DIR/ibus_failsafe"
$CC $FLAGS tests/test_flash_journal.c Core/Src/flash_journal.c Core/Src/orientation_emulator.c $AUTOPILOT -lm -o "$BUILD_DIR/flash"
$CC $FLAGS tests/test_bridge_protocol.c Core/Src/bridge_protocol.c Core/Src/boat_log.c $AUTOPILOT -lm -o "$BUILD_DIR/bridge"
$CC $FLAGS tests/test_boat_log.c Core/Src/boat_log.c Core/Src/gps.c $AUTOPILOT -lm -o "$BUILD_DIR/boat_log"
"$BUILD_DIR/gps"
"$BUILD_DIR/rc"
"$BUILD_DIR/actuators"
"$BUILD_DIR/actuator_pwm"
"$BUILD_DIR/autopilot"
"$BUILD_DIR/failsafe"
"$BUILD_DIR/ibus_failsafe"
"$BUILD_DIR/flash"
"$BUILD_DIR/bridge"
"$BUILD_DIR/boat_log"

$CC $FLAGS tests/test_mavlink_tunnel.c -o "$BUILD_DIR/tunnel"
"$BUILD_DIR/tunnel"

$CC $FLAGS tests/test_safety.c Core/Src/loop_guard.c $AUTOPILOT -lm -o "$BUILD_DIR/safety"
"$BUILD_DIR/safety"
$CC $FLAGS tests/test_bno086.c Core/Src/bno086_protocol.c Core/Src/navigation.c Core/Src/ap_settings.c -lm -o "$BUILD_DIR/bno086"
"$BUILD_DIR/bno086"
$CC -Itests/bno_stubs $FLAGS tests/test_bno086_transport.c Core/Src/bno086.c Core/Src/bno086_protocol.c Core/Src/navigation.c Core/Src/ap_settings.c -lm -o "$BUILD_DIR/bno086_transport"
"$BUILD_DIR/bno086_transport"
$CC $FLAGS tests/test_audit_core.c $AUTOPILOT -lm -o "$BUILD_DIR/audit_core"
"$BUILD_DIR/audit_core"
$CC $FLAGS tests/test_bench_simulator.c Core/Src/bench_simulator.c Core/Src/autopilot_state.c Core/Src/orientation_emulator.c Core/Src/rc_mapping.c $AUTOPILOT -lm -o "$BUILD_DIR/bench_simulator"
"$BUILD_DIR/bench_simulator"
$CC $FLAGS tests/test_navigation_epochs.c Core/Src/gps.c Core/Src/navigation.c Core/Src/approach.c Core/Src/maneuver.c Core/Src/mission.c Core/Src/waypoints.c Core/Src/smart_course_hold.c Core/Src/ap_settings.c -lm -o "$BUILD_DIR/navigation_epochs"
"$BUILD_DIR/navigation_epochs"

$CC $FLAGS tests/test_approach.c Core/Src/approach.c Core/Src/navigation.c -lm -o "$BUILD_DIR/approach"
"$BUILD_DIR/approach"
$CC $FLAGS tests/test_smart_scan.c Core/Src/smart_scan.c Core/Src/scan_planner.c Core/Src/navigation.c Core/Src/ap_settings.c -lm -o "$BUILD_DIR/smart_scan"
"$BUILD_DIR/smart_scan"
$CC $FLAGS tests/test_maneuver.c Core/Src/maneuver.c Core/Src/navigation.c Core/Src/ap_settings.c -lm -o "$BUILD_DIR/maneuver"
"$BUILD_DIR/maneuver"
$CC $FLAGS tests/test_guided_mission.c $AUTOPILOT -lm -o "$BUILD_DIR/guided_mission"
"$BUILD_DIR/guided_mission"

$CC -Itests/sd_stubs $FLAGS tests/test_sd_disk.c -o "$BUILD_DIR/sd_disk"
"$BUILD_DIR/sd_disk"
$CC $FLAGS tests/test_obp_archive.c Core/Src/obp_archive.c Core/Src/fatfs_volume.c -o "$BUILD_DIR/obp_archive"
"$BUILD_DIR/obp_archive"
$CC $FLAGS tests/test_sd_logger.c Core/Src/sd_logger.c Core/Src/obp_archive.c Core/Src/fatfs_volume.c Core/Src/boat_log.c Core/Src/bridge_protocol.c $AUTOPILOT -lm -o "$BUILD_DIR/sd_logger"
"$BUILD_DIR/sd_logger"
$CC $FLAGS tests/test_sd_backup.c Core/Src/sd_backup.c Core/Src/bbx_sink.c Core/Src/sd_logger.c Core/Src/obp_archive.c Core/Src/fatfs_volume.c Core/Src/boat_log.c Core/Src/bridge_protocol.c $AUTOPILOT -lm -o "$BUILD_DIR/sd_backup"
"$BUILD_DIR/sd_backup"
$CC $FLAGS tests/test_fishing_journal.c Core/Src/fishing_journal.c Core/Src/sd_logger.c Core/Src/obp_archive.c Core/Src/fatfs_volume.c Core/Src/boat_log.c Core/Src/bridge_protocol.c $AUTOPILOT -lm -o "$BUILD_DIR/fishing_journal"
"$BUILD_DIR/fishing_journal"

sh tests/run_blackbox_tests.sh
