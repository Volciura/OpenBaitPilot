#!/bin/sh
set -eu
export UBSAN_OPTIONS=halt_on_error=1
cd "$(dirname "$0")/.."
BUILD_DIR=$(mktemp -d /tmp/openbait-tests.XXXXXX)
trap 'rm -rf "$BUILD_DIR"' EXIT HUP INT TERM
CC=${CC:-cc}
FLAGS='-std=c11 -Wall -Wextra -Werror -fsanitize=undefined -g -ICore/Inc'
$CC $FLAGS tests/test_gps_power.c Core/Src/gps.c Core/Src/power_monitor.c -lm -o "$BUILD_DIR/gps"
$CC $FLAGS tests/test_rc_sens.c Core/Src/rc_mapping.c Core/Src/ibus_sens.c -o "$BUILD_DIR/rc"
$CC $FLAGS tests/test_actuators.c Core/Src/actuators.c Core/Src/rc_mapping.c -o "$BUILD_DIR/actuators"
$CC $FLAGS tests/test_autopilot.c Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c -lm -o "$BUILD_DIR/autopilot"
$CC $FLAGS tests/test_failsafe.c Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c Core/Src/rc_mapping.c -lm -o "$BUILD_DIR/failsafe"
$CC $FLAGS -Itests/stubs tests/test_ibus_failsafe.c Core/Src/ibus.c Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c Core/Src/rc_mapping.c -lm -o "$BUILD_DIR/ibus_failsafe"
$CC $FLAGS tests/test_flash_journal.c Core/Src/flash_journal.c Core/Src/orientation_emulator.c Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c -lm -o "$BUILD_DIR/flash"
$CC $FLAGS tests/test_bridge_protocol.c Core/Src/bridge_protocol.c Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c -lm -o "$BUILD_DIR/bridge"
"$BUILD_DIR/gps"
"$BUILD_DIR/rc"
"$BUILD_DIR/actuators"
"$BUILD_DIR/autopilot"
"$BUILD_DIR/failsafe"
"$BUILD_DIR/ibus_failsafe"
"$BUILD_DIR/flash"
"$BUILD_DIR/bridge"

$CC $FLAGS tests/test_mavlink_tunnel.c -o "$BUILD_DIR/tunnel"
"$BUILD_DIR/tunnel"

$CC $FLAGS tests/test_safety.c Core/Src/loop_guard.c Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c -lm -o "$BUILD_DIR/safety"
"$BUILD_DIR/safety"
$CC $FLAGS tests/test_bno086.c Core/Src/bno086_protocol.c Core/Src/navigation.c Core/Src/ap_settings.c -lm -o "$BUILD_DIR/bno086"
"$BUILD_DIR/bno086"
$CC -Itests/bno_stubs $FLAGS -DOBP_USE_BNO086=1 tests/test_bno086_transport.c Core/Src/bno086.c Core/Src/bno086_protocol.c Core/Src/navigation.c Core/Src/ap_settings.c -lm -o "$BUILD_DIR/bno086_transport"
"$BUILD_DIR/bno086_transport"
$CC $FLAGS tests/test_audit_core.c Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c -lm -o "$BUILD_DIR/audit_core"
"$BUILD_DIR/audit_core"
$CC $FLAGS tests/test_bench_simulator.c Core/Src/bench_simulator.c Core/Src/autopilot_state.c Core/Src/orientation_emulator.c Core/Src/rc_mapping.c Core/Src/autopilot.c Core/Src/power_safety.c Core/Src/ap_settings.c Core/Src/ap_storage.c Core/Src/waypoints.c Core/Src/navigation.c Core/Src/smart_course_hold.c Core/Src/mission.c Core/Src/scan_planner.c Core/Src/actuators.c -lm -o "$BUILD_DIR/bench_simulator"
"$BUILD_DIR/bench_simulator"
$CC $FLAGS tests/test_navigation_epochs.c Core/Src/gps.c Core/Src/navigation.c Core/Src/mission.c Core/Src/waypoints.c Core/Src/smart_course_hold.c Core/Src/ap_settings.c -lm -o "$BUILD_DIR/navigation_epochs"
"$BUILD_DIR/navigation_epochs"
