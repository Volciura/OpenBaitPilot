#!/bin/sh
set -eu
export UBSAN_OPTIONS=halt_on_error=1
cd "$(dirname "$0")/.."
. tools/blackbox/host_sources.sh
build=$(mktemp -d "${TMPDIR:-/tmp}/obp-bbx.XXXXXX")
trap 'rm -rf "$build"' EXIT HUP INT TERM
CC=${CC:-cc}
flags='-std=c11 -Wall -Wextra -Werror -fsanitize=undefined -ffp-contract=off -g -ICore/Inc'
$CC $flags tests/test_bbx_sink.c Core/Src/bbx_sink.c Core/Src/obp_archive.c Core/Src/fatfs_volume.c -o "$build/sink"
"$build/sink"
$CC $flags tests/test_bbx_state.c Core/Src/bbx_state.c $BBX_CONTROLLER -lm -o "$build/state"
"$build/state"
mkdir "$build/trips"
$CC $flags -DOBP_BBX_BUILD='"synthetic-host-test"' tests/test_blackbox.c $BBX_DEMO -lm -o "$build/demo"
"$build/demo" "$build/trips"
for level in 1 3; do
    mkdir "$build/level$level"
    $CC $flags -DOBP_BBX_LEVEL=$level tests/test_blackbox.c $BBX_DEMO -lm -o "$build/demo$level"
    "$build/demo$level" "$build/level$level"
done
$CC $flags tools/blackbox/replay.c $BBX_REPLAY -lm -o "$build/replay"
# Compare the exact same inputs with an intentionally altered CH2 calculation.
sed 's/s->motor_us=ch\[1\];/s->motor_us=ch[1]+1;/' Core/Src/actuators.c > "$build/changed.c"
other=""
for file in $BBX_REPLAY; do
    if [ "$file" != Core/Src/actuators.c ]; then other="$other $file"; fi
done
$CC $flags tools/blackbox/replay.c "$build/changed.c" $other -lm -o "$build/changed"
python3 tests/test_inspect_trip.py
python3 tests/check_blackbox_replay.py "$build"
