#!/bin/sh
# Build the host executables in a private directory. Never link HAL or open a device.
set -eu
output=
case ${1:-} in
    demo) [ "$#" -eq 2 ] || { echo "Usage: $0 demo NEW_DIRECTORY" >&2; exit 2; }
          mkdir "$2"
          output=$(cd "$2" && pwd)
          ;;
    replay) shift ;;
    *) echo "Usage: $0 demo NEW_DIRECTORY | replay FILE.BBX [--csv NEW_FILE]" >&2; exit 2 ;;
esac
root=$(cd "$(dirname "$0")/../.." && pwd)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/obp-replay.XXXXXX")
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
(
    cd "$root"
    . tools/blackbox/host_sources.sh
    cc_host=${CC:-cc}
    flags='-std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc -ffp-contract=off'
    "$cc_host" $flags tools/blackbox/replay.c $BBX_REPLAY -lm -o "$tmp/replay"
    if [ -n "${output:-}" ]; then
        "$cc_host" $flags -DOBP_BBX_BUILD='"synthetic-host-test"' tests/test_blackbox.c $BBX_DEMO -lm -o "$tmp/demo"
    fi
)
if [ -n "${output:-}" ]; then
    "$tmp/demo" "$output"
    for file in "$output"/*.BBX; do
        printf '%s ' "$(basename "$file")"
        "$tmp/replay" "$file"
    done
    python3 "$root/tools/blackbox/inspect_trip.py" "$output/00000002.BBX" --out "$output/delivery" > "$tmp/report"
    "$tmp/replay" "$output/00000002.BBX" --csv "$output/delivery/replay.csv"
    python3 "$root/tools/blackbox/view_trip.py" "$output/delivery"
    printf 'Synthetic delivery and replay in %s/delivery\n' "$output"
else
    "$tmp/replay" "$@"
fi
