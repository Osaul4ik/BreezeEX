#!/bin/sh
# Host tests for the controller logic: no PS5 SDK needed, only gcc.
#   sh tests/run_tests.sh [name filter]
# Extra compiler flags (e.g. -DFC_PLATEAU_STABLE_TICKS=0) go in CFLAGS_EXTRA.
set -e
cd "$(dirname "$0")/.."
B=build/tests
mkdir -p "$B"
CC=${CC:-gcc}
CF="-std=gnu11 -O1 -g -Wall -Wextra -Isource -Itests $CFLAGS_EXTRA"

# control.c calls sleep/usleep: on the host they advance the model's clock.
$CC $CF -Dsleep=sim_sleep -Dusleep=sim_usleep -c source/control.c -o $B/control.o
$CC $CF -c source/ctl_core.c -o $B/ctl_core.o
$CC $CF -c source/curve.c -o $B/curve.o
$CC $CF -c tests/sim.c -o $B/sim.o
$CC $CF -c tests/test_control.c -o $B/test_control.o
$CC $B/control.o $B/ctl_core.o $B/curve.o $B/sim.o $B/test_control.o -lm -o $B/test_control
"$B/test_control" "$@"

# The panel's settings end to end: config file, state JSON, form, logger.
# FC_DATA_DIR points the config at a scratch directory; SO_NOSIGPIPE is BSD
# only and is stubbed in the test.
SCRATCH=${TMPDIR:-/tmp}/breeze-test-data
rm -rf "$SCRATCH"
$CC $CF -DFC_DATA_DIR="\"$SCRATCH\"" -Wno-unused-function -c tests/test_settings.c -o $B/test_settings.o
for f in app config preset curve history; do
    $CC $CF -DFC_DATA_DIR="\"$SCRATCH\"" -c source/$f.c -o $B/s_$f.o
done
$CC $B/test_settings.o $B/s_app.o $B/s_config.o $B/s_preset.o $B/s_curve.o -lm -lpthread -o $B/test_settings
"$B/test_settings"