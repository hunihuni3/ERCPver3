#!/bin/sh
# Builds and runs the PC tests of the firmware logic (Linux / WSL, gcc).
# From Windows use:  .\tools\test.ps1
# The firmware sources are compiled unchanged; only the board layer is replaced by a
# simulated machine (tests/host/sim.c).
set -u
cd "$(dirname "$0")/../.." || exit 2
ROOT=$(pwd)
# Build outside the Windows file system when possible: much faster under WSL.
OUT=${TEST_OUT:-/tmp/pinta_host_tests}
mkdir -p "$OUT" || exit 2
CC=${CC:-gcc}
command -v "$CC" >/dev/null 2>&1 || { echo "C compiler '$CC' not found. In WSL run: sudo apt install -y gcc"; exit 2; }

INC="-I$ROOT/tests/host -I$ROOT/common/proto -I$ROOT/common/tmc -I$ROOT/slave/cfg -I$ROOT/slave/motion -I$ROOT/slave/drv -I$ROOT/master/drv"
CFLAGS="-std=gnu11 -O1 -g -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wfloat-conversion -ffp-contract=off -DHOST_TEST $INC"
MOTION="slave/motion/motion_core.c slave/motion/manual.c slave/motion/home_m12.c slave/motion/home_m3.c slave/motion/feeder.c slave/motion/linkmon.c slave/motion/supervisor.c slave/drv/step_engine.c common/proto/proto.c common/proto/crc16.c"
SIM="tests/host/sim.c tests/host/axis_config_test.c"
failed=0

run() {
    name=$1; shift
    echo
    echo "---- $name ----"
    if ! $CC $CFLAGS -o "$OUT/$name" "$@" -lm; then
        echo "BUILD FAILED: $name"
        failed=$((failed + 1))
        return
    fi
    "$OUT/$name" || failed=$((failed + 1))
}

run test_proto tests/host/test_proto.c common/proto/proto.c common/proto/crc16.c
[ -f tests/host/test_step.c ]    && run test_step tests/host/test_step.c $SIM $MOTION
[ -f tests/host/test_system.c ]  && run test_system tests/host/test_system.c $SIM $MOTION
[ -f tests/host/test_tmc_phy.c ] && run test_tmc_phy tests/host/test_tmc_phy.c slave/drv/tmc_phy.c common/tmc/tmc_uart.c
[ -f tests/host/test_quad.c ]    && run test_quad tests/host/test_quad.c master/drv/quad_soft.c

echo
if [ "$failed" -eq 0 ]; then echo "ALL HOST TESTS PASSED"; else echo "HOST TESTS FAILED: $failed"; fi
exit "$failed"
