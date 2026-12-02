#!/bin/sh
# spi-trace.sh: the SPI writes of the emulation tests' sim nodes, for
# checking that a driver refactor does the same thing to the chip.
# usage: sh tests/spi-trace.sh OUT
#
# Runs tests/tests-emulation.sh with DW1000_EMULATION_SPI_TRACE and
# writes to OUT, test by test in name order, every "spi W rt=sim" line:
# all the driver writes to a node on the virtual runtime, which runs on
# its own clock and gives the same bytes on every run. The lines of live
# nodes (rt=live) carry the host clock and are left out. Two trees whose
# OUT files are identical write the same bytes in the same order:
#
#   sh tests/spi-trace.sh before.trace       (in the tree before)
#   sh tests/spi-trace.sh after.trace        (in the tree after)
#   cmp before.trace after.trace
#
# Exits 1 if a test fails (its output is printed), 2 on a usage error.
# Not run by `make tests`. POSIX sh only.
set -eu

if [ "$#" -ne 1 ]; then
    printf 'usage: sh tests/spi-trace.sh OUT\n' >&2
    exit 2
fi
out=$1
top=$(dirname -- "$0")/..

logs=$(mktemp -d)
trap 'rm -rf -- "$logs"' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if ! CFLAGS="${CFLAGS:--Wall -Wextra} -DDW1000_EMULATION_SPI_TRACE=1" \
     EMULATION_LOGS=$logs sh "$top/tests/tests-emulation.sh" \
     > "$logs/suite.out" 2>&1; then
    cat -- "$logs/suite.out" >&2
    exit 1
fi

: > "$out"
for log in "$logs"/*.log; do
    [ -e "$log" ] || continue
    t=$(basename -- "$log" .log)
    # A test with no sim node adds nothing (the pipeline's status is
    # sed's, so grep finding no line is not an error).
    grep -e 'spi W rt=sim' -- "$log" | sed "s/^/$t: /" >> "$out"
done

if [ ! -s "$out" ]; then
    printf 'spi-trace.sh: no sim SPI write traced\n' >&2
    exit 1
fi
