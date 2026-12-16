#!/bin/sh
# port/emulation is the one port that needs nothing installed: no
# vendor tree, no chip, and (since each test under tests/emulation
# carries its medium, tests/emulation/fixture.c or its own) no server
# either. So it is the one port this tree can actually *run* the driver
# against, rather than merely compile, and that is what this does: build
# the core, the port, the fixture and each test into a temporary
# directory, and run it.
#
# Five tests, each saying in its own header comment what it covers:
#   smoke   a frame out and a frame back, the four callbacks, a bad FCS,
#           the teardown of a connection (its descriptor, the model
#           destroyed before the connection is closed), and in its
#           second build the accumulator and the forced blocks; its
#           air steps run in a sim,
#           the virtual runtime of sim/src/rt_virtual.c, which every
#           build here compiles with the rest of `simsrc`
#   timing  the parts that need a clock (SYS_TIME, delayed send and
#           receive, the lead measurement and its statistics, the
#           too-late counters, RXRFTO and RXPTO) and the create/destroy
#           cycle; its steps run in a sim, but for two on a live node,
#           which need chip time inside one driver call (the lead
#           measurement, the late send with no retry), and five on the
#           wire
#   spi_profile
#           DW1000_WITH_PROFILING_SPI: the path each SPI transfer counts
#           in, a send, a frame, a send from rx_ok, and the line
#   dblbuff the double receive buffer: the swinging set, HRBPT, overrun,
#           the chip's own flags when the two pointers are aligned, and
#           the frame whose LDE run a TRXOFF cut, reported through
#           rx_error with no payload and no toggle, and the cut that
#           falls after the model's thread has found the run due; its
#           steps run in a sim, but for the two that hold a live node's
#           deadline thread, which run on the wire
#   refusal a send refused for its arguments makes no SPI transfer and
#           leaves dw1000_t as it was, from IDLE, RX, RX_W4R and rx_ok;
#           under rx_keep_on outside a pass it touches no transmit
#           register and leaves the receiver up; built with
#           DW1000_WITH_SPI_COUNT, in a sim
#   explore the driver against the model over every sequence of host
#           calls and medium inputs to a bound, each input also landed
#           in every SPI gap of a call, invariants checked after each
#           (tests/emulation/explore.c says how, and how to replay);
#           here the gate's slice, EXPLORE_DEPTH 4 and one landing in
#           32, `make explore-deep` the deeper walk; the nodes'
#           configurations (double-noauto-keep-event-*) walked twice,
#           plain and with each pass inside the host's interrupt mask,
#           as the nodes run it (EXPLORE_MASKED)
#
# smoke is built twice: the second build turns on the driver's
# accumulator read, the forced blocks and the model's test hooks, whose
# fill knob gives the accumulator a content, and runs four more steps.
# smoke is built a third time as smoke_asan with -fsanitize=address
# and undefined: the destroy-before-close step fails there, and only
# there, when the reader calls into the freed model; undefined behaviour
# (a shift into the sign bit in the register macros) stops it.
# smoke is built a fourth time as smoke_tsan with -fsanitize=thread: a
# data race between the model's threads, or between them and the node,
# fails it, any ThreadSanitizer report counting even when the steps pass.
# The plain smoke build wraps rsvc_open() and free() to count contexts.
#
# dblbuff is built twice. Errata 1.4 RX-1 needs a TX write past index 127,
# which the 127 byte standard frame cannot reach, so the second build
# turns proprietary long frames on and the file compiles one extra step.
# timing is built a third time with DW1000_WITH_PROFILING and
# DW1000_WITH_PROFILING_TXSTRT, whose latency
# histogram its too-late and lead steps then check as well. Only that
# build covers the "tx latency line" and "tx latency saturates" steps
# and the latency agreement checks inside the too-late and lead steps;
# every other step it runs again as the plain build ran it, so the
# build stays for those and is not a spare. The same build turns on
# DW1000_WITH_TEMP_COMPENSATION, which adds functions and changes no
# other code, for the one step that checks the pulse generator
# calibration puts its registers back. A fourth is built with
# DW1000_HOST_CLOCK=0, so the driver runs as on a port without a
# host clock: the dropped-send check then dates on the chip's clock.
#
# refusal is built twice: the second build, double buffered with
# proprietary long frames, reaches Errata 1.4 RX-1's buffer held refusal
# from inside rx_ok.
#
# Then one measure, not a run: the stack of the SPI line's functions.
#
# Here: one summary line per test, and the test's own lines kept when
# something failed; with EMULATION_LOGS naming a directory, every test's
# own lines are kept there too, as TEST.log (tests/spi-trace.sh reads
# them). Run by `make tests`.
#
# POSIX sh only.
set -e
top=`dirname "$0"`/..
cc=${CC:-cc}
cflags=${CFLAGS:--Wall -Wextra}

# The tests set the radio's SFD field (struct dw1000_radio.proprietary.sfd),
# which exists only where the option is on, and the option is off when
# undefined, so every build here states it.
sfdopt=-DDW1000_WITH_PROPRIETARY_SFD=1

# From dw1000.cmake, like everything else that needs to know the files.
m="sh $top/scripts/manifest.sh"
oinc=$top/`$m inc emulation`
# The air medium, test-only, includes the model's private headers from
# the port's src.
inc="-I$top/`$m incdir` -I$oinc -I$top/`$m siminc` -I`dirname "$oinc"`/src"
src=
# `lead` is optional and absent from `sources`; the timing test runs it.
for f in `$m sources` `$m lead` `$m src emulation` `$m simsrc`; do
    src="$src $top/$f"
done
libs=`$m libs`

# The one thing no file in the tree holds; the Makefile passes it the
# same way, and the version header defaults it to "" for everyone who
# does not.
gitver=`sh "$top/scripts/gitversion.sh"`

tmp=`mktemp -d`
trap 'rm -rf "$tmp"' EXIT INT TERM

# Not a glob over tests/emulation: tests/check-manifest.sh exists to
# punish a build step that discovers its own inputs, and a test added
# here should be added here deliberately.
tests="smoke smoke_accumulator smoke_asan smoke_tsan timing timing_dblbuff
       timing_profiling timing_chipclock dblbuff dblbuff_longframe
       spi_profile refusal refusal_longframe explore"
# EMULATION_TESTS names a subset (`make explore-deep`: explore alone)
tests=${EMULATION_TESTS:-$tests}
# The explorer's masked walks: set and empty, none
EXPLORE_MASKED=${EXPLORE_MASKED-double-noauto-keep-event-}
export EXPLORE_MASKED

status=0
for t in $tests; do
    echo "emulation: building the $t test, port/emulation, $cc"

    # One file, two builds: see the note at the top.
    case $t in
    # smoke.c counts the contexts rsvc_open() returns against the free()
    # calls through the link's --wrap of both, in this build only
    smoke)	       file=smoke
		       extra="-DSMOKE_COUNT_CONTEXTS=1
			      -Wl,--wrap=rsvc_open -Wl,--wrap=free" ;;
    smoke_accumulator) file=smoke
		       extra="-DDW1000_WITH_ACCUMULATOR=1 -DDW1000_WITH_TEST_FORCE=1
			      -DDW1000_EMULATION_TEST_HOOKS=1" ;;
    dblbuff_longframe) file=dblbuff
		       extra="-DDW1000_WITH_PROPRIETARY_LONG_FRAME=1 -DDW1000_WITH_SPI_COUNT=1" ;;
    refusal_longframe) file=refusal
		       extra="-DREFUSAL_LONGFRAME=1
			      -DDW1000_WITH_PROPRIETARY_LONG_FRAME=1" ;;
    timing_dblbuff)    file=timing
		       extra=-DTIMING_DBLBUFF=1 ;;
    timing_profiling)  file=timing
		       extra="-DDW1000_WITH_PROFILING=1
			      -DDW1000_WITH_PROFILING_TXSTRT=1
			      -DDW1000_WITH_TEMP_COMPENSATION=1" ;;
    timing_chipclock)  file=timing
		       extra=-DDW1000_HOST_CLOCK=0 ;;
    smoke_asan)	       file=smoke
		       extra="-fsanitize=address,undefined -fno-sanitize-recover=undefined -g" ;;
    smoke_tsan)	       file=smoke
		       extra="-fsanitize=thread -g" ;;
    *)		       file=$t
		       extra= ;;
    esac
    # timing.c defines __wrap_dw1000_now() to freeze the host clock and
    # calls __real_dw1000_now(), which only the --wrap flag resolves; it
    # also calls dw1000_emulation_gap_hook() and the deadline thread's
    # action counts, which the test hooks compile in, and records a
    # send's transfers through the link's --wrap of the port's two
    # transfer functions
    case $file in
    timing) extra="$extra -Wl,--wrap=dw1000_now -DDW1000_EMULATION_TEST_HOOKS=1
		   -Wl,--wrap=_dw1000_spi_send -Wl,--wrap=_dw1000_spi_recv" ;;
    # dblbuff.c holds the model's thread between taking a deadline and
    # running it (dw1000_emulation_timer_hold()), which only this flag
    # compiles in
    dblbuff) extra="$extra -DDW1000_EMULATION_TEST_HOOKS=1" ;;
    # spi_profile.c counts every SPI transfer through the link's --wrap
    # of the port's two transfer functions, against what the driver
    # booked; it is built with the option alone
    # refusal.c reads the driver's own SPI counts around each refused
    # send, and sees the transmit side through the link's --wrap of the
    # port's two transfer functions
    refusal) extra="$extra -DDW1000_WITH_SPI_COUNT=1
		    -Wl,--wrap=_dw1000_spi_send
		    -Wl,--wrap=_dw1000_spi_recv" ;;
    # explore.c is two files, its engine apart; it lands inputs through
    # the gap and read hooks, jumps the sim's clock (test hooks), runs
    # dw1000_now() on the sim's clock and watches every SPI transfer
    explore) extra="$extra $top/tests/emulation/explore_engine.c
		    -DDW1000_EMULATION_TEST_HOOKS=1 -Wl,--wrap=dw1000_now
		    -Wl,--wrap=_dw1000_spi_send -Wl,--wrap=_dw1000_spi_recv" ;;
    spi_profile) extra="$extra -DDW1000_WITH_PROFILING_SPI=1
			-Wl,--wrap=_dw1000_spi_send
			-Wl,--wrap=_dw1000_spi_recv" ;;
    esac

    if ! $cc $cflags $sfdopt $extra $inc -DDW1000_VERSION_GIT="\"$gitver\"" \
	    -pthread -o "$tmp/$t" "$top/tests/emulation/$file.c" \
	    "$top/tests/emulation/fixture.c" $src \
	    $libs > "$tmp/build.log" 2>&1; then
	sed 's/^/  /' "$tmp/build.log"
	echo "emulation: the $t test does not build"
	status=1
	continue
    fi

    # ThreadSanitizer's exit status is a setting (TSAN_OPTIONS exitcode),
    # its report is not
    if "$tmp/$t" > "$tmp/run.log" 2>&1 &&
       ! grep -q 'WARNING: ThreadSanitizer' "$tmp/run.log"; then
	echo "emulation: $t test passed"
    else
	sed 's/^/  /' "$tmp/run.log"
	echo "emulation: $t test FAILED"
	status=1
    fi
    if [ -n "${EMULATION_LOGS:-}" ]; then
	cp "$tmp/run.log" "$EMULATION_LOGS/$t.log"
    fi
done

# dw1000_spi_profile_format() is called from small stacks (a 2 KiB
# Zephyr shell thread), so its own frames, the line's three functions
# but not the libc vsnprintf() under them, are held under 512 bytes at
# -Os. A local line buffer, one per path, is what this catches: two
# 512 byte ones made the chain 1168 bytes on amd64.
echo "emulation: measuring the SPI line's stack, $cc"
core=
for f in `$m sources`; do
    case $f in */src/dw1000.c) core=$top/$f ;; esac
done
if [ -z "$core" ]; then
    echo "emulation: the manifest names no src/dw1000.c"
    status=1
elif ! $cc -Os -fstack-usage $sfdopt -DDW1000_WITH_PROFILING_SPI=1 $inc \
	-c "$core" -o "$tmp/stack.o" > "$tmp/build.log" 2>&1 ||
     [ ! -f "$tmp/stack.su" ]; then
    sed 's/^/  /' "$tmp/build.log"
    echo "emulation: the stack measure does not build (-fstack-usage)"
    status=1
else
    used=`awk -F'\t' '
	$1 ~ /:(dw1000_spi_profile_format|_dw1000_spi_profile_path|_dw1000_spi_profile_put)$/ {
	    s += $2; n++
	}
	END { print n + 0, s + 0 }' "$tmp/stack.su"`
    set -- $used
    if [ "$1" -eq 3 ] && [ "$2" -le 512 ]; then
	echo "emulation: spi line stack test passed ($2 bytes)"
    else
	echo "emulation: spi line stack test FAILED" \
	     "($1 of 3 functions, $2 bytes, limit 512)"
	status=1
    fi
fi

exit $status
