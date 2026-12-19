#!/bin/sh
# Stage 0 of the probe: record and role are free of <dw1000/dw1000.h>, so
# the format can be proved with no chip, no driver and no radio: just
# probe/src, the probe's POSIX OSAL, and tests/probe/format.c. So this is the
# one probe check the tree can actually *run*, the same reason
# tests-emulation.sh exists for the driver: build the three into a
# temporary directory and run it.
#
# probe/src also holds exchange.c, which is NOT free of <dw1000/dw1000.h>
# (it is chip mechanism, and drives the chip directly), so proving it
# compiles and links needs the driver core and an OSAL port alongside the
# probe OSAL, exactly like tests-emulation.sh needs them for the driver
# itself. Pulling those in here, from the manifest, with no Zephyr tree
# anywhere in sight, is what proves exchange.c's Zephyr coupling really
# is gone: if it still referenced a Zephyr header or type, this would not
# link. format.c itself calls nothing in exchange.c; linking it in is
# the check, the same way format.c already links port/emulation's clock
# in without calling it just to prove that builds too.
#
# EIGHT TESTS, each saying in its own header comment what it covers:
#   format    the lines, the arithmetic behind them and the settle rule,
#             no radio
#   exchange  the roles against port/emulation: that a responder run
#             nobody answers ends rather than hanging, and that its STATS
#             line says what the receiver heard and why none of it was
#             used; and the roles a node runs alone (tx, dsend, rx, rx
#             under the settle rule, temperature)
#   seq       the seq role's sender and receiver against
#             port/emulation, then probe/tools/seq-analyse.rb on the
#             two logs they wrote: every frame paired, and an advance of
#             0 for every condition, the emulation's clock having no
#             receiver-state effect
#   spitime   the spitime role against port/emulation, spitime calls
#             and spitime events: every operation's line, and the
#             octets each timed call puts on the bus, counted through
#             the port's two transfers wrapped by the linker, against
#             the line and the table; each sample net of the empty
#             median; the events' REARM line under the re-arm stamp
#   check     the check and rxclear roles against port/emulation: the
#             rxclear parts on a sender's air, its skips; the checks
#             passing, spi_tx with and without --air, each bus check
#             failing on reads the model's SPI fault hook damages (spi_rx
#             and spi_tx on reads damaged only while receiving or
#             transmitting), the irq check through the test's own
#             dw1000_irq_level()
#   options   the grammar: the library's table (probe/src/args.c) row
#             by row, then the Unix probe's argv (probe/app/unix/
#             options.c, free of bitters) on it: parse_args() on argv
#             arrays, the values it stores and the codes and messages
#             it refuses with
#   osal      the probe's POSIX OSAL alone: clock, latch, threads and
#             pinning. The clock is the driver port's dw1000_now(), so
#             port/emulation is linked in for it, and the test sees only
#             <dw1000/dw1000_time.h> of the driver. Built natively, and on a
#             FreeBSD host as a Linux binary too when /compat/linux has
#             a compiler, so that both of the file's spellings run;
#             without one the gate says the Linux variant was not run
#             rather than skip it quietly.
#             The real-time half wants root and is checked as root only.
#   console   the board's console line: the library's dw1000_emit()
#             over the Zephyr port's console.c, on the host, against
#             stand-in Zephyr headers and a printk() that, as the logger
#             does under CONFIG_LOG_PRINTK, drops a message past 2047
#             octets: lines of 0 to 5700 octets come out whole with
#             their trailer, a short one as one message; the CRC-32
#             against zlib's; a run's lines reassembled and verified,
#             and a changed octet, a cut line and a dropped line found
#
# REPRODUCIBLE FROM ITS LOG, a step of each role's test (exchange: twr
# init and resp, tx, dsend, rx, temperature; seq: both sides; spitime;
# check): the role run under a described run (<dw1000/probe/run.h>)
# whose values are not the defaults, its PARAMS line holding each value,
# its SETUP line the build identity, one END line, each ending with the
# run's id (tests/probe/repro.h). Those builds take the SETUP and PARAMS
# lines through the linker's --wrap=dw1000_emit; options checks the
# argv side: every option of a command line on the PARAMS line made
# from it.
#
# THE DIE READS, in the exchange, seq and check builds: the driver's
# dw1000_read_temp_vbat() taken through the linker's
# --wrap=dw1000_read_temp_vbat (tests/probe/dieread.h), every read that
# gave a value asked of the model whether its receiver was down, and for
# at least 1 ms. The seq build takes _dw1000_txrx_off() too, for how
# long the receiver listened before each frame.
#
# THE END ACCOUNT, in the exchange builds: every END line a role
# writes taken through the linker's --wrap=_dw1000_probe_end_emit, a
# responder's checked for its five outcomes adding up to polled=, an
# initiator's for its uncounted counts within uncounted=.
#
# The exchange test is built three times: plain, with
# DW1000_WITH_PROFILING, the configuration probe/app/unix/build.sh ships,
# and with DW1000_WITH_ACCUMULATOR, so that CIR mode compiles and runs:
# that build has the model's test hooks for its fill knob, and takes the
# CIR lines the roles write to dw1000_emit() through the linker's --wrap.
# The plain build checks CIR mode is refused without the accumulator,
# and takes the port's SPI writes and the role's sleeps through the
# linker's --wrap, for the step that checks the responder's receiver
# window before REPORT: the schedule the role sets, which no load moves.
# Every build here gets the gate's CFLAGS, the Linux variant of the osal
# test included, so WERROR=yes reaches all of them.
#
# The second is why exchange.c being linked in is no longer merely a
# link check. It sets the two POLL budgets to milliseconds in the
# parameters it passes, because a gate cannot prove a wait ends by
# waiting out a sixty-second one.
#
# Here: one summary line per test, and the test's own lines kept when
# something failed. Run by `make tests`.
#
# POSIX sh only.
set -e
top=`dirname "$0"`/..
cc=${CC:-cc}
cflags=${CFLAGS:--Wall -Wextra}

# exchange.c sets the radio SFD field, which exists only where the option
# is on, and the option is off when undefined, so the build states it.
sfdopt=-DDW1000_WITH_PROPRIETARY_SFD=1

# From dw1000.cmake, like everything else that needs to know the files;
# never hardcoded here, which is what tests/check-manifest.sh punishes.
m="sh $top/scripts/manifest.sh"
inc="-I$top/`$m probeincdir` -I$top/`$m incdir` -I$top/`$m inc emulation`"
src=
# `state` too: the SETUP line every role emits reads the chip back
# through it (dw1000.cmake says so beside DW1000_PROBE_SOURCES_EXCHANGE).
for f in `$m probesrc` `$m probeportsrc emulation` `$m sources` `$m state` `$m src emulation`; do
    src="$src $top/$f"
done
libs=`$m libs`

# DW1000_VERSION_FULL (used by exchange.c's STATS line) needs this the
# same way the driver's own version string does; empty is the right
# answer for a tree with no git part, same as everywhere else that asks.
gitver=`sh "$top/scripts/gitversion.sh"`

tmp=`mktemp -d`
trap 'rm -rf "$tmp"' EXIT INT TERM

# Not a glob over tests/probe, for the reason tests-emulation.sh gives:
# a build step that discovers its own inputs is what check-manifest.sh
# exists to punish.
status=0
for t in format options exchange exchange_profiling exchange_cir \
	 exchange_wake_always; do
    case $t in
    options)            file=options
			extra="-I$top/probe/app/unix
			       $top/probe/app/unix/options.c" ;;
    exchange)           file=exchange
			extra="-DDW1000_PROBE_TEST_SPI_LOG=1
			       -Wl,--wrap=_dw1000_spi_send
			       -Wl,--wrap=_dw1000_probe_events_sleep
			       -Wl,--wrap=dw1000_emit
			       -Wl,--wrap=dw1000_read_temp_vbat
			       -Wl,--wrap=dw1000_console
			       -Wl,--wrap=_dw1000_probe_end_emit" ;;
    exchange_profiling) file=exchange
			extra="-DDW1000_WITH_PROFILING=1
			       -Wl,--wrap=dw1000_emit
			       -Wl,--wrap=dw1000_read_temp_vbat
			       -Wl,--wrap=dw1000_console
			       -Wl,--wrap=_dw1000_probe_end_emit" ;;
    exchange_cir)       file=exchange
			extra="-DDW1000_WITH_ACCUMULATOR=1
			       -DDW1000_EMULATION_TEST_HOOKS=1
			       -Wl,--wrap=dw1000_emit
			       -Wl,--wrap=dw1000_read_temp_vbat
			       -Wl,--wrap=dw1000_console
			       -Wl,--wrap=_dw1000_probe_end_emit" ;;
    exchange_wake_always) file=exchange
			extra="-DDW1000_EMULATION_TEST_WAKE_ALWAYS=1
			       -Wl,--wrap=dw1000_emit
			       -Wl,--wrap=dw1000_read_temp_vbat
			       -Wl,--wrap=dw1000_console
			       -Wl,--wrap=_dw1000_probe_end_emit" ;;
    *)                  file=$t
			extra=         ;;
    esac

    echo "probe: building the $t test, port/emulation, exchange.c, $cc"

    if ! $cc $cflags $sfdopt $inc $extra -DDW1000_VERSION_GIT="\"$gitver\"" -pthread \
	    -o "$tmp/$t" \
	    "$top/tests/probe/$file.c" $src $libs \
	    > "$tmp/build.log" 2>&1; then
	sed 's/^/  /' "$tmp/build.log"
	echo "probe: the $t test does not build"
	status=1
	continue
    fi

    if "$tmp/$t" > "$tmp/run.log" 2>&1; then
	echo "probe: $t test passed"
    else
	sed 's/^/  /' "$tmp/run.log"
	echo "probe: $t test FAILED"
	status=1
    fi
done

# The seq test: the role's sender and receiver against port/emulation,
# which write their two logs into a directory of their own; then the
# analyser on those logs (tests/probe/seq-check.rb), where a Ruby is
# installed. Without one the gate says the analyser was not run rather
# than skip it quietly.
# Built with DW1000_WITH_TEST_FORCE, as probe/app/unix/build.sh ships
# it, for --force; the options test, built without, sees it refused.
echo "probe: building the seq test, port/emulation, seq.c, $cc"
mkdir "$tmp/seq.out"
if ! $cc $cflags $sfdopt $inc -DDW1000_VERSION_GIT="\"$gitver\"" -pthread \
	-DDW1000_WITH_TEST_FORCE=1 -Wl,--wrap=dw1000_emit \
	-Wl,--wrap=dw1000_read_temp_vbat -Wl,--wrap=_dw1000_txrx_off \
	-o "$tmp/seq" "$top/tests/probe/seq.c" $src $libs \
	> "$tmp/build.log" 2>&1; then
    sed 's/^/  /' "$tmp/build.log"
    echo "probe: the seq test does not build"
    status=1
elif ! "$tmp/seq" "$tmp/seq.out" > "$tmp/run.log" 2>&1; then
    sed 's/^/  /' "$tmp/run.log"
    echo "probe: seq test FAILED"
    status=1
elif ! command -v ruby > /dev/null 2>&1; then
    echo "probe: seq test passed; its analyser was not run: no ruby"
elif ruby "$top/tests/probe/seq-check.rb" "$tmp/seq.out" \
	> "$tmp/run.log" 2>&1; then
    echo "probe: seq test passed, and its analyser"
else
    sed 's/^/  /' "$tmp/run.log"
    echo "probe: seq test's analyser FAILED"
    status=1
fi

# The spitime test: the role against port/emulation, built with its hook
# and the port's two SPI transfers wrapped by the linker, so that the
# test counts every octet a timed call puts on the bus, against the
# driver's own count, DW1000_WITH_SPI_COUNT, which the role needs. Built
# as the Pi probe is (build.sh), with DW1000_WITH_PROFILING too; then
# again with the SPI profile, DW1000_WITH_PROFILING_SPI, under
# AddressSanitizer and UndefinedBehaviorSanitizer, where the compiler
# links them, and skipped, said so, where not.
counted="-DDW1000_WITH_SPI_COUNT=1 -DDW1000_WITH_PROFILING=1"
# A delayed send's lead of 60 ms, not 10: a loaded host stalls past 10 ms
# between a send's arm and its take-back, and the frame then goes on the
# air (outcome=aired), which the table step does not expect.
lead="-DDW1000_PROBE_SPITIME_LEAD_US=60000u"
sanitize="-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer"
if ! echo 'int main(void) { return 0; }' |
	$cc $sanitize -x c -o "$tmp/sancheck" - > /dev/null 2>&1; then
    sanitize=
fi
for spt in "counted $counted" \
	   "sanitized $counted -DDW1000_WITH_PROFILING_SPI=1 $sanitize"; do
    set -- $spt
    sptname=$1; shift
    if [ "$sptname" = sanitized ] && [ -z "$sanitize" ]; then
	echo "probe: spitime test (sanitized) skipped: $cc links no sanitizer"
	continue
    fi
    echo "probe: building the spitime test ($sptname), port/emulation, spitime.c, $cc"
    if ! $cc $cflags $sfdopt $inc $lead "$@" -DDW1000_VERSION_GIT="\"$gitver\"" -pthread \
	    -DDW1000_PROBE_SPITIME_TEST_HOOK=1 \
	    -Wl,--wrap=_dw1000_spi_send -Wl,--wrap=_dw1000_spi_recv \
	    -Wl,--wrap=dw1000_emit \
	    -o "$tmp/spitime" "$top/tests/probe/spitime.c" $src $libs \
	    > "$tmp/build.log" 2>&1; then
	sed 's/^/  /' "$tmp/build.log"
	echo "probe: the spitime test ($sptname) does not build"
	status=1
    elif "$tmp/spitime" > "$tmp/run.log" 2>&1; then
	echo "probe: spitime test ($sptname) passed"
    else
	sed 's/^/  /' "$tmp/run.log"
	echo "probe: spitime test ($sptname) FAILED"
	status=1
    fi
done

# The check test: the check and rxclear roles against port/emulation,
# built with the model's test hooks, whose SPI fault damages the reads,
# and the port's speed switch and SPI read wrapped by the linker, so
# that the test sees at which speed each DEV_ID read is made.
echo "probe: building the check test, port/emulation, check.c, $cc"
if ! $cc $cflags $sfdopt $inc -DDW1000_VERSION_GIT="\"$gitver\"" -pthread \
	-DDW1000_EMULATION_TEST_HOOKS=1 \
	-Wl,--wrap=_dw1000_spi_recv -Wl,--wrap=_dw1000_spi_low_speed \
	-Wl,--wrap=_dw1000_spi_high_speed -Wl,--wrap=dw1000_emit \
	-Wl,--wrap=dw1000_read_temp_vbat \
	-o "$tmp/check" "$top/tests/probe/check.c" $src $libs \
	> "$tmp/build.log" 2>&1; then
    sed 's/^/  /' "$tmp/build.log"
    echo "probe: the check test does not build"
    status=1
elif "$tmp/check" > "$tmp/run.log" 2>&1; then
    echo "probe: check test passed"
else
    sed 's/^/  /' "$tmp/run.log"
    echo "probe: check test FAILED"
    status=1
fi

# The OSAL test: the POSIX OSAL, and port/emulation for the dw1000_now()
# it defines. The test and the POSIX OSAL are compiled with the probe's
# include directory and the driver's alone, so <dw1000/dw1000_time.h> is
# all they can reach of the driver: a slip back to <dw1000/dw1000.h> or a
# port header does not build. The port is compiled apart, with its own.
osalsrc=`$m probeportsrc unix`
osalinc="-I$top/`$m probeincdir` -I$top/`$m incdir`"
emuinc="-I$top/`$m incdir` -I$top/`$m inc emulation`"
emusrc=`$m src emulation`
system=`uname -s`
echo "probe: building the osal test, the POSIX OSAL, $system, $cc"
: > "$tmp/build.log"
emuobj=
for f in $emusrc; do
    o="$tmp/`basename "$f" .c`.o"
    $cc $cflags $emuinc -c -o "$o" "$top/$f" >> "$tmp/build.log" 2>&1 ||
	emuobj=failed
    [ "$emuobj" = failed ] || emuobj="$emuobj $o"
done
if [ "$emuobj" = failed ] ||
   ! $cc $cflags $osalinc -pthread -o "$tmp/osal" \
	"$top/tests/probe/osal.c" "$top/$osalsrc" $emuobj $libs \
	>> "$tmp/build.log" 2>&1; then
    sed 's/^/  /' "$tmp/build.log"
    echo "probe: the osal test does not build"
    status=1
elif "$tmp/osal" > "$tmp/run.log" 2>&1; then
    echo "probe: osal test passed ($system)"
else
    sed 's/^/  /' "$tmp/run.log"
    echo "probe: osal test FAILED ($system)"
    status=1
fi

# Its Linux variant, from FreeBSD: the Linux compiler and the binary it
# makes both run under the Linux ABI, in a directory that shell makes
# (its /tmp may be the compat tree's own, not this one), so the sources
# go by absolute path. On Linux the native run above was the Linux one.
lxgcc=/compat/linux/usr/bin/gcc
if [ "$system" = FreeBSD ]; then
    if [ -x "$lxgcc" ]; then
	abstop=`cd "$top" && pwd`
	osalinc_abs="-I$abstop/`$m probeincdir` -I$abstop/`$m incdir`"
	emuinc_abs="-I$abstop/`$m incdir` -I$abstop/`$m inc emulation`"
	emusrc_abs=
	for f in $emusrc; do
	    emusrc_abs="$emusrc_abs $abstop/$f"
	done
	# shellcheck disable=SC2086 # the port's sources are a list
	if env -i PATH=/compat/linux/bin:/compat/linux/usr/bin \
	       /compat/linux/bin/sh -c '
		d=`mktemp -d` || exit 2
		cf=$1; oi=$2; ei=$3; libs=$4; t=$5; o=$6; shift 6
		objs=
		for s in "$@"; do
		    b="$d/`basename "$s" .c`.o"
		    gcc $cf $ei -c -o "$b" "$s" ||
			{ rm -rf "$d"; exit 1; }
		    objs="$objs $b"
		done
		gcc $cf $oi -pthread -o "$d/osal" "$t" "$o" \
		    $objs $libs && "$d/osal"
		rc=$?; rm -rf "$d"; exit $rc' \
	       sh "$cflags" "$osalinc_abs" "$emuinc_abs" "$libs" \
	       "$abstop/tests/probe/osal.c" "$abstop/$osalsrc" $emusrc_abs \
	       > "$tmp/run.log" 2>&1; then
	    echo "probe: osal test passed (Linux, $lxgcc)"
	else
	    sed 's/^/  /' "$tmp/run.log"
	    echo "probe: osal test FAILED (Linux, $lxgcc)"
	    status=1
	fi
    else
	echo "probe: the osal test's Linux variant was not run: no $lxgcc"
    fi
fi

# The console line on a board: the library's dw1000_emit() and the
# rest of the probe's core, over the Zephyr port's console.c, against the
# stand-in Zephyr headers under tests/probe/zephyr and the test's own
# printk(), the logger that drops a message past 2047 octets. Of the port
# it takes console.c alone, picked from the manifest's list: osal.c
# needs a kernel.
consrc=
for f in `$m probeportsrc zephyr`; do
    case $f in */console.c) consrc=$f ;; esac
done
coresrc=
for f in `$m probecore`; do
    coresrc="$coresrc $top/$f"
done
echo "probe: building the console test, the board's console line"
if [ -z "$consrc" ]; then
    echo "probe: the console test does not build: no console.c in the manifest"
    status=1
elif ! $cc $cflags -I"$top/tests/probe/zephyr" -I"$top/`$m probeincdir`" \
	-I"$top/`$m incdir`" -o "$tmp/console" \
	"$top/tests/probe/console.c" "$top/$consrc" $coresrc $libs \
	> "$tmp/build.log" 2>&1; then
    sed 's/^/  /' "$tmp/build.log"
    echo "probe: the console test does not build"
    status=1
elif "$tmp/console" > "$tmp/run.log" 2>&1; then
    echo "probe: console test passed"
else
    sed 's/^/  /' "$tmp/run.log"
    echo "probe: console test FAILED"
    status=1
fi

exit $status
