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
# THREE TESTS, each saying in its own header comment what it covers:
#   format    the lines, the arithmetic behind them and the settle rule,
#             no radio
#   exchange  the roles against port/emulation: that a responder run
#             nobody answers ends rather than hanging, and that its STATS
#             line says what the receiver heard and why none of it was
#             used; and the roles a node runs alone (tx, rx, rx under the
#             settle rule, temperature)
#   osal      the probe's POSIX OSAL alone: clock, latch, threads and
#             pinning. The clock is the driver port's dw1000_now(), so
#             port/emulation is linked in for it, and the test sees only
#             <dw1000/dw1000_time.h> of the driver. Built natively, and on a
#             FreeBSD host as a Linux binary too when /compat/linux has
#             a compiler, so that both of the file's spellings run;
#             without one the gate says the Linux variant was not run
#             rather than skip it quietly.
#             The real-time half wants root and is checked as root only.
#
# The exchange test is built twice: plain, and with DW1000_WITH_PROFILING,
# the configuration probe/app/unix/build.sh ships. Every build here gets the
# gate's CFLAGS, the Linux variant of the osal test included, so WERROR=yes
# reaches all of them.
#
# The second is why exchange.c being linked in is no longer merely a
# link check. It overrides the two POLL budgets, because a gate cannot
# prove a wait ends by waiting out a sixty-second one; the defaults are
# a property of the bench's harness and probe/src/exchange.c makes them
# overridable for exactly this.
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

# 0.4 s for the first POLL and 0.2 s for each one after it, against 60 s
# and 2 s in the field. Both responder steps of the exchange test spend
# their whole budget by construction (nothing ever answers), about a
# second and a half; the solo steps run on their own clocks, the rest of
# a run of about nine and a half seconds at idle priority. The test's
# own alarm(20) is the backstop.
budgets='-DPROBE_EXCHANGE_FIRST_POLL_TIMEOUT_US=400000
	 -DPROBE_EXCHANGE_POLL_TIMEOUT_US=200000'

# Not a glob over tests/probe, for the reason tests-emulation.sh gives:
# a build step that discovers its own inputs is what check-manifest.sh
# exists to punish.
status=0
for t in format exchange exchange_profiling; do
    case $t in
    exchange)           file=exchange
			extra=$budgets ;;
    exchange_profiling) file=exchange
			extra="$budgets -DDW1000_WITH_PROFILING=1" ;;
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

exit $status
