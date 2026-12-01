#!/bin/sh
# The sniffer's host tests: the parts of sniffer/app/unix that can be run
# with no chip, no radio and no Raspberry Pi.
#
# Most of that application cannot be built here at all. eth.c wants
# Linux's AF_PACKET and its struct ifreq, uwb_dw1000.c and main.c want
# bitters and the Linux GPIO and SPI character devices, and cmdline.c
# wants libpopt: a sniffer is a Linux program for a Pi, and this script
# is run wherever the tree is. So eight of its eleven translation units
# are built here (capture.c, wire.c, pcapng.c, dissect.c, forward.c,
# log.c and eth_addr.c need none of that; cmdline.c needs only libpopt),
# and the reference dissector beside them, by eleven tests:
#
#   capture   the frame ring on one thread: the read-out seam,
#             oldest-first delivery, the overrun accounting, truncation,
#             the high-water mark, the wait and the finish, wire.c's
#             header byte by byte at its documented offsets, and the
#             flattening of a captured frame for a dissector
#   ring      the frame ring across two threads, as the reader and the
#             forwarder run it: a slow consumer overruns with every frame
#             it gets whole and its ring loss stamped, a fast one loses
#             nothing. Run under ThreadSanitizer when CFLAGS asks for it
#   pcapng    the pcapng writer: the three block types, their lengths and
#             their padding, each block reaching a pipe as it is written,
#             and a file handed to tcpdump(1) at the end
#   dissect   the dissector registry and the shared-object loader: what
#             registration refuses, which dissector the filter names and
#             which describes, how a loaded dissector shadows a
#             compiled-in one and defers to it, and what the loader
#             makes of a bare name, a missing file and a non-dissector
#   forward   forward.c's forwarding policy, against fake sinks that record
#             their calls: that a frame the selected filter refuses reaches no
#             sink, that with no dissector every sink is called in order,
#             that a dissector's line reaches the sinks only when one is
#             wanted, and that a failing sink is closed once and
#             not written again while the others go on; and forward_run(),
#             the forwarding thread's loop: drained after the finish,
#             ended by --count and by no output left
#   ieee802154  the reference dissector's header parse, on hand-built
#             frames: that the 2003 and 2006 frame versions are described
#             and accepted and any other version is neither
#   log       log.c, the logger thread, with stderr a pipe this test fills
#             and reads when it chooses: that log_line() never waits on a
#             blocked stderr, that a full ring drops lines and counts
#             them, that the queued lines reach stderr in order with the
#             dropped-lines notice after them, and that log_stop() gives
#             up on a blocked stderr at its timeout. Run under
#             ThreadSanitizer when CFLAGS asks for it
#   drain     drain.h, loop()'s one wake-up of the chip's events, run
#             against a stub uwb_wait_events() and uwb_process_events():
#             that a poll(2) timeout drains what an edge left pending
#   cmdline   cmdline.c's real cmdline_parse(), built with the driver's
#             dw1000_validate.c against libpopt: that an option popt does
#             not know, a value it cannot read and an option missing its
#             value each end the run naming the offender, rather than
#             leaving the defaults in force, and that --dissect-filter
#             takes exactly one non-empty name. Not run, and said so, where
#             libpopt is not installed
#
#   eth_addr  eth_parse_addr(): six two-digit hex fields and nothing else
#
#   badcrc    the ring against the emulated chip: the driver, port/emulation
#             and a medium thread that delivers a good frame and one whose
#             FCS is damaged; that the driver's rx_ok and rx_bad_frame
#             callbacks put both into the ring in order, the bad one
#             flagged with its bytes as sent, and that the two are counted
#             apart. Built like the emulation tests, from the manifest
#
# and then two checks on sniffer/wireshark/uwbs.lua, which is not C and
# not compiled: tests/check-wireshark.sh compares its offsets against
# wire.h needing nothing installed, and tests/check-lua.sh runs it
# against a header wire.c encoded, where a Lua interpreter can be found.
#
# That split is the point of capture.c reaching the chip through
# capture_ops rather than calling uwb_read_frame_data() directly: the
# sniffer's only real logic would be unreachable from any test, and
# nothing would pin it. Same reason tests/tests-probe.sh exists for the
# probe and tests/tests-emulation.sh for the driver. dissect.c is in the
# portable set for the same reason and one more: the interface it
# implements is what other people's code compiles against, so its
# refusals are worth checking somewhere other than on a Pi with
# somebody's plugin.
#
# The dissect test needs five shared objects to try loading. They are
# built here into the temporary directory, and if this host cannot build
# a shared object at all the test is still run, without them: it skips
# its loader cases and says so, rather than failing for something
# that is not the sniffer's fault.
#
# The driver include path and the emulation OSAL come from the manifest,
# like everything else that needs to know where things are. The
# sniffer's own files are named here, because the sniffer is an
# application and appears nowhere in dw1000.cmake: there is no manifest
# to ask.
#
# Here: one summary line per test, and the test's own lines kept when
# something failed. Run by `make tests`.
#
# POSIX sh only.
set -e
top=`dirname "$0"`/..
cc=${CC:-cc}
cflags=${CFLAGS:--Wall -Wextra}

m="sh $top/scripts/manifest.sh"
inc="-I$top/`$m incdir` -I$top/`$m inc emulation` -I$top/sniffer/app/unix"

app="$top/sniffer/app/unix"

# The driver and the emulation model, for the badcrc test alone, listed as
# tests-emulation.sh lists them.
sfdopt=-DDW1000_WITH_PROPRIETARY_SFD=1
drv=
for f in `$m sources` `$m lead` `$m src emulation`; do
    drv="$drv $top/$f"
done
drvlibs=`$m libs`
gitver=`sh "$top/scripts/gitversion.sh"`

tmp=`mktemp -d`
trap 'rm -rf "$tmp"' EXIT INT TERM

# The pcapng test writes real files and hands one to tcpdump(1), so it
# needs somewhere to put them. Pointing TMPDIR at the directory the trap
# above already removes means `make tests` leaves nothing behind, which
# a fixed name under /tmp would not: the test names its files itself and
# keeps them deliberately, so that the one it feeds to tcpdump is the
# one it wrote.
TMPDIR="$tmp"
export TMPDIR

# Not a glob over tests/sniffer, for the reason tests-emulation.sh gives:
# a build step that discovers its own inputs is what check-manifest.sh
# exists to punish.
# The dissect test's fixtures. -fvisibility=hidden on the first, to prove
# that DISSECT_EXPORT really is what keeps the entry point visible; the
# second deliberately exports no entry point at all, the third returns a
# dissector of abi 2, the fourth exports only uwb_dissector_v1, and the
# fifth defers to the compiled-in dissector it shadows.
fixtures=
if $cc -shared -fPIC -fvisibility=hidden $inc \
	-o "$tmp/dissect_plugin_ok.so" \
	"$top/tests/sniffer/dissect_plugin_ok.c" > "$tmp/fx.log" 2>&1 &&
   $cc -shared -fPIC $inc \
	-o "$tmp/dissect_plugin_nosym.so" \
	"$top/tests/sniffer/dissect_plugin_nosym.c" >> "$tmp/fx.log" 2>&1 &&
   $cc -shared -fPIC $inc \
	-o "$tmp/dissect_plugin_abi2.so" \
	"$top/tests/sniffer/dissect_plugin_abi2.c" >> "$tmp/fx.log" 2>&1 &&
   $cc -shared -fPIC $inc \
	-o "$tmp/dissect_plugin_defer.so" \
	"$top/tests/sniffer/dissect_plugin_defer.c" >> "$tmp/fx.log" 2>&1 &&
   $cc -shared -fPIC $inc \
	-o "$tmp/dissect_plugin_v1sym.so" \
	"$top/tests/sniffer/dissect_plugin_v1sym.c" >> "$tmp/fx.log" 2>&1
then
    fixtures=$tmp
else
    echo "sniffer: cannot build a shared object here; the dissect test"
    echo "sniffer: will skip its loader cases (see below)"
    sed 's/^/  /' "$tmp/fx.log"
fi

# libpopt, where this host has it: tried bare, then under /usr/local,
# where FreeBSD's packages put it. The cmdline test is skipped, loudly,
# when neither builds.
popt=
popt_cflags=
popt_libs=
printf '#include <popt.h>\nint main(void) { return poptStrerror(0) == 0; }\n' \
    > "$tmp/popt.c"
if $cc -o "$tmp/popt" "$tmp/popt.c" -lpopt > /dev/null 2>&1; then
    popt=yes
    popt_libs=-lpopt
elif $cc -I/usr/local/include -o "$tmp/popt" "$tmp/popt.c" \
	-L/usr/local/lib -lpopt > /dev/null 2>&1; then
    popt=yes
    popt_cflags=-I/usr/local/include
    popt_libs="-L/usr/local/lib -lpopt"
fi

status=0
for t in capture ring pcapng dissect forward ieee802154 log drain badcrc \
	 cmdline eth_addr; do
    args=
    xcflags=
    xlibs=
    case $t in
    # capture.c guards its ring with a pthread mutex, so every test that
    # links it is built with -pthread, as build.sh builds the program.
    capture) src="$app/capture.c $app/wire.c"; xlibs=-pthread
	     xcflags=-DCAPTURE_TEST ;;
    ring)    src="$app/capture.c";             xlibs=-pthread ;;
    pcapng)  src="$app/pcapng.c $app/wire.c"  ;;
    dissect) src="$app/dissect.c"; args=$fixtures ;;
    forward) src="$app/forward.c $app/capture.c $app/dissect.c"
	     xlibs=-pthread ;;
    ieee802154)
	     src="$top/sniffer/dissectors/ieee802154/dissect_ieee802154.c"
	     xcflags="-I$top/sniffer/dissectors/ieee802154" ;;
    log)     src="$app/log.c";                xlibs=-pthread ;;
    drain)   src=                             ;;
    badcrc)  src="$app/capture.c $drv"
	     xcflags="$sfdopt"
	     xlibs="-pthread $drvlibs" ;;
    eth_addr) src="$app/eth_addr.c" ;;
    cmdline)
	# cmdline.c includes config.h, which includes bitters/rpi.h for
	# macros only uwb_dw1000.c expands, so an empty one stands in; and
	# bitters/version.h for its version check, which a stub that
	# accepts any version passes.
	if [ -z "$popt" ]; then
	    echo "sniffer: cmdline test NOT RUN (libpopt is not installed)"
	    continue
	fi
	mkdir -p "$tmp/stub/bitters"
	: > "$tmp/stub/bitters/rpi.h"
	echo '#define BITTERS_VERSION_AT_LEAST(maj, min, pat) 1' \
	    > "$tmp/stub/bitters/version.h"
	# log.c: DIE gives the logger its bound before exiting.
	src="$app/cmdline.c $app/log.c $top/`$m validate`"
	xcflags="-I$tmp/stub $popt_cflags"
	xlibs="$popt_libs -pthread"
	;;
    esac

    echo "sniffer: building the $t test, $cc"

    # VERSION is compiled into the application by build.sh, from the
    # driver's release; the writer puts it in the pcapng file's
    # shb_userappl option. A test build has no such thing to report and
    # says so rather than failing to compile.
    # shellcheck disable=SC2086
    if ! $cc $cflags $inc $xcflags -DVERSION='"uwb-sniffer (test build)"' \
	    -DDW1000_VERSION_GIT="\"$gitver\"" \
	    -o "$tmp/$t" \
	    "$top/tests/sniffer/$t.c" $src $xlibs \
	    > "$tmp/build.log" 2>&1; then
	sed 's/^/  /' "$tmp/build.log"
	echo "sniffer: the $t test does not build"
	status=1
	continue
    fi

    # $args is deliberately unquoted: empty means "no argument at all",
    # which is how the dissect test is told to skip its loader cases.
    # shellcheck disable=SC2086
    if "$tmp/$t" $args > "$tmp/run.log" 2>&1; then
	echo "sniffer: $t test passed"
    else
	sed 's/^/  /' "$tmp/run.log"
	echo "sniffer: $t test FAILED"
	status=1
    fi
done

# The wireshark dissector, which is neither compiled nor run: it is Lua,
# and this host may have neither wireshark nor an interpreter. What can be
# checked without either is that it reads the wire header at the offsets
# wire.h documents, which is the half most likely to rot. Its own script
# says what that does and does not prove.
if sh "$top/tests/check-wireshark.sh"; then
    :
else
    status=1
fi

# And then run it, where there is a Lua to run it with. That catches what
# comparing offsets cannot: endianness, the arithmetic on the nanosecond
# clock, and how much of the payload is handed on. It skips cleanly with
# no Lua installed, so this is not a new dependency for `make tests`.
if CC="$cc" CFLAGS="$cflags" sh "$top/tests/check-lua.sh"; then
    :
else
    status=1
fi

exit $status
