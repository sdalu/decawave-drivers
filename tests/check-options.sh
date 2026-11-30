#!/bin/sh
# The README lists eleven compile-time options, and nothing in this tree
# selects any of them: whoever vendors the driver does, in their own build.
# So an option that stops compiling stops compiling silently, and is found
# by the one consumer who wanted it. DW1000_WITH_EXTENDED_SEND=0 spent an
# unknown length of time giving fourteen errors that way.
#
# Compile the core over every valid combination, against the null port, the
# one OSAL that needs no vendor tree and no hardware. Run by `make check`.
#
# Only -fsyntax-only: this is about the options being coherent, not about
# codegen, and thousands of real compiles would cost more than the answer is worth.
# Even syntax-only it is minutes one at a time, the matrix being 2^n in
# the option count, so the compiles run in parallel batches: JOBS at a
# time (one per processor unless JOBS says otherwise), each batch waited
# for and its results read back in counter order. The matrix stays full.
# If that ever has to come down, note that EVENT_COUNTERS, ACCUMULATOR and
# TEMP_COMPENSATION touch no code the other eight touch, so crossing them
# with everything buys less than the count suggests.
#
# POSIX sh and awk only.
set -e
top=`dirname "$0"`/..
cc=${CC:-cc}
cflags=${CFLAGS:--Wall -Wextra}

# From dw1000.cmake, like everything else that needs to know the files.
m="sh $top/scripts/manifest.sh"
inc="-I$top/`$m incdir` -I$top/`$m inc null`"
src=
# `state` and `lead` are optional and absent from `sources`, so nothing
# else would ever compile them, which is exactly how an optional file
# stops compiling without anyone noticing. Named here on purpose.
for f in `$m sources` `$m state` `$m lead` `$m src null`; do
    src="$src $top/$f"
done

tmp=`mktemp -d`
trap 'rm -rf "$tmp"' EXIT INT TERM

# Ordered least to most surprising, so that the bit pattern reported for a
# failure reads left to right the way the README table does.
OPTS='DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH
DW1000_WITH_PROPRIETARY_SFD
DW1000_WITH_PROPRIETARY_LONG_FRAME
DW1000_WITH_EXTENDED_SEND
DW1000_WITH_SFD_TIMEOUT
DW1000_WITH_SFD_TIMEOUT_DEFAULT
DW1000_WITH_EVENT_COUNTERS
DW1000_WITH_ACCUMULATOR
DW1000_WITH_TEMP_COMPENSATION
DW1000_WITH_DEBUG
DW1000_WITH_PROFILING
DW1000_WITH_PROFILING_TXSTRT'

n=`echo "$OPTS" | wc -l | tr -d ' '`
total=`awk -v n="$n" 'BEGIN{print 2^n}'`
row=64          # dots per progress line
bad=0
run=0
skipped=0

# One option breaking the build breaks it in half the matrix, so failures
# are grouped by the compiler output they produced rather than printed as
# they happen: 64 copies of the same fourteen errors is not a report.
# The group's file names come from a checksum of that output.
: > "$tmp/order"

# Say what is about to happen, and then show it happening. This takes tens
# of seconds, and a silent minute is indistinguishable from a hang.
echo "options: $total combinations of $n options, port/null, $cc"
printf '  '

# How many compiles run at once: one per processor, JOBS to say
# otherwise. getconf names the count differently on FreeBSD and Linux;
# neither answering means one at a time.
jobs=${JOBS:-`getconf NPROCESSORS_ONLN 2>/dev/null ||
              getconf _NPROCESSORS_ONLN 2>/dev/null || echo 1`}
[ "$jobs" -ge 1 ] 2>/dev/null || jobs=1

# The defines and the label of combination $1, reading its bits off the
# counter rather than nesting a loop per option. Sets $defs and $label.
combination() {
    defs=
    label=
    bit=1
    for opt in $OPTS; do
        if [ $(( ($1 / bit) % 2 )) -eq 1 ]; then
            defs="$defs -D$opt=1"; label="$label"1
        else
            defs="$defs -D$opt=0"; label="$label"0
        fi
        bit=$(( bit * 2 ))
    done
    # PROFILING_TXSTRT without PROFILING is an #error by design: not built.
    skip=0
    case "$defs" in
    *-DDW1000_WITH_PROFILING=0*-DDW1000_WITH_PROFILING_TXSTRT=1*) skip=1 ;;
    esac
}

# A batch of $jobs compiles runs in the background, each into its own
# log and status file; once the batch is in, the results are read back
# in counter order, so the dots and the failure groups come out as they
# would one at a time. Background jobs and wait are POSIX sh.
i=0
while [ "$i" -lt "$total" ]; do
    first=$i
    while [ "$i" -lt "$total" ] && [ $(( i - first )) -lt "$jobs" ]; do
        combination "$i"
        echo "$label" > "$tmp/r.$i.label"
        (
            if [ "$skip" -eq 1 ]; then
                echo 2 > "$tmp/r.$i.rc"
            elif $cc $cflags $inc $defs -fsyntax-only $src \
                   > "$tmp/r.$i.log" 2>&1; then
                echo 0 > "$tmp/r.$i.rc"
            else
                echo 1 > "$tmp/r.$i.rc"
            fi
        ) &
        i=$(( i + 1 ))
    done
    wait

    j=$first
    while [ "$j" -lt "$i" ]; do
        rc=`cat "$tmp/r.$j.rc"`
        if [ "$rc" -eq 2 ]; then
            printf '-'
            skipped=$(( skipped + 1 ))
        elif [ "$rc" -eq 0 ]; then
            printf '.'
        else
            printf 'X'
            sig=`cksum < "$tmp/r.$j.log" | tr -d ' \t'`
            if [ ! -f "$tmp/g.$sig.log" ]; then
                cp "$tmp/r.$j.log" "$tmp/g.$sig.log"
                echo "$sig" >> "$tmp/order"
            fi
            cat "$tmp/r.$j.label" >> "$tmp/g.$sig.labels"
            bad=1
        fi
        rm -f "$tmp/r.$j.rc" "$tmp/r.$j.log" "$tmp/r.$j.label"
        run=$(( run + 1 ))
        j=$(( j + 1 ))

        if [ $(( run % row )) -eq 0 ]; then
            printf ' %4d/%d\n' "$run" "$total"
            if [ "$run" -lt "$total" ]; then printf '  '; fi
        fi
    done
done

# A total that is not a whole number of rows would leave the last row
# unterminated. It always is here, but the script should not depend on
# seven being the number of options.
if [ $(( run % row )) -ne 0 ]; then
    printf ' %4d/%d\n' "$run" "$total"
fi

# The options every member of a group agrees on are the ones that caused
# it; the ones that vary across the group are along for the ride. Saying
# so turns "64 combinations failed" into the name of the option to look
# at. Positions where the group disagrees print nothing.
common() {
    awk -v opts="`echo $OPTS`" '
	{
	    for (i = 1; i <= length($0); i++) {
		c = substr($0, i, 1)
		if (NR == 1)        v[i] = c
		else if (v[i] != c) v[i] = "?"
	    }
	}
	END {
	    n = split(opts, o, " ")
	    for (i = 1; i <= n; i++)
		if (v[i] != "?") printf " %s=%s", o[i], v[i]
	    printf "\n"
	}
    ' "$1"
}

nf=0
for sig in `cat "$tmp/order"`; do
    labels="$tmp/g.$sig.labels"
    cnt=`wc -l < "$labels" | tr -d ' '`
    nf=$(( nf + cnt ))
    echo ""
    if [ "$cnt" -eq 1 ]; then
	echo "  FAILED  one combination:`common "$labels"`"
    else
	echo "  FAILED  $cnt combinations, all with these errors."
	echo "          What they have in common:`common "$labels"`"
    fi
    sed 's/^/      /' "$tmp/g.$sig.log"
done

echo ""
if [ "$bad" -eq 0 ]; then
    echo "options: all $(( run - skipped )) compile, $skipped skipped (PROFILING_TXSTRT without PROFILING)"
else
    echo "options: $nf of $run FAILED, reported above"
fi
exit $bad
