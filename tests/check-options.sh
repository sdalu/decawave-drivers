#!/bin/sh
# check-options.sh: compile the core over the DW1000_WITH_* options.
# usage: check-options.sh [-f | -g]
#   (none)  the default: every pair of factors, from the defaults
#   -f      every combination of every option (also FULL=yes)
#   -g      the nesting guard alone
#
# The README lists fifteen compile-time options, and nothing in this tree
# selects any of them: whoever vendors the driver does, in their own build.
# So an option that stops compiling stops compiling silently, and is found
# by the one consumer who wanted it. DW1000_WITH_EXTENDED_SEND=0 spent an
# unknown length of time giving fourteen errors that way.
#
# Compile the core against the null port, the one OSAL that needs no vendor
# tree and no hardware. Run by `make check`. Only -fsyntax-only: this is
# about the options being coherent, not about codegen.
#
# The options are grouped into factors (FACTORS below). Options whose code
# interacts, through one #if nested in another or one condition naming
# both, share a factor; every other option is a factor of its own. The
# default run compiles every configuration in which at most two factors
# differ from the defaults: each factor through all its values, and each
# pair of factors through all their value pairs. A failure that needs
# three factors away from their defaults at once is found only by the full
# run, which `make tag` makes. The nesting guard keeps the grouping honest:
# it fails when an #if on one factor's option nests in, or shares a
# condition with, another factor's option.
#
# The compiles run in parallel batches: JOBS at a time (one per processor
# unless JOBS says otherwise), each batch waited for and its results read
# back in list order.
#
# POSIX sh and awk only.
set -eu
top=$(dirname "$0")/..
cc=${CC:-cc}
cflags=${CFLAGS:--Wall -Wextra}
full=${FULL:-no}
guard_only=no

case ${1:-} in
'')  ;;
-f)  full=yes ;;
-g)  guard_only=yes ;;
*)   echo "usage: check-options.sh [-f | -g]" >&2; exit 2 ;;
esac
case $full in
yes|no) ;;
*) echo "check-options: FULL must be yes or no, not '$full'" >&2; exit 2 ;;
esac

# The factors, one per line: a name, then its options, each with the
# default the headers give it when undefined (the README's table). The
# defaults are the base point the default run moves away from.
#
# Adding an option: if its #if nests in, or shares a condition with, an
# option already here, it joins that option's factor; otherwise it is a
# new line, a binary factor of its own. The guard below fails until it is
# declared, and fails if it was put in the wrong factor.
#
# Order is the label order: a failure's bit pattern reads left to right in
# this order.
FACTORS='
PREAMBLE  DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH=1
R         DW1000_WITH_PROPRIETARY_SFD=0 DW1000_WITH_PROPRIETARY_LONG_FRAME=0 DW1000_WITH_SFD_TIMEOUT=0 DW1000_WITH_SFD_TIMEOUT_DEFAULT=0
P         DW1000_WITH_EXTENDED_SEND=1 DW1000_WITH_PROFILING=0 DW1000_WITH_PROFILING_TXSTRT=0
SPIP      DW1000_WITH_PROFILING_SPI=0
EVENTS    DW1000_WITH_EVENT_COUNTERS=0
ACC       DW1000_WITH_ACCUMULATOR=0
TEMP      DW1000_WITH_TEMP_COMPENSATION=0
DEBUG     DW1000_WITH_DEBUG=0
SPIC      DW1000_WITH_SPI_COUNT=0
FORCE     DW1000_WITH_TEST_FORCE=0
'

# Combinations that are not values: "A B" says A=1 needs B=1, which the
# headers enforce with an #error. Both options must be in one factor.
NEEDS='
DW1000_WITH_PROFILING_TXSTRT DW1000_WITH_PROFILING
'
export FACTORS NEEDS

# --- the nesting guard ------------------------------------------------
# Over the driver and the null port, every #if, #ifdef, #ifndef and #elif
# that names a DW1000_WITH_* option: the option must be declared in a
# factor, every option of one condition must be in one factor, and every
# enclosing condition (and an #elif's earlier branches) must name no
# other factor. Continuation lines are joined and comments stripped.
guard() (
    cd "$top" || exit 1
    find hw/drivers/dw1000 port/null \
	 -type f \( -name '*.c' -o -name '*.h' \) | sort > "$tmp/guard.files"
    # shellcheck disable=SC2046 # the paths hold no blank, and xargs would hide awk's status
    awk '
	BEGIN {
	    n = split(ENVIRON["FACTORS"], l, "\n")
	    for (i = 1; i <= n; i++) {
		k = split(l[i], w, /[ \t]+/)
		for (j = 2; j <= k; j++) {
		    sub(/=.*/, "", w[j]); factor[w[j]] = w[1]
		}
	    }
	    bad = 0
	}
	FNR == 1 { sp = 0; acc = "" }
	/\\$/ { acc = acc substr($0, 1, length($0) - 1) " "; next }
	{
	    s = acc $0; acc = ""; at = FILENAME ":" FNR
	    gsub(/\/\*([^*]|\*+[^*\/])*\*+\//, " ", s)
	    sub(/\/\*.*/, "", s); sub(/\/\/.*/, "", s)
	    if (s ~ /^[ \t]*#[ \t]*endif/) { if (sp > 0) sp--; next }
	    if (s !~ /^[ \t]*#[ \t]*(if|ifdef|ifndef|elif)[^A-Za-z0-9_]/) next
	    elif = (s ~ /^[ \t]*#[ \t]*elif/)

	    # The factor this condition names, and the option that named it.
	    cf = ""; co = ""
	    while (match(s, /DW1000_WITH_[A-Za-z0-9_]+/)) {
		o = substr(s, RSTART, RLENGTH); s = substr(s, RSTART + RLENGTH)
		if (!(o in factor)) {
		    print "  " at ": " o " is in no factor"; bad = 1; continue
		}
		if (cf == "") { cf = factor[o]; co = o }
		else if (factor[o] != cf) {
		    print "  " at ": " co " and " o " share a condition"
		    bad = 1
		}
	    }

	    if (!elif) { sp++; sf[sp] = ""; so[sp] = "" }
	    encl = sp - 1
	    if (cf != "") {
		for (i = 1; i <= encl; i++)
		    if (sf[i] != "" && sf[i] != cf) {
			print "  " at ": " co " is nested in " so[i]; bad = 1
		    }
		if (elif && sf[sp] != "" && sf[sp] != cf) {
		    print "  " at ": " co " is an #elif of " so[sp]; bad = 1
		}
		if (sp > 0 && sf[sp] == "") { sf[sp] = cf; so[sp] = co }
	    }
	}
	END { exit bad }
    ' $(cat "$tmp/guard.files")
)

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT INT TERM

if ! guard > "$tmp/guard.log"; then
    cat "$tmp/guard.log"
    echo "options: nesting guard FAILED: declare the option, or merge" \
	 "the factors that interact, or the pairs run misses what they do"
    exit 1
fi
if [ "$guard_only" = yes ]; then
    echo "options: nesting guard passed, every factor stands alone"
    exit 0
fi

# From dw1000.cmake, like everything else that needs to know the files.
m="sh $top/scripts/manifest.sh"
inc="-I$top/$($m incdir) -I$top/$($m inc null)"
src=
# `state` and `lead` are optional and absent from `sources`, so nothing
# else would ever compile them, which is exactly how an optional file
# stops compiling without anyone noticing. Named here on purpose.
for f in $($m sources) $($m state) $($m lead) $($m src null); do
    src="$src $top/$f"
done

# --- the configurations -----------------------------------------------
# One line each: a skip flag (1: an option without the option it needs),
# the label (one bit per option, in FACTORS order), then the defines.
# Full: all 2^n, the invalid ones listed as skipped. Default: the base
# point, each factor's other valid values, and each pair of factors'
# other valid value pairs.
awk -v full="$full" '
    function defs(lab,   d, i) {
	d = ""
	for (i = 1; i <= nopt; i++)
	    d = d " -D" opt[i] "=" substr(lab, i, 1)
	return d
    }
    # 1 if lab breaks a NEEDS rule: lab is the whole label (f 0) or the
    # bits of factor f alone, which start after position off.
    function invalid(lab, off, f,   i) {
	for (i = 1; i <= nneed; i++)
	    if ((f == 0 || of[need_a[i]] == f) &&
		substr(lab, pos[need_a[i]] - off, 1) == 1 &&
		substr(lab, pos[need_b[i]] - off, 1) == 0)
		return 1
	return 0
    }
    BEGIN {
	n = split(ENVIRON["FACTORS"], l, "\n")
	nf = 0; nopt = 0
	for (i = 1; i <= n; i++) {
	    k = split(l[i], w, /[ \t]+/)
	    if (k < 2) continue
	    nf++; first[nf] = nopt + 1; base[nf] = ""
	    for (j = 2; j <= k; j++) {
		split(w[j], kv, "=")
		nopt++; opt[nopt] = kv[1]; pos[kv[1]] = nopt
		of[kv[1]] = nf; base[nf] = base[nf] kv[2]
	    }
	    size[nf] = nopt - first[nf] + 1
	}
	n = split(ENVIRON["NEEDS"], l, "\n"); nneed = 0
	for (i = 1; i <= n; i++) {
	    if (split(l[i], w, /[ \t]+/) < 2) continue
	    if (of[w[1]] != of[w[2]]) {
		print "check-options: " w[1] " needs " w[2] \
		      ", so they must share a factor" > "/dev/stderr"
		exit 2
	    }
	    nneed++; need_a[nneed] = w[1]; need_b[nneed] = w[2]
	}

	if (full == "yes") {
	    total = 2 ^ nopt
	    for (c = 0; c < total; c++) {
		lab = ""; b = c
		for (i = 1; i <= nopt; i++) { lab = lab (b % 2); b = int(b / 2) }
		print invalid(lab, 0, 0), lab defs(lab)
	    }
	    exit 0
	}

	# The valid values of each factor other than its base, as bits.
	for (f = 1; f <= nf; f++) {
	    if (invalid(base[f], first[f] - 1, f)) {
		print "check-options: factor " f " has an invalid default" \
		      > "/dev/stderr"
		exit 2
	    }
	    nv[f] = 0
	    for (c = 0; c < 2 ^ size[f]; c++) {
		v = ""; b = c
		for (i = 1; i <= size[f]; i++) { v = v (b % 2); b = int(b / 2) }
		if (invalid(v, first[f] - 1, f) || v == base[f]) continue
		nv[f]++; val[f, nv[f]] = v
	    }
	}
	print 0, label(0, "", 0, "") defs(label(0, "", 0, ""))
	for (f = 1; f <= nf; f++)
	    for (a = 1; a <= nv[f]; a++) {
		lab = label(f, val[f, a], 0, "")
		print 0, lab defs(lab)
	    }
	for (f = 1; f <= nf; f++)
	    for (g = f + 1; g <= nf; g++)
		for (a = 1; a <= nv[f]; a++)
		    for (b = 1; b <= nv[g]; b++) {
			lab = label(f, val[f, a], g, val[g, b])
			print 0, lab defs(lab)
		    }
    }
    # The base point with factor f set to fv and factor g to gv.
    function label(f, fv, g, gv,   s, h) {
	s = ""
	for (h = 1; h <= nf; h++)
	    s = s (h == f ? fv : h == g ? gv : base[h])
	return s
    }
' > "$tmp/list"

total=$(wc -l < "$tmp/list" | tr -d ' ')
nopt=$(head -n 1 "$tmp/list" | awk '{print length($2)}')
compiled=$(awk '$1 == 0' "$tmp/list" | wc -l | tr -d ' ')
opts=$(head -n 1 "$tmp/list" | awk '{
    for (i = 3; i <= NF; i++) { o = $i; sub(/^-D/, "", o); sub(/=.*/, "", o)
				printf "%s ", o } }')

row=64          # dots per progress line
bad=0
run=0
skipped=0

# One option breaking the build breaks it in many configurations, so
# failures are grouped by the compiler output they produced rather than
# printed as they happen: 64 copies of the same fourteen errors is not a
# report. The group's file names come from a checksum of that output.
: > "$tmp/order"

# Say what is about to happen, and then show it happening: a silent
# minute is indistinguishable from a hang.
if [ "$full" = yes ]; then
    echo "options: full, $total combinations of $nopt options," \
	 "$compiled compiled, port/null, $cc"
else
    echo "options: $compiled configurations, every pair of factors" \
	 "from the defaults ($nopt options; FULL=yes for all" \
	 "$(awk -v n="$nopt" 'BEGIN{print 2^n}')), port/null, $cc"
fi
printf '  '

# How many compiles run at once: one per processor, JOBS to say
# otherwise. getconf names the count differently on FreeBSD and Linux;
# neither answering means one at a time.
jobs=${JOBS:-$(getconf NPROCESSORS_ONLN 2>/dev/null ||
               getconf _NPROCESSORS_ONLN 2>/dev/null || echo 1)}
[ "$jobs" -ge 1 ] 2>/dev/null || jobs=1

# Read back the results of configurations $1 up to $2 (excluded) in list
# order, so the dots and the failure groups come out as they would one at
# a time.
drain() {
    j=$1
    while [ "$j" -lt "$2" ]; do
        rc=$(cat "$tmp/r.$j.rc")
        if [ "$rc" -eq 2 ]; then
            printf '-'
            skipped=$(( skipped + 1 ))
        elif [ "$rc" -eq 0 ]; then
            printf '.'
        else
            printf 'X'
            sig=$(cksum < "$tmp/r.$j.log" | tr -d ' \t')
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
}

# A batch of $jobs compiles runs in the background, each into its own
# log and status file, and is drained once it is all in. Background jobs
# and wait are POSIX sh.
i=0
first=0
while read -r skip label defs; do
    echo "$label" > "$tmp/r.$i.label"
    (
        # $cc, $cflags, $inc, $defs and $src are word lists on purpose.
        # shellcheck disable=SC2086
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
    if [ $(( i - first )) -ge "$jobs" ]; then
        wait
        drain "$first" "$i"
        first=$i
    fi
done < "$tmp/list"
wait
drain "$first" "$i"

# A total that is not a whole number of rows leaves the last row
# unterminated.
if [ $(( run % row )) -ne 0 ]; then
    printf ' %4d/%d\n' "$run" "$total"
fi

# The options every member of a group agrees on are the ones that caused
# it; the ones that vary across the group are along for the ride. Saying
# so turns "64 combinations failed" into the name of the option to look
# at. Positions where the group disagrees print nothing.
common() {
    awk -v opts="$opts" '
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
while read -r sig; do
    labels="$tmp/g.$sig.labels"
    cnt=$(wc -l < "$labels" | tr -d ' ')
    nf=$(( nf + cnt ))
    echo ""
    if [ "$cnt" -eq 1 ]; then
	echo "  FAILED  one combination:$(common "$labels")"
    else
	echo "  FAILED  $cnt combinations, all with these errors."
	echo "          What they have in common:$(common "$labels")"
    fi
    sed 's/^/      /' "$tmp/g.$sig.log"
done < "$tmp/order"

echo ""
if [ "$bad" -eq 0 ]; then
    if [ "$full" = yes ]; then
	echo "options: all $(( run - skipped )) compile," \
	     "$skipped skipped (an option without the option it needs)"
    else
	echo "options: all $run compile"
    fi
else
    echo "options: $nf of $run FAILED, reported above"
fi
exit $bad
