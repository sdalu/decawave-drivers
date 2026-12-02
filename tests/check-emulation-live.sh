#!/bin/sh
# The live build of port/emulation, as a simulation node outside this
# tree makes it: every port/emulation/dw/osal/src/*.c taken by glob, not
# from the manifest, with only the driver's and the port's include
# directories and the port's own src. A consumer that globs gets every
# file there, so a file that needs a test-only define, or a header that
# only the tests' include path reaches, fails here first.
#
# The flag sets a simulation node built from these sources uses:
#   (none)                                   the plain node
#   -DDW1000_EMULATION_DEBUG                 emulation debug output
#   -DRSVC_WITH_DEBUG -DRSVC_WITH_DEBUG_LOCK rsvc debug output and lock
#                                            tracing
# A consumer's flags that change are mirrored here.
#
# Each set compiles with -Wall -Wextra -Werror and links against the
# driver's sources and a main that names the node's surface: the rsvc
# calls and constants, the live constructor, struct dw1000_ioline and
# dw1000_spi_driver_t. A missing symbol or field fails the link or the
# compile. Nothing is run.
#
# Run by `make check`. POSIX sh only.
set -e
top=`dirname "$0"`/..
cc=${CC:-cc}

m="sh $top/scripts/manifest.sh"
inc=$top/`$m incdir`
oinc=$top/`$m inc emulation`
osrc=`dirname "$oinc"`/src
drv=
for f in `$m sources`; do
    drv="$drv $top/$f"
done
libs=`$m libs`

tmp=`mktemp -d`
trap 'rm -rf "$tmp"' EXIT INT TERM

cat > "$tmp/main.c" <<'EOF'
#include <stddef.h>
#include <stdint.h>

#include "rsvc.h"
#include "dw1000/osal.h"
#include "dw1000/emulation.h"
#include "dw1000/dw1000_version.h"

static void
line_cb(int line, void *args)
{
    (void)line;
    (void)args;
}

int
main(void)
{
    char    nickname[RSVC_NICKNAME_MAXLEN + 1] = "live";
    int     error = 0;
    rsvc_t *rsvc  = rsvc_open("live.sock", nickname, &error);
    if (rsvc == NULL)
	return 1;

    uint64_t seed    = 0;
    size_t   seedlen = sizeof(seed);
    (void)rsvc_o(rsvc, RSVC_SEED_GET, &seed, &seedlen);

    struct dw1000_emulation *e = dw1000_emulation_create(rsvc, line_cb,
							 NULL);
    struct dw1000_ioline irq = {
	.emulation = e, .line = DW1000_IOLINE_IRQ, .irq.cb = NULL,
    };
    struct dw1000_ioline reset = {
	.emulation = e, .line = DW1000_IOLINE_RESET,
    };
    dw1000_spi_driver_t spi = { .emulation = e };
    (void)irq; (void)reset; (void)spi;
    (void)DW1000_VERSION_STRING;

    dw1000_emulation_destroy(e);
    rsvc_free(rsvc);
    return 0;
}
EOF

status=0
for flags in "" "-DDW1000_EMULATION_DEBUG" \
	     "-DRSVC_WITH_DEBUG -DRSVC_WITH_DEBUG_LOCK"; do
    name=${flags:-plain}
    # $flags is a flag list, split on purpose.
    # shellcheck disable=SC2086
    if $cc -Wall -Wextra -Werror $flags -I"$inc" -I"$oinc" -I"$osrc" \
	   -pthread -o "$tmp/node" "$tmp/main.c" "$osrc"/*.c $drv $libs \
	   > "$tmp/build.log" 2>&1; then
	echo "emulation live build: $name links"
    else
	sed 's/^/  /' "$tmp/build.log"
	echo "emulation live build: $name FAILED"
	status=1
    fi
done

exit $status
