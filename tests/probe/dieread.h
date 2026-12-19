/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The die reads a probe test's roles take, watched against the model:
 * dw1000_read_temp_vbat() taken by the linker (-Wl,--wrap=
 * dw1000_read_temp_vbat, tests/tests-probe.sh), and for every read that
 * gave a value, the model asked (dw1000_emulation_rx_state()) whether
 * its receiver was up and how long ago it stopped. A read with the
 * receiver up, or less than DIE_WATCH_RXOFF_US after its stop, is
 * counted bad, the first one kept for the reason: in die_watch, which a
 * step clears (die_watch_reset()), and in die_watch_all, which runs for
 * the whole test.
 *
 * Included by one translation unit of each test that links it, which
 * sets die_watch_emulation to its model.
 */

#ifndef DW1000_TESTS_PROBE_DIEREAD_H
#define DW1000_TESTS_PROBE_DIEREAD_H

#include <stdbool.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
#include <dw1000/emulation.h>

#define DIE_WATCH_RXOFF_US 1000u

struct die_watch {
    unsigned reads;     /* reads that gave a value        */
    unsigned bad;       /* ... with the receiver up or too soon after */
    bool     first_up;  /* the first bad one: receiver up */
    uint64_t first_us;  /* ... or how long after its stop */
};

static struct dw1000_emulation *die_watch_emulation;
static struct die_watch         die_watch;
static struct die_watch         die_watch_all;

bool __real_dw1000_read_temp_vbat(dw1000_t *dw, int16_t *temp,
				  uint16_t *vbat);
bool __wrap_dw1000_read_temp_vbat(dw1000_t *dw, int16_t *temp,
				  uint16_t *vbat);

bool
__wrap_dw1000_read_temp_vbat(dw1000_t *dw, int16_t *temp, uint16_t *vbat)
{
    uint64_t on_ago, ago = UINT64_MAX;
    const bool up = die_watch_emulation != NULL &&
		    dw1000_emulation_rx_state(die_watch_emulation, &on_ago,
					      &ago);
    const bool read = __real_dw1000_read_temp_vbat(dw, temp, vbat);

    if (!read || die_watch_emulation == NULL)
	return read;

    const uint64_t us = ago == UINT64_MAX
		      ? UINT64_MAX
		      : ago * 1000000u / DW1000_TIME_CLOCK_HZ;
    const bool     bad = up || us < DIE_WATCH_RXOFF_US;

    for (struct die_watch *w = &die_watch; w != NULL;
	 w = (w == &die_watch) ? &die_watch_all : NULL) {
	w->reads++;
	if (!bad)
	    continue;
	if (w->bad == 0) {
	    w->first_up = up;
	    w->first_us = us;
	}
	w->bad++;
    }
    return read;
}

static inline void
die_watch_reset(void)
{
    die_watch = (struct die_watch){ 0 };
}

/* NULL when @p w watched at least @p min reads and none was bad; the
 * reason otherwise, in @p buf. */
static inline const char *
die_watch_verdict(const struct die_watch *w, unsigned min, char *buf,
		  size_t len)
{
    if (w->bad != 0) {
	if (w->first_up)
	    snprintf(buf, len, "%u of %u die reads bad, the first with the "
		     "receiver up", w->bad, w->reads);
	else
	    snprintf(buf, len, "%u of %u die reads bad, the first %llu us "
		     "after the receiver stopped", w->bad,
		     w->reads, (unsigned long long)w->first_us);
	return buf;
    }
    if (w->reads < min) {
	snprintf(buf, len, "%u die reads watched, wanted %u or more",
		 w->reads, min);
	return buf;
    }
    return NULL;
}

#endif
