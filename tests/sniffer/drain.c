/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The sniffer's wake-up drain (sniffer/app/unix/drain.h), against a stub
 * chip: uwb_wait_events() counts the edges it consumes, and
 * uwb_process_events() hands out a number of pending events, one per
 * call, the way dw1000_process_events() handles one frame per call.
 * Written against what drain.h says, not against its body.
 *
 * Covers:
 *  - one edge with more than DRAIN_MAX events behind it drains
 *    DRAIN_MAX and waits for that edge once;
 *  - the poll(2) timeout that follows drains the rest, with no edge
 *    to wait for: the interrupt line stays high while events are
 *    pending, so no new edge is coming to do it.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-sniffer.sh.
 */

#include <poll.h>
#include <stdbool.h>
#include <stdio.h>

#include "drain.h"

#include "../common/check.h"


/*----------------------------------------------------------------------*/
/* The stub chip							*/
/*----------------------------------------------------------------------*/

static int pending;		/* events the chip still holds */
static int waits;		/* edges uwb_wait_events() consumed */

int
uwb_wait_events(void)
{
    waits++;
    return 0;
}

int
uwb_process_events(void)
{
    if (pending == 0)
	return 0;
    pending--;
    return 1;
}


/*----------------------------------------------------------------------*/
/* 1. A timeout drains what an edge left pending			*/
/*----------------------------------------------------------------------*/

static const char *
case_timeout_drains(void)
{
    pending = DRAIN_MAX + 4;
    waits   = 0;

    int n = drain_events(true);
    if (n != DRAIN_MAX)
	return REASON("the edge drained %d, want %d", n, DRAIN_MAX);
    if (waits != 1)
	return REASON("the edge waited %d time(s), want 1", waits);

    n = drain_events(false);
    if (n != 4)
	return REASON("the timeout drained %d, want 4 (%d left pending)",
		      n, pending);
    if (waits != 1)
	return REASON("the timeout waited for an edge (%d waits, want 1)",
		      waits);
    if (pending != 0)
	return REASON("%d event(s) still pending", pending);

    return NULL;
}


int
main(void)
{
    step("a timeout drains what an edge left pending",
	 case_timeout_drains());

    return failures == 0 ? 0 : 1;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
