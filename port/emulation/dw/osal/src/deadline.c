/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The core's deadlines: the slots a delayed send, a delayed receive, a
 * receive timeout and an LDE run are armed in, the earliest of them for
 * the runtime to wait for (emu_core_next_deadline()), and the run of
 * every slot due (emu_core_advance()). The wait itself is the
 * runtime's (rt_live.c).
 */

#include <stdbool.h>
#include <stdint.h>

#include "model.h"


/*-- The slots ---------------------------------------------------------*/

/* Arm a deadline. Re-arming a slot replaces what
 * was there: the chip's timeouts are counters, not a queue.
 */
void e_deadline_arm_locked(struct emu_core *c, int which,
			   uint64_t at, uint64_t arg) {
    DW1000_ASSERT(which >= 0 && which < E_DEADLINE_COUNT,
		  "deadline index in range");
    c->deadline[which].armed = true;
    c->deadline[which].at    = at;
    c->deadline[which].arg   = arg;
}

/* Cancel a deadline. A slot is fired in the same transition
 * that finds it due (emu_core_advance()), so a cancel either
 * comes before the action or after it, never while it is on its way.
 */
void e_deadline_disarm_locked(struct emu_core *c, int which) {
    DW1000_ASSERT(which >= 0 && which < E_DEADLINE_COUNT,
		  "deadline index in range");
    c->deadline[which].armed = false;
}

/* Everything programmed is off the books: what TRXOFF and the reset do.
 */
void e_deadline_disarm_all_locked(struct emu_core *c) {
    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	e_deadline_disarm_locked(c, i);
    }
}


/* The earliest armed slot, or -1; a tie goes to the lower index. The
 * deadlines are on the 64-bit timeline (e_clock_forward()), so the
 * earliest is the smallest.
 */
static int
e_deadline_next_locked(const struct emu_core *c) {
    int best = -1;

    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	if (!c->deadline[i].armed)
	    continue;
	if ((best < 0) || (c->deadline[i].at < c->deadline[best].at))
	    best = i;
    }
    return best;
}

bool emu_core_next_deadline(const struct emu_core *c,
			    emu_time_t *at) {
    int next = e_deadline_next_locked(c);

    if (next < 0)
	return false;
    *at = c->deadline[next].at;
    return true;
}

/* What each slot does when it comes due, indexed by slot. */
typedef void e_fire_fn(struct emu_core *c, emu_time_t now,
		       emu_time_t at, uint64_t arg);

static e_fire_fn *const e_fire[E_DEADLINE_COUNT] = {
    [E_DEADLINE_TX  ] = e_fire_tx,
    [E_DEADLINE_RX  ] = e_fire_rx,
    [E_DEADLINE_RXTO] = e_fire_rxto,
    [E_DEADLINE_LDE ] = e_fire_lde,
    [E_DEADLINE_RXPHASE] = e_fire_rxphase,
    [E_DEADLINE_ACK ] = e_fire_ack,
};

void emu_core_advance(struct emu_core *c, emu_time_t now) {
    /* One slot at a time, re-chosen after each: an action may arm a
     * slot (the RMARKER phase of a send, the timeouts of a delayed
     * receive) that is itself due at @p now.
     */
    for (;;) {
	int next = e_deadline_next_locked(c);
	if ((next < 0) || (c->deadline[next].at > now))
	    return;

	emu_time_t at  = c->deadline[next].at;
	uint64_t   arg = c->deadline[next].arg;
	e_deadline_disarm_locked(c, next);
	e_fire[next](c, now, at, arg);
    }
}
