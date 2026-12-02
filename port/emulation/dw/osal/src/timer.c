/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's deadlines: the slots a delayed send, a delayed
 * receive, a receive timeout and an LDE run are armed in, the thread
 * that waits for the earliest of them and runs its action, and the test
 * hooks that hold, count and wait for those actions.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <pthread.h>
#include <time.h>

#include "model.h"


/*-- The deadline thread -----------------------------------------------*/

/* Arm a deadline. The mutex must be held. Re-arming a slot replaces what
 * was there: the chip's timeouts are counters, not a queue.
 */
void e_deadline_arm_locked(struct dw1000_emulation *e, int which,
			   uint64_t at, uint64_t arg) {
    E_ASSERT_LOCKED(e);
    DW1000_ASSERT(which >= 0 && which < E_DEADLINE_COUNT,
		  "deadline index in range");
    e->deadline[which].armed = true;
    e->deadline[which].at    = at;
    e->deadline[which].arg   = arg;
    pthread_cond_signal(&e->timer_cond);
}

/* Cancel a deadline. The mutex must be held. A slot is fired in the
 * same hold that finds it due (emu_core_advance()), so a cancel either
 * comes before the action or after it, never while it is on its way.
 */
void e_deadline_disarm_locked(struct dw1000_emulation *e, int which) {
    E_ASSERT_LOCKED(e);
    DW1000_ASSERT(which >= 0 && which < E_DEADLINE_COUNT,
		  "deadline index in range");
    e->deadline[which].armed = false;
}

/* Everything programmed is off the books: what TRXOFF and the reset do.
 */
void e_deadline_disarm_all_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	e_deadline_disarm_locked(e, i);
    }
}


/* The earliest armed slot, or -1; a tie goes to the lower index. The
 * deadlines are on the 64-bit timeline (e_clock_forward()), so the
 * earliest is the smallest.
 */
static int
e_deadline_next_locked(const struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    int best = -1;

    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	if (!e->deadline[i].armed)
	    continue;
	if ((best < 0) || (e->deadline[i].at < e->deadline[best].at))
	    best = i;
    }
    return best;
}

bool emu_core_next_deadline(const struct dw1000_emulation *e,
			    emu_time_t *at) {
    E_ASSERT_LOCKED(e);
    int next = e_deadline_next_locked(e);

    if (next < 0)
	return false;
    *at = e->deadline[next].at;
    return true;
}

/* What each slot does when it comes due, indexed by slot. */
typedef void e_fire_fn(struct dw1000_emulation *e, emu_time_t now,
		       emu_time_t at, uint64_t arg);

static e_fire_fn *const e_fire[E_DEADLINE_COUNT] = {
    [E_DEADLINE_TX  ] = e_fire_tx,
    [E_DEADLINE_RX  ] = e_fire_rx,
    [E_DEADLINE_RXTO] = e_fire_rxto,
    [E_DEADLINE_LDE ] = e_fire_lde,
};

void emu_core_advance(struct dw1000_emulation *e, emu_time_t now) {
    E_ASSERT_LOCKED(e);
    /* One slot at a time, re-chosen after each: an action may arm a
     * slot (the RMARKER phase of a send, the timeouts of a delayed
     * receive) that is itself due at @p now.
     */
    for (;;) {
	int next = e_deadline_next_locked(e);
	if ((next < 0) || (e->deadline[next].at > now))
	    return;

	emu_time_t at  = e->deadline[next].at;
	uint64_t   arg = e->deadline[next].arg;
	e_deadline_disarm_locked(e, next);
	e_fire[next](e, now, at, arg);
    }
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* The gap between finding a deadline due and running it, kept open for
 * as long as dw1000_emulation_timer_hold() asks. The mutex must be held;
 * the wait releases it with the slot still armed, so a TRXOFF in the
 * gap disarms it and the advance after the gap fires nothing.
 */
static void e_timer_hold_gap_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    e->timer_held = true;
    pthread_cond_broadcast(&e->timer_held_cond);
    while (e->timer_hold && !e->timer_stop)
	e_cond_wait(e, &e->timer_cond);
    e->timer_held = false;
}
#endif

/* The thread. It owns nothing: it waits for the earliest armed deadline,
 * runs every slot due in one hold (emu_core_advance()), takes what they
 * queued in that hold, and sends it with the mutex dropped.
 */
void *e_timer_thread(void *args) {
    struct dw1000_emulation *e = args;

    e_lock(e);
    while (!e->timer_stop) {
	// One instant per pass: the test that a slot is due, and its run.
	emu_time_t now = e_clock_full();
	emu_time_t at;

	if (!emu_core_next_deadline(e, &at)) {
	    // Nothing armed: sleep until something is, or until shutdown.
	    e_cond_wait(e, &e->timer_cond);
	    continue;
	}

	if (at > now) {
	    /* Not yet. Sleep on the clock the deadline is expressed in,
	     * until signalled or until it reaches the deadline.
	     */
	    e_clock_wait_until(e, &e->timer_cond, at);
	    // Re-derive everything: the slot may have been disarmed.
	    continue;
	}

#if defined(DW1000_EMULATION_TEST_HOOKS)
	if (e->timer_hold) {
	    e_timer_hold_gap_locked(e);
	    // The run is at the instant the hold is released.
	    now = e_clock_full();
	}
	e->in_advance = true;
#endif
	struct emu_sends own;
	emu_core_advance(e, now);
	e_out_take_locked(e, &own);
	e_unlock(e);
	e_out_send(e, &own);
	e_lock(e);
#if defined(DW1000_EMULATION_TEST_HOOKS)
	e->in_advance = false;
	e->timer_actions++;
	pthread_cond_broadcast(&e->timer_held_cond);
#endif
    }
    e_unlock(e);

    return NULL;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* Whether the deadline thread has nothing to do: no advance running or
 * sending, and no armed deadline at or before now. It is then parked,
 * or about to park having found nothing due; either way it is not
 * inside rsvc_i(), which only its send calls from it. The mutex must be
 * held.
 */
static bool e_timer_quiet_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    if (!e->timer_running || e->timer_stop)
	return true;
    if (e->in_advance)
	return false;

    emu_time_t at;
    return !emu_core_next_deadline(e, &at) || (at > e_clock_full());
}

/* e_timer_quiet_locked(), waited for until @p until (CLOCK_REALTIME): the
 * thread broadcasts timer_held_cond at the end of every pass that ran.
 */
static bool e_timer_quiet_until(struct dw1000_emulation *e,
				const struct timespec *until) {
    bool quiet;

    e_lock(e);
    while (!(quiet = e_timer_quiet_locked(e))) {
	if (e_cond_timedwait(e, &e->timer_held_cond,
			     until) == ETIMEDOUT) {
	    quiet = e_timer_quiet_locked(e);
	    break;
	}
    }
    e_unlock(e);

    return quiet;
}

bool dw1000_emulation_settle(struct dw1000_emulation *e,
			     uint32_t timeout_ms) {
    struct timespec until;

    e_until_ms(timeout_ms, &until);
    for (;;) {
	if (!e_timer_quiet_until(e, &until))
	    return false;
	if (!e_irq_drain_until(e, &until))
	    return false;

	/* The line callback may have run the driver, and the driver may
	 * have armed a deadline: both again, until one pass finds them
	 * quiet together. Taken one after the other, never nested, as
	 * the two locks always are.
	 */
	e_lock(e);
	bool timer_quiet = e_timer_quiet_locked(e);
	e_unlock(e);

	pthread_mutex_lock(&e->irq_mutex);
	bool irq_quiet = e->irq_stop ||
			 (!e->irq_busy && (e->irq_pending == 0));
	pthread_mutex_unlock(&e->irq_mutex);

	if (timer_quiet && irq_quiet)
	    return true;

	/* A model kept busy pass after pass is not settling: the bound
	 * holds over the passes, not only inside each wait.
	 */
	struct timespec now;
	clock_gettime(CLOCK_REALTIME, &now);
	if ((now.tv_sec > until.tv_sec) ||
	    ((now.tv_sec == until.tv_sec) && (now.tv_nsec >= until.tv_nsec)))
	    return false;
    }
}
#endif

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_timer_hold(struct dw1000_emulation *e, bool hold) {
    e_lock(e);
    e->timer_hold = hold;
    pthread_cond_signal(&e->timer_cond);
    e_unlock(e);
}

bool dw1000_emulation_timer_wait_held(struct dw1000_emulation *e,
				      uint32_t timeout_ms) {
    struct timespec until;
    bool            held;

    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_sec  += (time_t)(timeout_ms / 1000u);
    until.tv_nsec += (long)(timeout_ms % 1000u) * 1000000L;
    if (until.tv_nsec >= 1000000000L) {
	until.tv_nsec -= 1000000000L;
	until.tv_sec  += 1;
    }

    e_lock(e);
    while (!e->timer_held) {
	if (e_cond_timedwait(e, &e->timer_held_cond,
			     &until) == ETIMEDOUT)
	    break;
    }
    held = e->timer_held;
    e_unlock(e);

    return held;
}

unsigned dw1000_emulation_timer_actions(struct dw1000_emulation *e) {
    e_lock(e);
    unsigned count = e->timer_actions;
    e_unlock(e);
    return count;
}

bool dw1000_emulation_timer_wait_actions(struct dw1000_emulation *e,
					 unsigned count,
					 uint32_t timeout_ms) {
    struct timespec until;
    bool            ran;

    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_sec  += (time_t)(timeout_ms / 1000u);
    until.tv_nsec += (long)(timeout_ms % 1000u) * 1000000L;
    if (until.tv_nsec >= 1000000000L) {
	until.tv_nsec -= 1000000000L;
	until.tv_sec  += 1;
    }

    e_lock(e);
    while (e->timer_actions < count) {
	if (e_cond_timedwait(e, &e->timer_held_cond,
			     &until) == ETIMEDOUT)
	    break;
    }
    ran = e->timer_actions >= count;
    e_unlock(e);

    return ran;
}
#endif
