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

/* Is the deadline this action was dequeued from still the one that is
 * current? False if the slot has been cancelled or re-armed since,
 * which means the host cancelled the operation (and perhaps started
 * another) while the action was on its way. The mutex must be held.
 */
bool e_deadline_current(struct dw1000_emulation *e, int which,
			       uint64_t seq) {
    return !e->deadline[which].armed && (e->deadline[which].seq == seq);
}

/* Arm a deadline. The mutex must be held. Re-arming a slot replaces what
 * was there: the chip's timeouts are counters, not a queue.
 */
void e_deadline_arm(struct dw1000_emulation *e, int which,
			   uint64_t at, uint64_t arg) {
    DW1000_ASSERT(which >= 0 && which < E_DEADLINE_COUNT,
		  "deadline index in range");
    e->deadline[which].armed = true;
    e->deadline[which].at    = at;
    e->deadline[which].arg   = arg;
    e->deadline[which].seq   = ++e->deadline_seq;
    pthread_cond_signal(&e->timer_cond);
}

/* Cancel a deadline. The mutex must be held.
 *
 * The stamp is bumped as well as the flag cleared: the timer thread
 * takes a due deadline out of its slot and runs the action with the
 * mutex dropped, so a slot can be cancelled while its action is on its
 * way, and only the stamp can say so. An LDE run is exactly that case
 * (the TRXOFF that cuts it is what the driver issues before its own
 * send), and a cut that let the run finish anyway would not be a cut;
 * a receive timeout taken just as a frame stops it, or as TRXOFF ends
 * the session, would otherwise fire into the next one. The timer
 * thread's own take clears the flag alone, since its action carries
 * the stamp it took.
 */
void e_deadline_disarm(struct dw1000_emulation *e, int which) {
    DW1000_ASSERT(which >= 0 && which < E_DEADLINE_COUNT,
		  "deadline index in range");
    e->deadline[which].armed = false;
    e->deadline[which].seq   = ++e->deadline_seq;
}

/* Everything programmed is off the books: what TRXOFF and the reset do,
 * each slot cancelled as e_deadline_disarm() does it.
 */
void e_deadline_disarm_all(struct dw1000_emulation *e) {
    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	e_deadline_disarm(e, i);
    }
}


/* The earliest armed deadline, or -1. "Earliest" is on the 40-bit clock,
 * so it is the smallest non-negative distance from now and not the
 * smallest number.
 */
static int e_deadline_next(struct dw1000_emulation *e, uint64_t now_full) {
    int     best  = -1;
    int64_t bestd = 0;

    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	if (!e->deadline[i].armed)
	    continue;
	int64_t d = (int64_t)(e->deadline[i].at - now_full);
	if (best < 0 || d < bestd) {
	    best  = i;
	    bestd = d;
	}
    }
    return best;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* The gap between taking a due deadline and running its action, kept
 * open for as long as dw1000_emulation_timer_hold() asks. The mutex
 * must be held; the wait releases it, as the action does, so the host
 * may cancel the operation in the gap.
 */
static void e_timer_hold_gap(struct dw1000_emulation *e) {
    if (!e->timer_hold)
	return;

    e->timer_held = true;
    pthread_cond_broadcast(&e->timer_held_cond);
    while (e->timer_hold && !e->timer_stop)
	pthread_cond_wait(&e->timer_cond, &e->mutex);
    e->timer_held = false;
}
#endif

/* The thread. It owns nothing: it waits for the earliest armed deadline,
 * disarms it, and runs its action with the mutex dropped.
 */
void *e_timer_thread(void *args) {
    struct dw1000_emulation *e = args;

    pthread_mutex_lock(&e->mutex);
    while (!e->timer_stop) {
	uint64_t now  = e_clock_full();
	int      next = e_deadline_next(e, now);

	if (next < 0) {
	    // Nothing armed: sleep until something is, or until shutdown.
	    pthread_cond_wait(&e->timer_cond, &e->mutex);
	    continue;
	}

	int64_t ticks = (int64_t)(e->deadline[next].at - now);
	if (ticks > 0) {
	    /* Not yet. Sleep on the clock the deadline is expressed in,
	     * until signalled or until it reaches the deadline.
	     */
	    e_clock->wait_until(e_clock->arg, &e->timer_cond, &e->mutex,
				e->deadline[next].at);
	    // Re-derive everything: the slot may have been disarmed.
	    continue;
	}

	/* Due. Take it out of the way, and carry its stamp to the action.
	 *
	 * The action has to drop the mutex (two of the three end up in
	 * a blocking socket call), and the host can do anything in that
	 * gap, including a TRXOFF that cancels this operation and a fresh
	 * command that starts another one. Checking the model's state is
	 * not enough to tell those apart: a receive cancelled and
	 * immediately re-enabled is in state RX either way, and the stale
	 * timeout would fire into the new session. The stamp is what
	 * distinguishes them, the slot being restamped on every arm.
	 */
	uint64_t arg = e->deadline[next].arg;
	uint64_t seq = e->deadline[next].seq;
	/* Taken, not cancelled: the flag alone, so the stamp carried to
	 * the action stays current until something cancels the slot. */
	e->deadline[next].armed = false;
#if defined(DW1000_EMULATION_TEST_HOOKS)
	e->timer_taken++;
	e_timer_hold_gap(e);
#endif

	pthread_mutex_unlock(&e->mutex);
	switch (next) {
	case E_DEADLINE_TX:   e_deadline_fire_tx  (e, seq);      break;
	case E_DEADLINE_RX:   e_deadline_fire_rx  (e, seq);      break;
	case E_DEADLINE_RXTO: e_deadline_fire_rxto(e, seq, arg); break;
	case E_DEADLINE_LDE:  e_deadline_fire_lde (e, seq);      break;
	default:              EMU_FATAL("unknown deadline %d", next);
	}
	pthread_mutex_lock(&e->mutex);
#if defined(DW1000_EMULATION_TEST_HOOKS)
	e->timer_actions++;
	pthread_cond_broadcast(&e->timer_held_cond);
#endif
    }
    pthread_mutex_unlock(&e->mutex);

    return NULL;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* Whether the deadline thread has nothing to do: no action taken and not
 * yet run to its end, and no armed deadline at or before now. It is then
 * parked, or about to park having found nothing due; either way it is
 * not inside rsvc_i(), which only an action calls from it. The mutex
 * must be held.
 */
static bool e_timer_quiet(struct dw1000_emulation *e) {
    if (!e->timer_running || e->timer_stop)
	return true;
    if (e->timer_taken != e->timer_actions)
	return false;

    uint64_t now = e_clock_full();
    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	if (e->deadline[i].armed && ((int64_t)(e->deadline[i].at - now) <= 0))
	    return false;
    }
    return true;
}

/* e_timer_quiet(), waited for until @p until (CLOCK_REALTIME): the
 * thread broadcasts timer_held_cond at the end of every action.
 */
static bool e_timer_quiet_until(struct dw1000_emulation *e,
				const struct timespec *until) {
    bool quiet;

    pthread_mutex_lock(&e->mutex);
    while (!(quiet = e_timer_quiet(e))) {
	if (pthread_cond_timedwait(&e->timer_held_cond, &e->mutex,
				   until) == ETIMEDOUT) {
	    quiet = e_timer_quiet(e);
	    break;
	}
    }
    pthread_mutex_unlock(&e->mutex);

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
	pthread_mutex_lock(&e->mutex);
	bool timer_quiet = e_timer_quiet(e);
	pthread_mutex_unlock(&e->mutex);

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
    pthread_mutex_lock(&e->mutex);
    e->timer_hold = hold;
    pthread_cond_signal(&e->timer_cond);
    pthread_mutex_unlock(&e->mutex);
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

    pthread_mutex_lock(&e->mutex);
    while (!e->timer_held) {
	if (pthread_cond_timedwait(&e->timer_held_cond, &e->mutex,
				   &until) == ETIMEDOUT)
	    break;
    }
    held = e->timer_held;
    pthread_mutex_unlock(&e->mutex);

    return held;
}

unsigned dw1000_emulation_timer_actions(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->mutex);
    unsigned count = e->timer_actions;
    pthread_mutex_unlock(&e->mutex);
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

    pthread_mutex_lock(&e->mutex);
    while (e->timer_actions < count) {
	if (pthread_cond_timedwait(&e->timer_held_cond, &e->mutex,
				   &until) == ETIMEDOUT)
	    break;
    }
    ran = e->timer_actions >= count;
    pthread_mutex_unlock(&e->mutex);

    return ran;
}
#endif
