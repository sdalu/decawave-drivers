/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The live runtime: a node run by threads on the host clock. Four
 * threads reach the node, and they are not interchangeable:
 *
 *  - the host's, through the SPI and IO line calls;
 *  - the medium's (the rsvc reader), delivering frames and completions;
 *  - the node's own deadline thread;
 *  - the node's own IRQ thread, the only one that calls the line
 *    callback.
 *
 * One lock, e->lock, is the hold: the first three take it for the core
 * (node.c, through enter and leave), the deadline and IRQ threads wait
 * on their conditions with it, and the IRQ thread releases it to call
 * the callback: that call lands in code this port does not own, and a
 * node is entitled to reach for the driver from it. The lock is never
 * held across a medium call or the line callback.
 *
 * Also here: dw1000_emulation_create() on rsvc, the clock waits, and
 * the test hooks that hold, count and wait for the two threads.
 */

#include <errno.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <pthread.h>
#include <time.h>

#include "rsvc.h"
#include "node.h"


#if defined(DW1000_EMULATION_TEST_HOOKS)
/* The node whose lock this thread holds (node.h, e_lock()). */
_Thread_local struct dw1000_emulation *e_held = NULL;
#endif

/* The runtime's context (e->rt_ctx). Only the lock holder touches it. */
struct e_live {
    /* The earliest deadline as enter found it, for leave to compare. */
    bool	armed;
    emu_time_t	at;
    /* The edges owed to the IRQ thread as enter found them. */
    unsigned	irq_pending;
};

/* The node and its context in one allocation: e first, so free(e)
 * frees both.
 */
struct e_live_node {
    struct dw1000_emulation e;
    struct e_live           live;
};


/*-- The clock waits ---------------------------------------------------*/

/* A real-time bound @p timeout_ms from now, on CLOCK_REALTIME, the clock
 * pthread_cond_timedwait() counts by default.
 */
static void e_until_ms(uint32_t timeout_ms, struct timespec *until) {
    clock_gettime(CLOCK_REALTIME, until);
    until->tv_sec  += (time_t)(timeout_ms / 1000u);
    until->tv_nsec += (long)(timeout_ms % 1000u) * 1000000L;
    if (until->tv_nsec >= 1000000000L) {
	until->tv_nsec -= 1000000000L;
	until->tv_sec  += 1;
    }
}

/* Sleep on the installed clock until @p at or a signal on @p cond. The
 * lock must be held; the clock releases and retakes it inside, so in a
 * test build e_held is cleared across the wait like any other.
 */
static int e_live_wait_until(struct dw1000_emulation *e,
			     pthread_cond_t *cond, emu_time_t at) {
#if defined(DW1000_EMULATION_TEST_HOOKS)
    e_held = NULL;
#endif
    int rc = e_clock->wait_until(e_clock->arg, cond, &e->lock, at);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    e_held = e;
#endif
    return rc;
}


/*-- The hold ----------------------------------------------------------*/

static emu_time_t e_live_now(struct dw1000_emulation *e) {
    (void)e;
    return e_clock_full();
}

/* Never from a thread that holds this node's lock. */
static void e_live_enter(struct dw1000_emulation *e) {
    struct e_live *l = e->rt_ctx;

    E_ASSERT_UNLOCKED(e);
    e_lock(e);
    l->at          = 0;
    l->armed       = emu_core_next_deadline(&e->core, &l->at);
    l->irq_pending = e->irq_pending;
}

/* The deadline thread sleeps until the earliest deadline it last read:
 * it is woken when the hold armed, disarmed or moved that deadline, and
 * not on traffic that leaves it as it was. A test build with
 * DW1000_EMULATION_TEST_WAKE_ALWAYS wakes it on every leave, which keeps
 * the lock contended between the deadline thread and the inputs.
 *
 * The IRQ thread is woken when the hold handed it edges (e_out_send()).
 * An edge handed once dw1000_emulation_stop() has begun is dropped,
 * nobody being left to deliver it.
 */
static void e_live_leave(struct dw1000_emulation *e) {
    const struct e_live *l = e->rt_ctx;

    E_ASSERT_LOCKED(e);
#if defined(DW1000_EMULATION_TEST_WAKE_ALWAYS)
    pthread_cond_signal(&e->timer_cond);
#else
    emu_time_t at    = 0;
    bool       armed = emu_core_next_deadline(&e->core, &at);
    if ((armed != l->armed) || (armed && (at != l->at)))
	pthread_cond_signal(&e->timer_cond);
#endif
    if (e->irq_pending > l->irq_pending) {
	if (e->irq_stop)
	    e->irq_pending = l->irq_pending;
	else
	    pthread_cond_signal(&e->irq_cond);
    }
    e_unlock(e);
}


/*-- The deadline thread -----------------------------------------------*/

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* The gap between finding a deadline due and running it, kept open for
 * as long as dw1000_emulation_timer_hold() asks. The lock must be held;
 * the wait releases it with the slot still armed, so a TRXOFF in the
 * gap disarms it and the advance after the gap fires nothing.
 */
static void e_live_hold_gap_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    e->timer_held = true;
    pthread_cond_broadcast(&e->timer_held_cond);
    while (e->timer_hold && !e->timer_stop)
	e_cond_wait(e, &e->timer_cond);
    e->timer_held = false;
}
#endif

/* The thread. It owns nothing: it waits for the earliest armed deadline,
 * runs every slot due in the hold that found it due
 * (emu_node_advance_locked()), and sends what they queued with the lock
 * released.
 */
static void *e_live_timer_thread(void *args) {
    struct dw1000_emulation *e = args;

    e_lock(e);
    while (!e->timer_stop) {
	// One instant per pass: the test that a slot is due, and its run.
	emu_time_t now = e_clock_full();
	emu_time_t at;

	if (!emu_core_next_deadline(&e->core, &at)) {
	    // Nothing armed: sleep until something is, or until shutdown.
	    e_cond_wait(e, &e->timer_cond);
	    continue;
	}

	if (at > now) {
	    /* Not yet. Sleep on the clock the deadline is expressed in,
	     * until signalled or until it reaches the deadline.
	     */
	    e_live_wait_until(e, &e->timer_cond, at);
	    // Re-derive everything: the slot may have been disarmed.
	    continue;
	}

#if defined(DW1000_EMULATION_TEST_HOOKS)
	if (e->timer_hold) {
	    e_live_hold_gap_locked(e);
	    // The run is at the instant the hold is released.
	    now = e_clock_full();
	}
	e->in_advance = true;
#endif
	struct emu_sends own;
	emu_node_advance_locked(e, now, &own);
	// Not signalled: this thread re-derives its wait on its next pass.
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


/*-- The IRQ thread ----------------------------------------------------*/

/* One line_cb call per edge handed over, in order, never two at once,
 * and none with the lock held, so that the callback may call the
 * driver. Edges still owed at stop are dropped.
 */
static void *e_live_irq_thread(void *args) {
    struct dw1000_emulation *e = args;

    e_lock(e);
    for (;;) {
	while (!e->irq_stop && ((e->irq_pending == 0) || e->irq_held))
	    e_cond_wait(e, &e->irq_cond);
	if (e->irq_stop)
	    break;
	e->irq_pending--;
	e->irq_busy = true;
	e_unlock(e);

	EMU_DEBUG("posting interrupt");
	e->line_cb(DW1000_IOLINE_IRQ, e->line_args);

	e_lock(e);
	e->irq_busy = false;
	if (e->irq_pending == 0)
	    pthread_cond_broadcast(&e->irq_drained);
    }
    e->irq_pending = 0;
    pthread_cond_broadcast(&e->irq_drained);
    e_unlock(e);

    return NULL;
}

/* Whether the IRQ thread has nothing to deliver. The lock must be
 * held.
 */
static bool e_live_irq_quiet_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    return e->irq_stop || (!e->irq_busy && (e->irq_pending == 0));
}

/* dw1000_emulation_irq_drain(), bounded by @p until (CLOCK_REALTIME). */
static bool e_live_irq_drain_until(struct dw1000_emulation *e,
				   const struct timespec *until) {
    bool drained;

    e_lock(e);
    while (!e_live_irq_quiet_locked(e)) {
	if (e_cond_timedwait(e, &e->irq_drained, until) == ETIMEDOUT)
	    break;
    }
    drained = e_live_irq_quiet_locked(e);
    e_unlock(e);

    return drained;
}

bool dw1000_emulation_irq_drain(struct dw1000_emulation *e,
				uint32_t timeout_ms) {
    if (e->rt->now != e_live_now)
	EMU_FATAL("%s on a node the live runtime does not run", __func__);
    struct timespec until;

    e_until_ms(timeout_ms, &until);
    return e_live_irq_drain_until(e, &until);
}


/*-- Life --------------------------------------------------------------*/

static void e_live_stop(struct dw1000_emulation *e) {
    if (!e->timer_running)
	return;

    e_lock(e);
    e_deadline_disarm_all_locked(&e->core);
    e->timer_stop = true;
    pthread_cond_signal(&e->timer_cond);
    e_unlock(e);

    pthread_join(e->timer, NULL);

    /* After the deadline thread, whose last action may raise an edge:
     * that edge and any still owed are dropped, and once the join
     * returns no line_cb runs again.
     */
    e_lock(e);
    e->irq_stop = true;
    pthread_cond_signal(&e->irq_cond);
    e_unlock(e);

    pthread_join(e->irq_thread, NULL);
    e->timer_running = false;
}

static void e_live_destroy(struct dw1000_emulation *e) {
    /* Detached first: once the medium makes no more calls into this
     * node, nothing below can be reached through it, whichever order
     * the caller closes the medium in.
     */
    e->medium->detach(e->medium_ctx, e);

    /* The node's own threads, if the caller has not stopped them. */
    e_live_stop(e);

    pthread_cond_destroy(&e->timer_cond);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    pthread_cond_destroy(&e->timer_held_cond);
#endif
    pthread_cond_destroy(&e->irq_cond);
    pthread_cond_destroy(&e->irq_drained);
    pthread_mutex_destroy(&e->lock);
    free(e);
    atomic_fetch_sub(&e_models, 1);
}

static const struct emu_runtime e_live_runtime = {
    .now     = e_live_now,
    .enter   = e_live_enter,
    .leave   = e_live_leave,
    .stop    = e_live_stop,
    .destroy = e_live_destroy,
};

struct dw1000_emulation *
e_live_create(const struct emu_medium *medium, void *ctx,
	      void (*line_cb)(int line, void *args), void *args) {
    struct e_live_node *n = calloc(1, sizeof(struct e_live_node));
    if (n == NULL)
	EMU_FATAL("out of memory allocating the emulation");
    struct dw1000_emulation *e = &n->e;

    atomic_fetch_add(&e_models, 1);
    pthread_mutex_init(&e->lock, NULL);
    pthread_cond_init(&e->timer_cond, NULL);
    pthread_cond_init(&e->irq_cond, NULL);
    pthread_cond_init(&e->irq_drained, NULL);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    pthread_cond_init(&e->timer_held_cond, NULL);
#endif

    e->rt         = &e_live_runtime;
    e->rt_ctx     = &n->live;
    e->medium     = medium;
    e->medium_ctx = ctx;
    e->line_cb    = line_cb;
    e->line_args  = args;

    // No lock: nothing else can reach the node yet.
    emu_core_init(&e->core);

    /* Last, so that nothing the threads can reach is still being built.
     * Each idles on its condition variable until it has work: a deadline
     * armed, an edge handed over.
     */
    if (pthread_create(&e->irq_thread, NULL, e_live_irq_thread, e) != 0)
	EMU_FATAL("failed to start the IRQ thread");
    if (pthread_create(&e->timer, NULL, e_live_timer_thread, e) != 0)
	EMU_FATAL("failed to start the deadline thread");
    e->timer_running = true;

    return e;
}

/* A live node on rsvc. The handler is registered once the node is
 * running: a frame the reader delivers from then on is an input like
 * any other.
 */
struct dw1000_emulation *
dw1000_emulation_create(rsvc_t *rsvc,
			void (*line_cb)(int line, void *args), void *line_args) {
    struct dw1000_emulation *e =
	e_live_create(&emu_medium_rsvc, emu_medium_rsvc_ctx(rsvc),
		      line_cb, line_args);

    if (!rsvc_register(rsvc, RSVC_UWB_IO, rsvc_uwb_handler, e)) {
	EMU_FATAL("failed to register RSVC callback");
    }
    return e;
}


/*-- The test hooks ----------------------------------------------------*/

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_irq_hold(struct dw1000_emulation *e, bool hold) {
    if (e->rt->now != e_live_now)
	EMU_FATAL("%s on a node the live runtime does not run", __func__);
    e_lock(e);
    e->irq_held = hold;
    if (!hold)
	pthread_cond_signal(&e->irq_cond);
    e_unlock(e);
}

/* Whether the deadline thread has nothing to do: no advance running or
 * sending, and no armed deadline at or before now. It is then parked,
 * or about to park having found nothing due; either way it is not
 * inside rsvc_i(), which only its send calls from it. The lock must be
 * held.
 */
static bool e_live_timer_quiet_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    if (!e->timer_running || e->timer_stop)
	return true;
    if (e->in_advance)
	return false;

    emu_time_t at;
    return !emu_core_next_deadline(&e->core, &at) || (at > e_clock_full());
}

/* e_live_timer_quiet_locked(), waited for until @p until
 * (CLOCK_REALTIME): the thread broadcasts timer_held_cond at the end of
 * every pass that ran.
 */
static bool e_live_timer_quiet_until(struct dw1000_emulation *e,
				     const struct timespec *until) {
    bool quiet;

    e_lock(e);
    while (!(quiet = e_live_timer_quiet_locked(e))) {
	if (e_cond_timedwait(e, &e->timer_held_cond,
			     until) == ETIMEDOUT) {
	    quiet = e_live_timer_quiet_locked(e);
	    break;
	}
    }
    e_unlock(e);

    return quiet;
}

bool dw1000_emulation_settle(struct dw1000_emulation *e,
			     uint32_t timeout_ms) {
    if (e->rt->now != e_live_now)
	EMU_FATAL("%s on a node the live runtime does not run", __func__);
    struct timespec until;

    e_until_ms(timeout_ms, &until);
    for (;;) {
	if (!e_live_timer_quiet_until(e, &until))
	    return false;
	if (!e_live_irq_drain_until(e, &until))
	    return false;

	/* The line callback may have run the driver, and the driver may
	 * have armed a deadline: both again, until one hold finds them
	 * quiet together.
	 */
	e_lock(e);
	bool quiet = e_live_timer_quiet_locked(e) &&
		     e_live_irq_quiet_locked(e);
	e_unlock(e);

	if (quiet)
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

void dw1000_emulation_timer_hold(struct dw1000_emulation *e, bool hold) {
    if (e->rt->now != e_live_now)
	EMU_FATAL("%s on a node the live runtime does not run", __func__);
    e_lock(e);
    e->timer_hold = hold;
    pthread_cond_signal(&e->timer_cond);
    e_unlock(e);
}

bool dw1000_emulation_timer_wait_held(struct dw1000_emulation *e,
				      uint32_t timeout_ms) {
    if (e->rt->now != e_live_now)
	EMU_FATAL("%s on a node the live runtime does not run", __func__);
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
    if (e->rt->now != e_live_now)
	EMU_FATAL("%s on a node the live runtime does not run", __func__);
    e_lock(e);
    unsigned count = e->timer_actions;
    e_unlock(e);
    return count;
}

bool dw1000_emulation_timer_wait_actions(struct dw1000_emulation *e,
					 unsigned count,
					 uint32_t timeout_ms) {
    if (e->rt->now != e_live_now)
	EMU_FATAL("%s on a node the live runtime does not run", __func__);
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
