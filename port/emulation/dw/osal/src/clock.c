/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's clock: device time from the host clock, the
 * clock a test may install in its place, and the conversions the rest
 * of the model takes its time through.
 */

#include <errno.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>
#include <time.h>

#include "model.h"


/*-- The clock ---------------------------------------------------------*/

/* Device time from the host clock.
 *
 * DW1000_TIME_CLOCK_HZ is 63 897 600 000, so the seconds term overflows
 * 64 bits long before the epoch reaches 2026. That is deliberate and
 * harmless: unsigned multiplication wraps modulo 2^64, 2^40 divides
 * 2^64, so masking the wrapped product to 40 bits gives exactly the same
 * answer as reducing the true product. The Ruby server computes
 * `(Time.now.to_r * DW1000_HZ).to_i & MASK` in arbitrary precision and
 * lands on the same number.
 *
 * The sub-second term is folded differently only to keep it in range:
 * DW1000_TIME_CLOCK_HZ / 10^9 is 638976/10^4 exactly, and nanoseconds
 * times 638976 cannot overflow. Truncating there matches the server's
 * floor, since the seconds term is a whole number of ticks.
 */
static uint64_t e_real_now(void *arg) {
    struct timespec ts;

    (void)arg;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0)
	EMU_FATAL("clock_gettime(CLOCK_REALTIME) failed");

    return ((uint64_t)ts.tv_sec * DW1000_TIME_CLOCK_HZ)
	 + ((uint64_t)ts.tv_nsec * 638976ull) / 10000ull;
}

/* Waits on CLOCK_REALTIME, the clock now() counts, so that a step of the
 * host clock moves both.
 */
static int e_real_wait_until(void *arg, pthread_cond_t *cond,
			     pthread_mutex_t *mutex, uint64_t at) {
    int64_t ticks = (int64_t)(at - e_real_now(arg));
    if (ticks <= 0)
	return ETIMEDOUT;

    struct timespec until;
    clock_gettime(CLOCK_REALTIME, &until);
    uint64_t ns = (uint64_t)((ticks * 10000ull) / 638976ull);
    until.tv_sec  += (time_t)(ns / 1000000000ull);
    until.tv_nsec += (long)  (ns % 1000000000ull);
    if (until.tv_nsec >= 1000000000L) {
	until.tv_nsec -= 1000000000L;
	until.tv_sec  += 1;
    }
    return pthread_cond_timedwait(cond, mutex, &until);
}

static const struct dw1000_emulation_clock e_real_clock = {
    .now        = e_real_now,
    .wait_until = e_real_wait_until,
    .arg        = NULL,
};

/* The installed clock: process-wide, and changed only while no model
 * exists, so the threads of a model read it without a lock.
 */
const struct dw1000_emulation_clock *e_clock = &e_real_clock;
atomic_int e_models;		/* models created and not destroyed */

void dw1000_emulation_clock_set(const struct dw1000_emulation_clock *clock) {
    if (atomic_load(&e_models) != 0)
	EMU_FATAL("the clock cannot change while a model exists");
    if (clock != NULL && (clock->now == NULL || clock->wait_until == NULL))
	EMU_FATAL("a clock needs both now() and wait_until()");

    e_clock = (clock != NULL) ? clock : &e_real_clock;
}

uint64_t e_clock_full(void) {
    return e_clock->now(e_clock->arg);
}

uint64_t dw1000_emulation_clock(void) {
    return e_clock_full() & E_CLOCK_MASK;
}

/* A real-time bound @p timeout_ms from now, on CLOCK_REALTIME, the clock
 * pthread_cond_timedwait() counts by default.
 */
void e_until_ms(uint32_t timeout_ms, struct timespec *until) {
    clock_gettime(CLOCK_REALTIME, until);
    until->tv_sec  += (time_t)(timeout_ms / 1000u);
    until->tv_nsec += (long)(timeout_ms % 1000u) * 1000000L;
    if (until->tv_nsec >= 1000000000L) {
	until->tv_nsec -= 1000000000L;
	until->tv_sec  += 1;
    }
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/*-- The test clock ----------------------------------------------------*/

/* Real time until frozen; frozen, it moves only by advance. Thawed again,
 * it runs on from where it stood, so it stays behind real time by what
 * the freeze held back less what was advanced: `behind`, kept modulo
 * 2^64 like every other tick count here.
 *
 * A model's deadline thread waits on its own condition variable under
 * its own mutex, and a frozen clock has no timeout to end that wait: so
 * each wait is registered for its duration, and advance and thaw wake
 * every registered one. The wake takes the waiter's mutex, which the
 * waiter holds from reading the time until its wait releases it, so a
 * change of time cannot fall between the two and be missed.
 *
 * Lock order: a model's mutex, then e_test.lock. Advance and thaw drop
 * e_test.lock before taking a model's, so they copy the waiters out
 * first: at most one per model, since only the deadline thread waits.
 */
#define E_TEST_WAITERS_MAX	16

struct e_test_waiter {
    pthread_cond_t	 *cond;
    pthread_mutex_t	 *mutex;
    struct e_test_waiter *next;
};

static struct {
    pthread_mutex_t	  lock;
    bool		  frozen;
    uint64_t		  at;		/* the time, while frozen */
    uint64_t		  behind;	/* real less this clock, running */
    struct e_test_waiter *waiters;	/* on the waiters' stacks */
} e_test = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
};

struct e_test_wake {
    pthread_cond_t	*cond;
    pthread_mutex_t	*mutex;
};

/* e_test.lock must be held. */
static uint64_t e_test_now_locked(void) {
    return e_test.frozen ? e_test.at : e_real_now(NULL) - e_test.behind;
}

static uint64_t e_test_now(void *arg) {
    uint64_t now;

    (void)arg;
    pthread_mutex_lock(&e_test.lock);
    now = e_test_now_locked();
    pthread_mutex_unlock(&e_test.lock);
    return now;
}

static int e_test_wait_until(void *arg, pthread_cond_t *cond,
			     pthread_mutex_t *mutex, uint64_t at) {
    struct e_test_waiter self = { .cond = cond, .mutex = mutex };
    bool                 frozen;
    uint64_t             now, behind;
    int                  rc;

    pthread_mutex_lock(&e_test.lock);
    frozen         = e_test.frozen;
    now            = e_test_now_locked();
    behind         = e_test.behind;
    self.next      = e_test.waiters;
    e_test.waiters = &self;
    pthread_mutex_unlock(&e_test.lock);

    if ((int64_t)(at - now) <= 0)
	rc = ETIMEDOUT;
    else if (frozen)
	rc = pthread_cond_wait(cond, mutex);
    else
	rc = e_real_wait_until(arg, cond, mutex, at + behind);

    pthread_mutex_lock(&e_test.lock);
    for (struct e_test_waiter **w = &e_test.waiters; *w != NULL;
	 w = &(*w)->next) {
	if (*w == &self) {
	    *w = self.next;
	    break;
	}
    }
    pthread_mutex_unlock(&e_test.lock);

    return rc;
}

static const struct dw1000_emulation_clock e_test_clock = {
    .now        = e_test_now,
    .wait_until = e_test_wait_until,
    .arg        = NULL,
};

const struct dw1000_emulation_clock *dw1000_emulation_clock_test(void) {
    return &e_test_clock;
}

/* Takes e_test.lock, and refuses a call that would do nothing: the test
 * clock not installed, or not in the state @p frozen names.
 */
static void e_test_enter(bool frozen, const char *what) {
    if (e_clock != &e_test_clock)
	EMU_FATAL("%s: the test clock is not installed", what);
    pthread_mutex_lock(&e_test.lock);
    if (e_test.frozen != frozen)
	EMU_FATAL("%s: the test clock is %s", what,
		  e_test.frozen ? "frozen" : "running");
}

/* Copies the waiters out; e_test.lock must be held. */
static size_t e_test_waiters(struct e_test_wake *wake) {
    size_t n = 0;

    for (struct e_test_waiter *w = e_test.waiters; w != NULL; w = w->next) {
	if (n == E_TEST_WAITERS_MAX)
	    EMU_FATAL("more than %d threads wait on the test clock",
		      E_TEST_WAITERS_MAX);
	wake[n].cond  = w->cond;
	wake[n].mutex = w->mutex;
	n++;
    }
    return n;
}

/* Wakes what e_test_waiters() copied; e_test.lock must not be held. */
static void e_test_wake_all(const struct e_test_wake *wake, size_t n) {
    for (size_t i = 0; i < n; i++) {
	pthread_mutex_lock(wake[i].mutex);
	pthread_cond_broadcast(wake[i].cond);
	pthread_mutex_unlock(wake[i].mutex);
    }
}

void dw1000_emulation_clock_freeze(void) {
    e_test_enter(false, "freeze");
    e_test.at     = e_test_now_locked();
    e_test.frozen = true;
    pthread_mutex_unlock(&e_test.lock);
}

void dw1000_emulation_clock_advance(uint64_t ticks) {
    struct e_test_wake wake[E_TEST_WAITERS_MAX];
    size_t             n;

    e_test_enter(true, "advance");
    e_test.at += ticks;
    n = e_test_waiters(wake);
    pthread_mutex_unlock(&e_test.lock);

    e_test_wake_all(wake, n);
}

void dw1000_emulation_clock_thaw(void) {
    struct e_test_wake wake[E_TEST_WAITERS_MAX];
    size_t             n;

    e_test_enter(true, "thaw");
    e_test.behind = e_real_now(NULL) - e_test.at;
    e_test.frozen = false;
    n = e_test_waiters(wake);
    pthread_mutex_unlock(&e_test.lock);

    /* An untimed wait begun while frozen goes back to a timed one. */
    e_test_wake_all(wake, n);
}
#endif

/* The next moment at which the 40-bit counter will read @p at, as a
 * 64-bit tick count.
 *
 * A programmed time is 40 bits, so on its own it says nothing about
 * which of the counter's 17.2-second laps is meant, and the chip
 * answers that the same way every time: the next one. UM 3.3 makes the
 * consequence explicit, that a host which programs a time just gone by
 * "has to complete almost a whole clock count period before the start
 * time is reached", and that this is what HPDWARN exists to warn about.
 *
 * Deadlines are therefore carried at 64 bits, where that lap is not in
 * doubt. The wider counter has itself wrapped since the epoch, which
 * costs nothing: differences are exact modulo 2^64, so any interval
 * shorter than about three years subtracts correctly.
 */
uint64_t e_clock_forward(uint64_t now_full, uint64_t at) {
    return now_full + (((at & E_CLOCK_MASK) - (now_full & E_CLOCK_MASK))
		       & E_CLOCK_MASK);
}
