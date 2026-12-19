/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * probe/include/dw1000/probe/osal.h under POSIX: a sleep, a
 * pthread-backed latched binary semaphore for dw1000_wait() /
 * dw1000_wake(), a line on stdout, threads and pinning. The clock is
 * the driver port's dw1000_now().
 *
 * One file for every POSIX host, and for both probe ports that run on
 * one: unix (the Raspberry Pi application) and emulation (the tests).
 * So the OSAL the tests pass on is the OSAL the Pi runs. Only pinning
 * (Linux, FreeBSD) is spelled per system; a system without the spelling
 * refuses it rather than pretending.
 *
 * "Interrupt context" here is a thread calling dw1000_wake(): the
 * application's own handling of the DW1000's interrupt line on the Pi
 * (probe/app/unix/main.c runs it on an ordinary pthread, not a signal
 * handler), the emulation medium's reader thread under the tests. So an
 * ordinary mutex is fine here.
 *
 * The condition variable is timed against CLOCK_MONOTONIC rather than
 * the default CLOCK_REALTIME, so that a step of the wall clock (NTP, a
 * user setting the time) cannot stretch or shorten a wait; that is also
 * why it needs pthread_condattr_setclock() rather than the static
 * PTHREAD_COND_INITIALIZER, and so a one-time init through pthread_once()
 * rather than a plain global.
 */

#if defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE     /* sched_getcpu(), cpu_set_t, the _np calls */
#endif

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <time.h>

#if defined(__FreeBSD__)
#include <sys/param.h>
#include <sys/cpuset.h>
#include <pthread_np.h>
#endif

#include <dw1000/probe/osal.h>

/*===========================================================================*/
/* Time                                                                      */
/*===========================================================================*/

void
dw1000_sleep(uint32_t us)
{
    struct timespec req;

    req.tv_sec  = (time_t)(us / 1000000u);
    req.tv_nsec = (long)(us % 1000000u) * 1000L;

    /* nanosleep() may return early on a signal; resume with whatever it
     * left in req until the whole interval has passed.
     */
    while (nanosleep(&req, &req) != 0 && errno == EINTR)
	;
}

/*===========================================================================*/
/* Waiting for the radio                                                    */
/*===========================================================================*/

static pthread_mutex_t wait_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  wait_cond;
static bool            wait_pending;
static pthread_once_t  wait_once = PTHREAD_ONCE_INIT;

static void
wait_init(void)
{
    pthread_condattr_t attr;

    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&wait_cond, &attr);
    pthread_condattr_destroy(&attr);
}

bool
dw1000_wait(uint32_t timeout_us)
{
    struct timespec deadline;
    bool woke;

    pthread_once(&wait_once, wait_init);

    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_sec  += (time_t)(timeout_us / 1000000u);
    deadline.tv_nsec += (long)(timeout_us % 1000000u) * 1000L;
    if (deadline.tv_nsec >= 1000000000L) {
	deadline.tv_sec  += 1;
	deadline.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&wait_lock);
    /* A wake-up already pending, including one that arrived before
     * this call was made, is consumed at once, timeout_us of 0
     * included: the loop condition is false and pthread_cond_timedwait()
     * is never entered. Otherwise it is entered with a deadline already
     * in the past, which returns ETIMEDOUT immediately: the "polls"
     * dw1000_wait() promises for a zero timeout.
     */
    while (!wait_pending) {
	if (pthread_cond_timedwait(&wait_cond, &wait_lock, &deadline) != 0)
	    break;
    }
    woke = wait_pending;
    wait_pending = false;
    pthread_mutex_unlock(&wait_lock);

    return woke;
}

void
dw1000_wake(void)
{
    pthread_once(&wait_once, wait_init);

    pthread_mutex_lock(&wait_lock);
    wait_pending = true;
    pthread_cond_signal(&wait_cond);
    pthread_mutex_unlock(&wait_lock);
}

/*===========================================================================*/
/* Threads                                                                   */
/*===========================================================================*/

/* Above the caller is SCHED_FIFO, which is above every SCHED_OTHER
 * thread, the probe's included: @p above levels from the bottom of
 * SCHED_FIFO for such a caller, @p above levels over a caller already
 * real-time. It needs privilege (root, on Linux and FreeBSD alike),
 * which the probe has for its GPIO and SPI and the tests have not: there
 * the start is refused, which is the answer the contract gives. It is
 * refused as well at or above OS_THREAD_PRIO_IRQ, the level of Linux's
 * threaded interrupt handlers: a busy thread there would delay the very
 * events the probe waits for. At the
 * caller's priority (@p above 0) the thread is an ordinary one and needs
 * nothing. A new thread takes its creator's affinity, which is what puts
 * it beside a pinned caller. */
struct dw1000_thread {
    pthread_t   pthread;
    void      (*fn)(void *);
    void       *arg;
    atomic_bool used;       /* taken by an atomic exchange, so two starts
                               racing for it cannot both have it */
};

static struct dw1000_thread os_thread;  /* one is all the probe uses */

#define OS_THREAD_PRIO_IRQ 50

static void *
os_thread_entry(void *arg)
{
    struct dw1000_thread *t = arg;

    t->fn(t->arg);
    return NULL;
}

dw1000_thread_t *
dw1000_thread_start(void (*fn)(void *arg), void *arg, unsigned above)
{
    pthread_attr_t attr;
    int            rc;

    if (atomic_exchange(&os_thread.used, true))
	return NULL;

    pthread_attr_init(&attr);
    if (above != 0) {
	struct sched_param caller, param;
	int                policy;

	if (pthread_getschedparam(pthread_self(), &policy, &caller) != 0) {
	    pthread_attr_destroy(&attr);
	    atomic_store(&os_thread.used, false);
	    return NULL;
	}
	param.sched_priority = (policy == SCHED_FIFO || policy == SCHED_RR)
	    ? caller.sched_priority + (int)above
	    : sched_get_priority_min(SCHED_FIFO) + (int)above - 1;
	if (param.sched_priority > sched_get_priority_max(SCHED_FIFO) ||
	    param.sched_priority >= OS_THREAD_PRIO_IRQ) {
	    pthread_attr_destroy(&attr);
	    atomic_store(&os_thread.used, false);
	    return NULL;
	}
	pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
	pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
	pthread_attr_setschedparam(&attr, &param);
    }

    os_thread.fn  = fn;
    os_thread.arg = arg;
    rc = pthread_create(&os_thread.pthread, &attr, os_thread_entry,
			&os_thread);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
	atomic_store(&os_thread.used, false);
	return NULL;
    }
    return &os_thread;
}

void
dw1000_thread_join(dw1000_thread_t *t)
{
    pthread_join(t->pthread, NULL);
    atomic_store(&t->used, false);
}

/*===========================================================================*/
/* Processors                                                                */
/*===========================================================================*/

#if defined(__linux__) || defined(__FreeBSD__)
/* The same calls on both, over a set type each spells its own way.
 * Neither needs privilege for the caller's own thread. */
#if defined(__linux__)
typedef cpu_set_t os_cpuset_t;
#else
typedef cpuset_t  os_cpuset_t;
#endif

/* The caller's own set, kept per thread: a pin of one thread must not
 * restore another's. Restored only after a pin that took (os_pinned):
 * without one there is no set to put back. */
static _Thread_local os_cpuset_t os_unpinned;
static _Thread_local bool        os_pinned;

bool
dw1000_pin(void)
{
    os_cpuset_t one;
    int         cpu;

    /* Pinned already: saving again would keep the one-processor set,
     * and the unpin would put that back instead of the caller's. */
    if (os_pinned)
	return true;
    if ((cpu = sched_getcpu()) < 0 ||
	pthread_getaffinity_np(pthread_self(), sizeof(os_unpinned),
			       &os_unpinned) != 0)
	return false;
    CPU_ZERO(&one);
    CPU_SET(cpu, &one);
    os_pinned =
	pthread_setaffinity_np(pthread_self(), sizeof(one), &one) == 0;
    return os_pinned;
}

void
dw1000_unpin(void)
{
    if (!os_pinned)
	return;
    os_pinned = false;
    pthread_setaffinity_np(pthread_self(), sizeof(os_unpinned), &os_unpinned);
}

#else
/* Pinning has no POSIX spelling: refused rather than approximated. */
bool
dw1000_pin(void)
{
    return false;
}

void
dw1000_unpin(void)
{
}
#endif

/*===========================================================================*/
/* Output                                                                    */
/*===========================================================================*/

void
dw1000_console(const char *line, const char *trailer)
{
    fputs(line, stdout);
    fputs(trailer, stdout);
    fputc('\n', stdout);
    fflush(stdout);
}
