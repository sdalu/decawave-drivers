/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * probe/include/dw1000/probe/osal.h under Linux/Unix: a monotonic clock,
 * a pthread-backed latched binary semaphore for dw1000_wait()
 * / dw1000_wake(), and a line on stdout.
 *
 * Deliberately identical in shape to probe/port/emulation/osal/src/osal.c, which is
 * already POSIX/pthread-based and already correct; this is that same
 * implementation for a real host rather than a simulated one. The two
 * are kept as separate translation units (rather than one shared file)
 * because they are separate OSALs in the manifest: an application
 * building for the emulation medium and one driving real hardware pick
 * one or the other at link time, the same way any two OSAL ports do,
 * even though nothing here differs from it today. An OSAL that later
 * needs to depend on something Linux-specific (a HAT's GPIO edge count
 * for interrupt diagnostics, say) gets that without touching the
 * emulation OSAL's build.
 *
 * "Interrupt context" here is the application's own SIGIO/GPIO-edge
 * handling of the DW1000's interrupt line calling
 * dw1000_wake(); see probe/app/unix/main.c, which runs that
 * on an ordinary pthread rather than a real signal handler, so an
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
#define _GNU_SOURCE     /* sched_getcpu(), the CPU_* set, the _np calls */
#endif

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdio.h>
#include <time.h>

#include <dw1000/probe/osal.h>

/*===========================================================================*/
/* Time                                                                      */
/*===========================================================================*/

dw1000_time_t
dw1000_now(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (dw1000_time_t)ts.tv_sec * 1000000u +
	   (dw1000_time_t)(ts.tv_nsec / 1000);
}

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
/* Threads and processors                                                    */
/*===========================================================================*/

#if defined(__linux__)
/* A SCHED_FIFO thread is above every SCHED_OTHER one, the probe's
 * included: @p above levels from the bottom of SCHED_FIFO for such a
 * caller, @p above levels over a caller already real-time. It needs
 * root, which the probe has for its GPIO and SPI. A new thread takes its
 * creator's affinity, which is what puts it beside a pinned caller. */
struct dw1000_thread {
    pthread_t pthread;
    void    (*fn)(void *);
    void     *arg;
    bool      used;
};

static struct dw1000_thread os_thread;   /* one is all the probe uses */
static cpu_set_t                     os_unpinned;

static void *
os_thread_entry(void *t)
{
    ((struct dw1000_thread *)t)->fn(
	((struct dw1000_thread *)t)->arg);
    return NULL;
}

dw1000_thread_t *
dw1000_thread_start(void (*fn)(void *arg), void *arg,
			     unsigned above)
{
    struct sched_param caller, param;
    pthread_attr_t     attr;
    int                policy, rc;

    if (os_thread.used ||
	pthread_getschedparam(pthread_self(), &policy, &caller) != 0)
	return NULL;
    param.sched_priority = (policy == SCHED_FIFO || policy == SCHED_RR)
	? caller.sched_priority + (int)above
	: sched_get_priority_min(SCHED_FIFO) + (int)above - 1;
    if (above == 0 || param.sched_priority > sched_get_priority_max(SCHED_FIFO))
	return NULL;

    os_thread.fn  = fn;
    os_thread.arg = arg;
    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    pthread_attr_setschedparam(&attr, &param);
    rc = pthread_create(&os_thread.pthread, &attr, os_thread_entry,
			&os_thread);
    pthread_attr_destroy(&attr);
    if (rc != 0)
	return NULL;
    os_thread.used = true;
    return &os_thread;
}

void
dw1000_thread_join(dw1000_thread_t *t)
{
    pthread_join(t->pthread, NULL);
    t->used = false;
}

bool
dw1000_pin(void)
{
    cpu_set_t one;
    int       cpu;

    if ((cpu = sched_getcpu()) < 0 ||
	pthread_getaffinity_np(pthread_self(), sizeof(os_unpinned),
			       &os_unpinned) != 0)
	return false;
    CPU_ZERO(&one);
    CPU_SET(cpu, &one);
    return pthread_setaffinity_np(pthread_self(), sizeof(one), &one) == 0;
}

void
dw1000_unpin(void)
{
    pthread_setaffinity_np(pthread_self(), sizeof(os_unpinned), &os_unpinned);
}

#else
/* Real-time priorities and pinning are spelled differently off Linux,
 * and the probe runs on a Pi's Linux: refused rather than approximated. */
struct dw1000_thread { int unused; };

dw1000_thread_t *
dw1000_thread_start(void (*fn)(void *arg), void *arg,
			     unsigned above)
{
    (void)fn;
    (void)arg;
    (void)above;
    return NULL;
}

void
dw1000_thread_join(dw1000_thread_t *t)
{
    (void)t;
}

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
dw1000_emit(const char *line)
{
    fputs(line, stdout);
    fputc('\n', stdout);
    fflush(stdout);
}

/*===========================================================================*/
/* The bus                                                                   */
/*===========================================================================*/

static pthread_mutex_t bus_lock = PTHREAD_MUTEX_INITIALIZER;

void
dw1000_bus_lock(void)
{
    pthread_mutex_lock(&bus_lock);
}

void
dw1000_bus_unlock(void)
{
    pthread_mutex_unlock(&bus_lock);
}
