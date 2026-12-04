/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * probe/include/dw1000/probe/osal.h under POSIX: a sleep, a
 * pthread-backed latched binary semaphore for dw1000_wait() /
 * dw1000_wake(), a line on stdout, threads, pinning, and the hardware
 * counters. The clock is the driver port's dw1000_now().
 *
 * One file for every POSIX host, and for both probe ports that run on
 * one: unix (the Raspberry Pi application) and emulation (the tests).
 * So the OSAL the tests pass on is the OSAL the Pi runs. Only pinning
 * (Linux, FreeBSD) and the counters (Linux) are spelled per system; a
 * system without the spelling refuses them rather than pretending.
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

/* The counters are built only where asked for (the Pi build passes
 * DW1000_PROBE_WITH_PERF): <linux/perf_event.h> is the kernel's, and a
 * cross compile from another system may not find a usable one. */
#if !defined(DW1000_PROBE_WITH_PERF)
#define DW1000_PROBE_WITH_PERF 0
#endif

#if defined(__linux__) && DW1000_PROBE_WITH_PERF
#include <string.h>
#include <unistd.h>
#include <linux/perf_event.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#endif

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
 * restore another's. */
static _Thread_local os_cpuset_t os_unpinned;

bool
dw1000_pin(void)
{
    os_cpuset_t one;
    int         cpu;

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
/* Hardware counters                                                         */
/*===========================================================================*/

#if defined(__linux__) && DW1000_PROBE_WITH_PERF
/* A perf group on the calling thread (pid 0, any CPU): instructions, the
 * leader, and CPU cycles, user and kernel both, the hypervisor's not;
 * read together in one read(2) (PERF_FORMAT_GROUP). The counters are the
 * thread's: one thread opens, reads and closes them. */
static _Thread_local int os_counter_fd[2] = { -1, -1 };

static int
os_counter_open(uint64_t config, int group)
{
    struct perf_event_attr attr;

    memset(&attr, 0, sizeof(attr));
    attr.type           = PERF_TYPE_HARDWARE;
    attr.size           = sizeof(attr);
    attr.config         = config;
    attr.read_format    = PERF_FORMAT_GROUP;
    attr.disabled       = group == -1;
    attr.exclude_kernel = 0;
    attr.exclude_hv     = 1;
    return (int)syscall(SYS_perf_event_open, &attr, 0, -1, group, 0);
}

bool
dw1000_counters_open(void)
{
    int lead, cycles;

    if (os_counter_fd[0] >= 0)
	return true;
    if ((lead = os_counter_open(PERF_COUNT_HW_INSTRUCTIONS, -1)) < 0)
	return false;
    if ((cycles = os_counter_open(PERF_COUNT_HW_CPU_CYCLES, lead)) < 0 ||
	ioctl(lead, PERF_EVENT_IOC_ENABLE, PERF_IOC_FLAG_GROUP) != 0) {
	if (cycles >= 0)
	    close(cycles);
	close(lead);
	return false;
    }
    os_counter_fd[0] = lead;
    os_counter_fd[1] = cycles;
    return true;
}

void
dw1000_counters_read(uint64_t *instructions, uint64_t *cycles)
{
    uint64_t v[3];    /* the count of events, then each one's value */

    *instructions = UINT64_MAX;
    *cycles       = UINT64_MAX;
    if (os_counter_fd[0] < 0 ||
	read(os_counter_fd[0], v, sizeof(v)) != (ssize_t)sizeof(v) ||
	v[0] != 2)
	return;
    *instructions = v[1];
    *cycles       = v[2];
}

void
dw1000_counters_close(void)
{
    for (int i = 1; i >= 0; i--)
	if (os_counter_fd[i] >= 0) {
	    close(os_counter_fd[i]);
	    os_counter_fd[i] = -1;
	}
}

#else
/* No counters this file knows how to open: refused, read as absent. */
bool
dw1000_counters_open(void)
{
    return false;
}

void
dw1000_counters_read(uint64_t *instructions, uint64_t *cycles)
{
    *instructions = UINT64_MAX;
    *cycles       = UINT64_MAX;
}

void
dw1000_counters_close(void)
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
