/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The probe's POSIX OSAL (probe/port/posix/osal/src/osal.c) on the host
 * this runs on, and nothing else: no driver, no chip, no probe/src. Of
 * the driver it sees <dw1000/dw1000_time.h> alone; port/emulation is
 * linked in for the dw1000_now() it defines. Run
 * by tests/tests-probe.sh natively and, on a FreeBSD host with a Linux
 * compiler under /compat/linux, as a Linux binary too, so that both of
 * the file's spellings run.
 *
 *  - the clock moves, and a sleep lasts at least what it was asked;
 *  - the latch: a wake before the wait is consumed by it, a poll with
 *    nothing pending says so at once, a timed wait with nothing pending
 *    lasts its timeout;
 *  - a thread at the caller's priority starts, runs, and is joined, and
 *    the OSAL's one thread cannot be had twice, two starts racing for
 *    it included;
 *  - a thread above the caller's priority is SCHED_FIFO one level above
 *    it when this runs as root, and is refused otherwise: a POSIX host
 *    gives a real-time priority to root alone;
 *  - pinning leaves the caller on exactly the processor it was on, a
 *    thread started then runs there too, and unpinning gives the caller
 *    back the set it had.
 */

#if defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE
#endif

#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#if defined(__FreeBSD__)
#include <sys/param.h>
#include <sys/cpuset.h>
#include <pthread_np.h>
typedef cpuset_t cpus_t;
#define SYSTEM "freebsd"
#elif defined(__linux__)
typedef cpu_set_t cpus_t;
#define SYSTEM "linux"
#endif

#include <dw1000/probe/osal.h>

#include "../common/check.h"

/*----------------------------------------------------------------------*/

static const char *
case_clock(void)
{
    const dw1000_time_t t0 = dw1000_now();
    dw1000_sleep(20000);
    const dw1000_time_t t1 = dw1000_now();

    if (t1 < t0 + 20000)
	return REASON("a 20 ms sleep lasted %llu us",
		      (unsigned long long)(t1 - t0));
    if (t1 > t0 + 2000000)
	return REASON("a 20 ms sleep lasted %llu us, past 2 s",
		      (unsigned long long)(t1 - t0));
    return NULL;
}

static const char *
case_latch(void)
{
    dw1000_wake();
    if (!dw1000_wait(0))
	return "a wake before the wait was not consumed by it";
    if (dw1000_wait(0))
	return "a poll with nothing pending said there was";

    const dw1000_time_t t0 = dw1000_now();
    if (dw1000_wait(10000))
	return "a timed wait with nothing pending said it woke";
    if (dw1000_now() < t0 + 10000)
	return REASON("a 10 ms wait with nothing pending lasted %llu us",
		      (unsigned long long)(dw1000_now() - t0));
    return NULL;
}

/*----------------------------------------------------------------------*/

struct seen {
    bool ran;
    int  policy;
    int  priority;
#if defined(SYSTEM)
    int  cpus;          /* processors the thread may run on */
#endif
};

static void
record(void *arg)
{
    struct seen       *s = arg;
    struct sched_param p;

    pthread_getschedparam(pthread_self(), &s->policy, &p);
    s->priority = p.sched_priority;
#if defined(SYSTEM)
    cpus_t set;
    CPU_ZERO(&set);
    pthread_getaffinity_np(pthread_self(), sizeof(set), &set);
    s->cpus = CPU_COUNT(&set);
#endif
    s->ran = true;
}

static const char *
case_thread_caller(void)
{
    struct seen      s = { 0 };
    dw1000_thread_t *t = dw1000_thread_start(record, &s, 0);

    if (t == NULL)
	return "a thread at the caller's priority was refused";
    if (dw1000_thread_start(record, &s, 0) != NULL)
	return "the OSAL's one thread was had twice";
    dw1000_thread_join(t);
    if (!s.ran)
	return "the thread was joined without having run";

    struct seen again = { 0 };
    if ((t = dw1000_thread_start(record, &again, 0)) == NULL)
	return "the thread was not free again once joined";
    dw1000_thread_join(t);
    return NULL;
}

/* Two callers released together, each asking for the one thread. */
struct racer {
    pthread_barrier_t *go;
    struct seen        seen;
    dw1000_thread_t   *got;
};

static void *
racer_entry(void *arg)
{
    struct racer *r = arg;

    pthread_barrier_wait(r->go);
    r->got = dw1000_thread_start(record, &r->seen, 0);
    return NULL;
}

static const char *
case_thread_race(void)
{
    pthread_barrier_t go;
    struct racer      r[2] = { { .go = &go }, { .go = &go } };
    pthread_t         th[2];
    int               won = 0;

    pthread_barrier_init(&go, NULL, 2);
    for (int i = 0; i < 2; i++)
	if (pthread_create(&th[i], NULL, racer_entry, &r[i]) != 0)
	    return "cannot start the racing callers";
    for (int i = 0; i < 2; i++)
	pthread_join(th[i], NULL);
    pthread_barrier_destroy(&go);

    for (int i = 0; i < 2; i++)
	if (r[i].got != NULL) {
	    won++;
	    dw1000_thread_join(r[i].got);
	}
    if (won != 1)
	return REASON("%d of two racing starts had the one thread", won);
    return NULL;
}

static const char *
case_thread_above(void)
{
    struct seen        s = { 0 };
    struct sched_param caller;
    int                policy;
    dw1000_thread_t   *t = dw1000_thread_start(record, &s, 1);

    if (geteuid() != 0) {
	if (t != NULL) {
	    dw1000_thread_join(t);
	    return "a real-time thread was given to an unprivileged caller";
	}
	return NULL;
    }

    if (t == NULL)
	return "root was refused a thread above its priority";
    dw1000_thread_join(t);
    pthread_getschedparam(pthread_self(), &policy, &caller);
    const int want = (policy == SCHED_FIFO || policy == SCHED_RR)
	? caller.sched_priority + 1 : sched_get_priority_min(SCHED_FIFO);
    if (s.policy != SCHED_FIFO || s.priority != want)
	return REASON("policy %d priority %d, wanted SCHED_FIFO (%d) at %d",
		      s.policy, s.priority, SCHED_FIFO, want);
    return NULL;
}

/*----------------------------------------------------------------------*/

#if defined(SYSTEM)
static const char *
case_pin(void)
{
    cpus_t before, during, after;

    CPU_ZERO(&before);
    pthread_getaffinity_np(pthread_self(), sizeof(before), &before);

    if (!dw1000_pin())
	return "pinning was refused";
    const int cpu = sched_getcpu();
    CPU_ZERO(&during);
    pthread_getaffinity_np(pthread_self(), sizeof(during), &during);
    if (CPU_COUNT(&during) != 1 || !CPU_ISSET(cpu, &during)) {
	dw1000_unpin();
	return REASON("pinned to %d processor(s), wanted exactly %d",
		      CPU_COUNT(&during), cpu);
    }

    struct seen      s = { 0 };
    dw1000_thread_t *t = dw1000_thread_start(record, &s, 0);
    if (t == NULL) {
	dw1000_unpin();
	return "no thread beside the pinned caller";
    }
    dw1000_thread_join(t);

    dw1000_unpin();
    CPU_ZERO(&after);
    pthread_getaffinity_np(pthread_self(), sizeof(after), &after);

    if (s.cpus != 1)
	return REASON("the thread beside the pinned caller may run on %d"
		      " processors, not 1", s.cpus);
    if (!CPU_EQUAL(&before, &after))
	return REASON("unpinned to %d processor(s), had %d",
		      CPU_COUNT(&after), CPU_COUNT(&before));
    return NULL;
}
#else
/* A system with neither spelling: pinning must be refused. */
static const char *
case_pin(void)
{
    return dw1000_pin() ? "pinning was accepted with no way to do it"
			: NULL;
}
#endif

/*----------------------------------------------------------------------*/

int
main(void)
{
#if defined(SYSTEM)
    printf("osal: " SYSTEM ", euid %d\n", (int)geteuid());
#endif
    step("the clock moves, a sleep lasts", case_clock());
    step("wait and wake",                  case_latch());
    step("a thread at the caller's priority", case_thread_caller());
    step("two starts racing for one thread", case_thread_race());
    step("a thread above the caller",      case_thread_above());
    step("pin, a thread beside, unpin",    case_pin());
    return failures == 0 ? 0 : 1;
}
