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
 *  - the latch: a wake before the wait is consumed by it, two wakes
 *    collapse into one, a poll with nothing pending says so at once, a
 *    timed wait with nothing pending lasts its timeout, and a wake from
 *    another thread ends a blocked timed wait well before it;
 *  - a thread at the caller's priority starts, runs under the caller's
 *    policy and priority, and is joined, and the OSAL's one thread
 *    cannot be had twice, two starts racing for it included;
 *  - a thread above the caller's priority is SCHED_FIFO one level above
 *    it when the host lets a scratch thread have SCHED_FIFO, and is
 *    refused when it does not: a POSIX host gives a real-time priority
 *    to a privileged caller alone;
 *  - pinning leaves the caller on exactly the processor it was on, a
 *    thread started then has the caller's pinned set, and unpinning
 *    gives the caller back the set it had; an unpin with no pin since
 *    the last one leaves the caller's set alone.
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

static void *
wake_later(void *arg)
{
    (void)arg;
    dw1000_sleep(20000);
    dw1000_wake();
    return NULL;
}

/* A second thread's wake ends a blocked timed wait, long before its
 * timeout. */
static const char *
case_latch_cross(void)
{
    pthread_t th;

    if (dw1000_wait(0))
	return "a wake was pending before the cross-thread case";
    if (pthread_create(&th, NULL, wake_later, NULL) != 0)
	return "cannot start the waking thread";

    const dw1000_time_t t0   = dw1000_now();
    const bool          woke = dw1000_wait(5000000);
    const dw1000_time_t took = dw1000_now() - t0;

    pthread_join(th, NULL);
    if (!woke)
	return "a wake from another thread did not end the timed wait";
    if (took > 1000000)
	return REASON("a wake after 20 ms ended a 5 s wait only after"
		      " %llu us", (unsigned long long)took);
    return NULL;
}

/* The latch holds one wake, not a count of them. */
static const char *
case_latch_collapse(void)
{
    dw1000_wake();
    dw1000_wake();
    if (!dw1000_wait(0))
	return "two wakes were not seen by the wait";
    if (dw1000_wait(0))
	return "two wakes were counted: a second wait still woke";
    return NULL;
}

/*----------------------------------------------------------------------*/

struct seen {
    bool ran;
    int  policy;
    int  priority;
#if defined(SYSTEM)
    cpus_t cpus;        /* processors the thread may run on */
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
    CPU_ZERO(&s->cpus);
    pthread_getaffinity_np(pthread_self(), sizeof(s->cpus), &s->cpus);
#endif
    s->ran = true;
}

static const char *
case_thread_caller(void)
{
    struct seen        first = { 0 }, second = { 0 }, again = { 0 };
    struct sched_param caller;
    int                policy;
    const char        *why = NULL;

    pthread_getschedparam(pthread_self(), &policy, &caller);

    dw1000_thread_t *t = dw1000_thread_start(record, &first, 0);
    if (t == NULL)
	return "a thread at the caller's priority was refused";

    dw1000_thread_t *extra = dw1000_thread_start(record, &second, 0);
    if (extra != NULL) {
	why = "the OSAL's one thread was had twice";
	if (extra != t)
	    dw1000_thread_join(extra);
    }
    dw1000_thread_join(t);
    if (why != NULL)
	return why;

    if (!first.ran)
	return "the thread was joined without having run";
    if (first.policy != policy || first.priority != caller.sched_priority)
	return REASON("policy %d priority %d, the caller's are %d and %d",
		      first.policy, first.priority, policy,
		      caller.sched_priority);

    if ((t = dw1000_thread_start(record, &again, 0)) == NULL)
	return "the thread was not free again once joined";
    dw1000_thread_join(t);
    if (!again.ran)
	return "the thread started again was joined without having run";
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

static void *
scratch_entry(void *arg)
{
    return arg;
}

/* Whether this host lets a thread have SCHED_FIFO, found by asking for
 * one rather than from who the caller is. */
static bool
fifo_allowed(void)
{
    pthread_attr_t     attr;
    pthread_t          th;
    struct sched_param param = { .sched_priority =
				 sched_get_priority_min(SCHED_FIFO) };
    bool               ok = false;

    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    pthread_attr_setschedparam(&attr, &param);
    if (pthread_create(&th, &attr, scratch_entry, NULL) == 0) {
	pthread_join(th, NULL);
	ok = true;
    }
    pthread_attr_destroy(&attr);
    return ok;
}

static const char *
case_thread_above(void)
{
    struct seen        s = { 0 };
    struct sched_param caller;
    int                policy;
    const bool         allowed = fifo_allowed();
    dw1000_thread_t   *t = dw1000_thread_start(record, &s, 1);

    if (!allowed) {
	if (t != NULL) {
	    dw1000_thread_join(t);
	    return "a real-time thread was given where SCHED_FIFO is refused";
	}
	return NULL;
    }

    if (t == NULL)
	return "a thread above the caller's priority was refused where"
	       " SCHED_FIFO is allowed";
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
/* A mask of the first (at most two) processors of @p from. */
static void
first_cpus(cpus_t *to, const cpus_t *from)
{
    int n = 0;

    CPU_ZERO(to);
    for (int i = 0; i < CPU_SETSIZE && n < 2; i++)
	if (CPU_ISSET(i, from)) {
	    CPU_SET(i, to);
	    n++;
	}
}

/* The caller starts from a set this case chose, so that "the processor
 * it was on" is one of known processors, and the set it gets back is one
 * pinning could have narrowed. */
static const char *
case_pin(void)
{
    cpus_t      original, start, during, after;
    const char *why = NULL;

    CPU_ZERO(&original);
    pthread_getaffinity_np(pthread_self(), sizeof(original), &original);
    first_cpus(&start, &original);
    if (pthread_setaffinity_np(pthread_self(), sizeof(start), &start) != 0)
	return "cannot set the caller's starting processors";

    if (!dw1000_pin()) {
	why = "pinning was refused";
	goto restore;
    }
    const int cpu = sched_getcpu();
    CPU_ZERO(&during);
    pthread_getaffinity_np(pthread_self(), sizeof(during), &during);
    if (CPU_COUNT(&during) != 1 || cpu < 0 || !CPU_ISSET(cpu, &during) ||
	!CPU_ISSET(cpu, &start)) {
	why = REASON("pinned to %d processor(s), wanted exactly %d, one of"
		     " the %d it started on", CPU_COUNT(&during), cpu,
		     CPU_COUNT(&start));
	dw1000_unpin();
	goto restore;
    }

    struct seen      s = { 0 };
    dw1000_thread_t *t = dw1000_thread_start(record, &s, 0);
    if (t == NULL) {
	why = "no thread beside the pinned caller";
	dw1000_unpin();
	goto restore;
    }
    dw1000_thread_join(t);

    dw1000_unpin();
    CPU_ZERO(&after);
    pthread_getaffinity_np(pthread_self(), sizeof(after), &after);

    if (!CPU_EQUAL(&s.cpus, &during))
	why = REASON("the thread beside the pinned caller may run on %d"
		     " processors, the caller on %d (not the same set)",
		     CPU_COUNT(&s.cpus), CPU_COUNT(&during));
    else if (!CPU_EQUAL(&start, &after))
	why = REASON("unpinned to %d processor(s), had %d",
		     CPU_COUNT(&after), CPU_COUNT(&start));

restore:
    pthread_setaffinity_np(pthread_self(), sizeof(original), &original);
    return why;
}

/* A pin while pinned: the one unpin after it gives back the set from
 * before the first pin, not the one processor the first pin left. Needs
 * two processors to tell. */
static const char *
case_pin_twice(void)
{
    cpus_t      original, start, after;
    const char *why = NULL;

    CPU_ZERO(&original);
    pthread_getaffinity_np(pthread_self(), sizeof(original), &original);
    if (CPU_COUNT(&original) < 2)
	return NULL;
    first_cpus(&start, &original);
    if (pthread_setaffinity_np(pthread_self(), sizeof(start), &start) != 0)
	return "cannot set the caller's starting processors";

    if (!dw1000_pin()) {
	why = "pinning was refused";
	goto restore;
    }
    if (!dw1000_pin()) {
	why = "a pin while pinned was refused";
	dw1000_unpin();
	goto restore;
    }
    dw1000_unpin();
    CPU_ZERO(&after);
    pthread_getaffinity_np(pthread_self(), sizeof(after), &after);
    if (!CPU_EQUAL(&start, &after))
	why = REASON("pinned twice, unpinned to %d processor(s), had %d",
		     CPU_COUNT(&after), CPU_COUNT(&start));

restore:
    pthread_setaffinity_np(pthread_self(), sizeof(original), &original);
    return why;
}

/* An unpin with no pin before it on this thread, after one that took
 * and was undone: the caller's set is left as it is, not put back to
 * the set the earlier pin saved. Needs two processors to tell. */
static const char *
case_unpin_without_pin(void)
{
    cpus_t      original, one, after;
    const char *why = NULL;

    CPU_ZERO(&original);
    pthread_getaffinity_np(pthread_self(), sizeof(original), &original);
    if (CPU_COUNT(&original) < 2)
	return NULL;
    if (!dw1000_pin())
	return "pinning was refused";
    dw1000_unpin();

    CPU_ZERO(&one);
    for (int i = 0; i < CPU_SETSIZE; i++)
	if (CPU_ISSET(i, &original)) {
	    CPU_SET(i, &one);
	    break;
	}
    if (pthread_setaffinity_np(pthread_self(), sizeof(one), &one) != 0)
	return "cannot set the caller's processors";
    dw1000_unpin();
    CPU_ZERO(&after);
    pthread_getaffinity_np(pthread_self(), sizeof(after), &after);
    if (!CPU_EQUAL(&one, &after))
	why = REASON("an unpin with no pin left %d processor(s), the caller"
		     " had set %d", CPU_COUNT(&after), CPU_COUNT(&one));

    pthread_setaffinity_np(pthread_self(), sizeof(original), &original);
    return why;
}
#else
/* A system with neither spelling: pinning must be refused. */
static const char *
case_pin(void)
{
    return dw1000_pin() ? "pinning was accepted with no way to do it"
			: NULL;
}

/* Refused twice: nothing to restore. */
static const char *
case_pin_twice(void)
{
    return dw1000_pin() ? "pinning was accepted with no way to do it"
			: NULL;
}

/* Nothing to restore: an unpin with no pin does nothing. */
static const char *
case_unpin_without_pin(void)
{
    dw1000_unpin();
    return NULL;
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
    step("a wake from another thread",     case_latch_cross());
    step("two wakes make one",             case_latch_collapse());
    step("a thread at the caller's priority", case_thread_caller());
    step("two starts racing for one thread", case_thread_race());
    step("a thread above the caller",      case_thread_above());
    step("pin, a thread beside, unpin",    case_pin());
    step("pin twice, unpin once",          case_pin_twice());
    step("an unpin with no pin",           case_unpin_without_pin());
    return failures == 0 ? 0 : 1;
}
