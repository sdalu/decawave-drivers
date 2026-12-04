/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file    osal.c
 * @brief   The probe's host glue for Zephyr.
 *
 * A sleep from the kernel, the latch from a k_sem, a line on the
 * console, and the CPU cycles from the timing API when it is built in;
 * the clock is the driver port's dw1000_now(). Nothing here knows a
 * board: the interrupt line is the application's to attach, and it
 * calls dw1000_wake() from its handler.
 *
 * The latch is a k_sem with a limit of 1, which IS the semantics
 * <dw1000/probe/osal.h> asks for and not an approximation of it: a give
 * before any take is remembered, a take consumes exactly one, and gives
 * beyond the limit are dropped rather than counted, so wakes collapse.
 * k_sem_give() is safe from an interrupt handler, which is the context
 * the contract requires wake() to survive.
 */

/* The generated header is <zephyr/version.h> in every kernel recent
 * enough to have it; the unprefixed one survives only as a legacy
 * include path, gone by default since Zephyr 4.5. Older kernels have
 * only <version.h>. */
#if __has_include(<zephyr/version.h>)
#include <zephyr/version.h>
#else
#include <version.h>
#endif
#if (KERNEL_VERSION_NUMBER < 0x030100) || defined(CONFIG_LEGACY_INCLUDE_PATH)
#include <kernel.h>
#include <sys/printk.h>
#else
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#endif
#if defined(CONFIG_TIMING_FUNCTIONS)
#if (KERNEL_VERSION_NUMBER < 0x030100) || defined(CONFIG_LEGACY_INCLUDE_PATH)
#include <timing/timing.h>
#else
#include <zephyr/timing/timing.h>
#endif
#endif

#include <dw1000/probe/osal.h>

/*===========================================================================*/
/* Time                                                                      */
/*===========================================================================*/

void
dw1000_sleep(uint32_t us)
{
    /* k_usleep() takes a signed 32-bit count: a longer sleep is taken in
     * pieces rather than wrapped into a negative one. */
    while (us > (uint32_t)INT32_MAX) {
        k_usleep(INT32_MAX);
        us -= (uint32_t)INT32_MAX;
    }
    k_usleep((int32_t)us);
}

/*===========================================================================*/
/* The latch                                                                 */
/*===========================================================================*/

/* Initial count 0, limit 1: nothing pending at boot, and never more than
 * one pending however many times wake() is called. */
static K_SEM_DEFINE(wake_sem, 0, 1);

bool
dw1000_wait(uint32_t timeout_us)
{
    /* K_USEC(0) is K_NO_WAIT, so a zero timeout polls, which is what
     * the contract promises, and a pending give is still consumed. */
    return k_sem_take(&wake_sem, K_USEC(timeout_us)) == 0;
}

void
dw1000_wake(void)
{
    k_sem_give(&wake_sem);
}

/*===========================================================================*/
/* Threads and processors                                                    */
/*===========================================================================*/

/* Zephyr priorities count down: @p above levels over the caller is its
 * priority less @p above, down to K_HIGHEST_THREAD_PRIO; 0 is the
 * caller's own. A caller that
 * is cooperative (a negative priority) is preempted by no thread,
 * whatever its priority: it runs until it yields. One processor, so
 * pinning has nothing to do. */
#define OS_THREAD_STACK_SIZE 512

struct dw1000_thread {
    struct k_thread kthread;
    void          (*fn)(void *);
    void           *arg;
    atomic_t        used;   /* taken by atomic_cas(), so two starts
                               racing for it cannot both have it */
};

static K_THREAD_STACK_DEFINE(os_thread_stack, OS_THREAD_STACK_SIZE);
static struct dw1000_thread os_thread;

static void
os_thread_entry(void *t, void *unused1, void *unused2)
{
    (void)unused1;
    (void)unused2;
    ((struct dw1000_thread *)t)->fn(
	((struct dw1000_thread *)t)->arg);
}

dw1000_thread_t *
dw1000_thread_start(void (*fn)(void *arg), void *arg,
			     unsigned above)
{
    const int prio = k_thread_priority_get(k_current_get()) - (int)above;

    /* A cooperative caller is never preempted, so a thread beside it
     * would run only where it yields: no load, whatever its priority. */
    if (!k_is_preempt_thread() || prio < K_HIGHEST_THREAD_PRIO ||
	!atomic_cas(&os_thread.used, 0, 1))
	return NULL;
    os_thread.fn  = fn;
    os_thread.arg = arg;
    k_thread_create(&os_thread.kthread, os_thread_stack,
		    K_THREAD_STACK_SIZEOF(os_thread_stack), os_thread_entry,
		    &os_thread, NULL, NULL, prio, 0, K_NO_WAIT);
    return &os_thread;
}

void
dw1000_thread_join(dw1000_thread_t *t)
{
    k_thread_join(&t->kthread, K_FOREVER);
    atomic_clear(&t->used);
}

/* One processor runs every thread, so a thread started after this one is
 * beside it already. Under SMP a started thread may run on another
 * processor and apply no load beside the sender, which nothing here can
 * prevent: refused there, as on a POSIX host without affinity. */
bool
dw1000_pin(void)
{
#if defined(CONFIG_SMP)
    return false;
#else
    return true;
#endif
}

void
dw1000_unpin(void)
{
}

/*===========================================================================*/
/* Hardware counters                                                         */
/*===========================================================================*/

/* CPU cycles alone, from the timing API (CONFIG_TIMING_FUNCTIONS): on a
 * Cortex-M the DWT, stopped in WFI. No instruction count. Without the
 * API, refused. */
#if defined(CONFIG_TIMING_FUNCTIONS)
static bool os_counters_on;

bool
dw1000_counters_open(void)
{
    if (!os_counters_on) {
        timing_init();
        timing_start();
        os_counters_on = true;
    }
    return true;
}

void
dw1000_counters_read(uint64_t *instructions, uint64_t *cycles)
{
    /* The counter is 32 bits on a Cortex-M (the DWT): widened here, a
     * wrap since the last read carried, so that the difference of two
     * readings, as spitime takes it, holds across a wrap. */
    static uint32_t last;
    static uint64_t high;

    *instructions = UINT64_MAX;
    if (!os_counters_on) {
        *cycles = UINT64_MAX;
        return;
    }
    const uint32_t now = (uint32_t)timing_counter_get();

    if (now < last)
        high += (uint64_t)1 << 32;
    last    = now;
    *cycles = high | now;
}

void
dw1000_counters_close(void)
{
    /* timing_start() and timing_stop() are counted: the driver port's
     * clock may run on the same API. */
    if (os_counters_on)
        timing_stop();
    os_counters_on = false;
}
#else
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
    printk("%s\n", line);
}
