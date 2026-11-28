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
 * Time from the kernel's tick source, the latch from a k_sem, and a line
 * on the console. Nothing here knows a board: the interrupt line is the
 * application's to attach, and it calls dw1000_wake() from its
 * handler.
 *
 * The latch is a k_sem with a limit of 1, which IS the semantics
 * <dw1000/probe/osal.h> asks for and not an approximation of it: a give
 * before any take is remembered, a take consumes exactly one, and gives
 * beyond the limit are dropped rather than counted, so wakes collapse.
 * k_sem_give() is safe from an interrupt handler, which is the context
 * the contract requires wake() to survive.
 */

#include <version.h>
#if (KERNEL_VERSION_NUMBER < 0x030100) || defined(CONFIG_LEGACY_INCLUDE_PATH)
#include <kernel.h>
#include <sys/printk.h>
#else
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#endif

#include <dw1000/probe/osal.h>

/*===========================================================================*/
/* Time                                                                      */
/*===========================================================================*/

dw1000_time_t
dw1000_now(void)
{
    /* Ticks rather than k_uptime_get(): that one is milliseconds, and a
     * frame deadline is sub-millisecond. k_ticks_to_us_floor64() is the
     * conversion the kernel offers whatever CONFIG_SYS_CLOCK_TICKS_PER_SEC
     * happens to be, so no arithmetic here has to know the tick rate.
     */
    return (dw1000_time_t)k_ticks_to_us_floor64(k_uptime_ticks());
}

void
dw1000_sleep(uint32_t us)
{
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
    bool            used;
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

    if (os_thread.used || prio < K_HIGHEST_THREAD_PRIO)
	return NULL;
    os_thread.fn  = fn;
    os_thread.arg = arg;
    k_thread_create(&os_thread.kthread, os_thread_stack,
		    K_THREAD_STACK_SIZEOF(os_thread_stack), os_thread_entry,
		    &os_thread, NULL, NULL, prio, 0, K_NO_WAIT);
    os_thread.used = true;
    return &os_thread;
}

void
dw1000_thread_join(dw1000_thread_t *t)
{
    k_thread_join(&t->kthread, K_FOREVER);
    t->used = false;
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
/* Output                                                                    */
/*===========================================================================*/

void
dw1000_emit(const char *line)
{
    printk("%s\n", line);
}

/*===========================================================================*/
/* The bus                                                                   */
/*===========================================================================*/

/* Not K_MUTEX_DEFINE'd as recursive, because the contract does not ask
 * for recursion and a caller that needs it has a structural problem
 * rather than a locking one. Zephyr's k_mutex does happen to allow the
 * owner to relock; nothing here relies on that. */
static K_MUTEX_DEFINE(bus_lock);

void
dw1000_bus_lock(void)
{
    k_mutex_lock(&bus_lock, K_FOREVER);
}

void
dw1000_bus_unlock(void)
{
    k_mutex_unlock(&bus_lock);
}
