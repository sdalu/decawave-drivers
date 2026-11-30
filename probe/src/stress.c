/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/solo.h>

#include "random.h"
#include "stress.h"


/*======================================================================*/
/* The preemption stress                                                */
/*======================================================================*/

/* Busy stress_busy_us of every stress_period_us on average, on a thread
 * one level above the sender and beside it: the sender pinned to its
 * processor first, which the thread then takes too. The same duty on
 * every host; only the thread and the pinning are the OSAL's. Busy on
 * dw1000_now(), so an OSAL whose clock is coarser (Zephyr's ticks) is
 * busy to its resolution.
 *
 * The idle time between two busy spells varies, uniformly from half to
 * one and a half times its mean, so that the mean period is the one
 * asked. A strict period would lock to the sends' own absolute schedule
 * whenever one divides the other: a send due during a busy spell runs
 * once it ends, so its timed part would always fall in the idle time,
 * and the stress would delay when sends start and never what they
 * measure. The periods are on an absolute schedule, each busy spell
 * timed from the wake that starts it, so that a late wake still gives
 * the whole spell. A period whose start has passed by the end of the
 * spell before it (the host held the stress off) is missed: counted,
 * with every period the delay covered, and the schedule starts again
 * from now rather than catching up. Every period ends in a real sleep,
 * the shortest one when its own was missed: a stress that never slept
 * would hold the processor from the sender for the whole run. */
static atomic_bool                stress_run;
static uint32_t                   stress_busy_us, stress_period_us;
static uint32_t                   stress_missed; /* the thread's until
                                                    joined */
static dw1000_thread_t  *stress_thread;

/* How many readings of dw1000_now() the step measurement waits for the
 * clock to move, so that a stopped clock refuses the stress rather than
 * hang the run; above any tick at a microsecond a reading. */
#define STRESS_CLOCK_READS  1000000U

/* Steps measured, the smallest kept: a reading preempted between two
 * steps sees a longer one. */
#define STRESS_CLOCK_STEPS  4

static void
stress_entry(void *arg)
{
    (void)arg;

    const uint32_t idle  = stress_period_us - stress_busy_us;
    dw1000_time_t  next  = dw1000_now();
    uint32_t       state = (uint32_t)next | 1u;

    while (atomic_load(&stress_run)) {
        const dw1000_time_t until = dw1000_now() + stress_busy_us;
        while (dw1000_now() < until)
            ;                                       /* the load itself */

        /* idle / 2 + [0, idle]: from half to one and a half times */
        next += stress_busy_us + idle / 2 +
                (idle ? _dw1000_probe_random(&state) % (idle + 1) : 0);
        const dw1000_time_t now = dw1000_now();
        if (next > now) {
            dw1000_sleep((uint32_t)(next - now));
            continue;
        }
        const uint64_t missed = 1 + (now - next) / stress_period_us;
        stress_missed = missed < UINT32_MAX - stress_missed
                      ? stress_missed + (uint32_t)missed : UINT32_MAX;
        next = now;
        dw1000_sleep(1);
    }
}

/* The first reading of dw1000_now() past @p from, or @p from when the
 * clock does not move within STRESS_CLOCK_READS readings. */
static dw1000_time_t
stress_clock_next(dw1000_time_t from)
{
    for (uint32_t n = 0; n < STRESS_CLOCK_READS; n++) {
        const dw1000_time_t t = dw1000_now();
        if (t != from)
            return t;
    }
    return from;
}

/* The step of dw1000_now(), microseconds; 0 when the clock does not
 * move. It stands for the granularity of dw1000_sleep(), which the OSAL
 * does not expose: on Zephyr both are the kernel tick. Measured from a
 * reading that has just moved, so that the first step is a whole one. */
static uint32_t
stress_clock_step_us(void)
{
    dw1000_time_t t    = stress_clock_next(dw1000_now());
    uint64_t      step = UINT64_MAX;

    for (int i = 0; i < STRESS_CLOCK_STEPS; i++) {
        const dw1000_time_t u = stress_clock_next(t);
        if (u == t)
            return 0;
        if (u - t < step)
            step = u - t;
        t = u;
    }
    return step < UINT32_MAX ? (uint32_t)step : UINT32_MAX;
}

/* @p step_us is set to the clock's step when the period is refused as
 * below two of them: one step cannot hold both a busy spell and a sleep,
 * and a period that short would never sleep. */
enum dw1000_probe_tx_refusal
_dw1000_probe_stress_start(uint32_t busy_us, uint32_t period_us, uint32_t *step_us)
{
    if (busy_us == 0 || busy_us >= period_us)
        return DW1000_PROBE_TX_REFUSED_STRESS_DUTY;
    const uint32_t step = stress_clock_step_us();
    if (step == 0 || period_us < 2 * (uint64_t)step) {
        *step_us = step;
        return DW1000_PROBE_TX_REFUSED_STRESS_CLOCK;
    }
    stress_busy_us   = busy_us;
    stress_period_us = period_us;
    stress_missed    = 0;
    if (!dw1000_pin())
        return DW1000_PROBE_TX_REFUSED_STRESS_PIN;
    atomic_store(&stress_run, true);
    stress_thread = dw1000_thread_start(stress_entry, NULL, 1);
    if (stress_thread == NULL) {
        atomic_store(&stress_run, false);
        dw1000_unpin();
        return DW1000_PROBE_TX_REFUSED_STRESS_THREAD;
    }
    return DW1000_PROBE_TX_REFUSED_NONE;
}

/* The periods the stress missed, read once its thread is joined. */
uint32_t
_dw1000_probe_stress_stop(void)
{
    atomic_store(&stress_run, false);
    dw1000_thread_join(stress_thread);
    stress_thread = NULL;
    dw1000_unpin();
    return stress_missed;
}
