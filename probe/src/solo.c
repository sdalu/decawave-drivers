/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The roles a node runs on its own (tx, rx, temperature), and what it
 * reports about itself. See <dw1000/probe/solo.h> for the contract.
 *
 * They are mechanism by probe/DESIGN.md's split line, so they live here,
 * and the applications are left choosing values. tx paces its frames on
 * an absolute schedule rather than from the end of each send; a sample
 * that falls due late is taken once rather than once per interval it
 * missed; and a gap between frames longer than the sampling interval
 * does not suspend the sampling.
 *
 * Counting is the capture's (capture.c, read through capture.h): a
 * role snapshots the monotonic counts when it starts and takes the
 * difference when it ends, so nothing is reset and no role can disturb
 * another's account. Every wait is on the capture's latch and runs the
 * capture's event pass, so the role's thread is the one that runs the
 * chip's events and their callbacks.
 */

#include <stdatomic.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_send.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/solo.h>
#include <dw1000/probe/radio.h>

#include "capture.h"


/*======================================================================*/
/* Timing                                                               */
/*======================================================================*/

/* How long a role's loop waits on the interrupt latch with nothing
 * coming: an event ends the wait at once, and so does the next sample
 * due (sampler_wake()). */
#define SOLO_TICK_US        50000U

/* How soon a sample put off by a pending send is tried again once that
 * send should be over: only a send the driver has not yet sighted as
 * dropped is still pending then, and a pass sights it. */
#define SOLO_DEFER_US       100U

/* After the tx role's last frame has had its retry lead and its
 * airtime, how long its completions get to be reported: slack for the
 * host to take the last interrupt, not a measured bound. */
#define SOLO_TX_SETTLE_US  100000U

/* Content does not matter, only that a frame goes out: eight bytes and
 * the two of CRC the chip appends. Not const, because
 * dw1000_tx_write_frame_data() takes a non-const buffer. */
static uint8_t tx_payload[8] = { 'P', 'R', 'O', 'B', 'E', 'T', 'X', '!' };

#if DW1000_WITH_EXTENDED_SEND
/* The delayed tx role's send: its 40-bit timestamp over the first five
 * bytes of the frame, the lead and the retry its own. */
#define SOLO_TX_DELAYED_MODE                                \
    (DW1000_TX_DELAYED_EMBED_TIMESTAMP                  |   \
     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT            |   \
     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN    |   \
     DW1000_TX_DELAYED_DELAY                            |   \
     DW1000_TX_DELAYED_RETRY_DELAY)
#endif


/*======================================================================*/
/* Sampling                                                             */
/*======================================================================*/

struct sampler {
    dw1000_t                   *dw;
    dw1000_time_t         start;
    dw1000_time_t         next;
    uint32_t                    interval_us;
    struct dw1000_probe_origin  origin;
    void                      (*emit_line)(const char *line);
    uint32_t                    lines;
    bool                        deferred;   /* the last due one put off */
    dw1000_time_t               send_over;  /* when the last send accepted
                                               is over, its retry and
                                               airtime included        */
    dw1000_time_t               passed;     /* when this sampler's waits
                                               last ran the pass       */
};

/* An interval of 0 would never advance the sampling, and one above the
 * most would wrap in microseconds. */
static bool
interval_valid(uint32_t interval_ms)
{
    return interval_ms != 0 &&
           interval_ms <= DW1000_PROBE_SAMPLE_INTERVAL_MAX_MS;
}

size_t
dw1000_probe_sampled_lines(uint32_t seconds, uint32_t interval_ms)
{
    if (!interval_valid(interval_ms))
        return 0;
    const uint64_t n = (uint64_t)seconds * 1000u / interval_ms + 2;

    return (size_t)n == n ? (size_t)n : SIZE_MAX;
}

static uint32_t
elapsed_ds(const struct sampler *s, dw1000_time_t now)
{
    return (uint32_t)((now - s->start) / 100000u);
}

/* The opening and closing readings, outside the sends. A send can still
 * read as pending there, the last one dropped and never sighted since:
 * a pass sights it, and the dropped-send check wants two sightings an
 * airtime and a millisecond apart, so a few passes 2 ms apart settle it.
 * False when the read was still refused; the outputs are then as they
 * were. */
static bool
read_die(dw1000_t *dw, int16_t *temp, uint16_t *vbat)
{
    bool read = false;

    for (int i = 0 ; i < 4 && !read ; i++) {
        if (i > 0)
            _dw1000_probe_events_sleep(dw, dw1000_now() + 2000);
        if (dw1000_tx_is_pending(dw))
            _dw1000_probe_events_pass(dw);
        read = dw1000_read_temp_vbat(dw, temp, vbat);
    }
    return read;
}

/* A reading, unless a send is pending: dw1000_read_temp_vbat() writes RF
 * and calibration registers that the User Manual has the host configure
 * in IDLE only (§3.1), and a delayed send waits for its time, or is on
 * the air, until the driver has seen it over. The pending query reads
 * the driver's record, which only a sighting ends: a dropped send raises
 * no interrupt, so a last send dropped with nothing after it would put
 * the sample off for ever. A pass sights it. */
static bool
read_die_idle(dw1000_t *dw, int16_t *temp, uint16_t *vbat)
{
    bool idle;

    if (dw1000_tx_is_pending(dw))
        _dw1000_probe_events_pass(dw);
    idle = !dw1000_tx_is_pending(dw);
    if (idle)
        dw1000_read_temp_vbat(dw, temp, vbat);
    return idle;
}

static void
sample_emit(struct sampler *s, dw1000_time_t now,
            int16_t temp, uint16_t vbat)
{
    char line[DW1000_PROBE_RECORD_MAX];

    dw1000_probe_temp_format(line, sizeof(line), elapsed_ds(s, now),
                             temp, vbat, &s->origin);
    s->emit_line(line);
    s->lines++;
}

/* Takes and emits the opening sample, at elapsed 0. */
static void
sampler_start(struct sampler *s, dw1000_t *dw, uint32_t interval_ms,
              dw1000_probe_role_t role, const char *node_name,
              void (*emit_line)(const char *line))
{
    int16_t  temp;
    uint16_t vbat;

    s->dw          = dw;
    s->interval_us = interval_ms * 1000u;
    s->origin.node = node_name;
    s->origin.role = role;
    s->origin.run  = NULL;
    s->emit_line   = emit_line;
    s->lines       = 0;
    s->deferred    = false;
    s->send_over   = 0;
    s->passed      = 0;

    const bool read = read_die(dw, &temp, &vbat);
    s->start = dw1000_now();
    s->next  = s->start + s->interval_us;
    if (read)
        sample_emit(s, s->start, temp, vbat);
}

/* A reading if one is due, not emitted: the caller decides whether it
 * becomes a TEMP line or feeds the settle rule. One reading however many
 * intervals have passed, so that every line's elapsed time is when it was
 * read; the intervals it missed are skipped, not made up. A sample due
 * while a send is pending is put off (s->deferred), still due. */
static bool
sampler_due(struct sampler *s, dw1000_time_t *at,
            int16_t *temp, uint16_t *vbat)
{
    dw1000_time_t now = dw1000_now();

    s->deferred = false;
    if (now < s->next)
        return false;

    if (!read_die_idle(s->dw, temp, vbat)) {
        s->deferred = true;
        return false;
    }
    *at = now;
    do {
        s->next += s->interval_us;
    } while (s->next <= now);
    return true;
}

/* When a wait from @p now ends with nothing coming: at the tick, or at
 * the next sample when that is sooner, or an interval below the tick
 * would be sampled at the tick. */
static dw1000_time_t
sampler_wake(const struct sampler *s, dw1000_time_t now)
{
    const dw1000_time_t tick = now + SOLO_TICK_US;

    return s->next < tick ? s->next : tick;
}

static void
sampler_end(struct sampler *s)
{
    int16_t  temp;
    uint16_t vbat;

    if (read_die(s->dw, &temp, &vbat))
        sample_emit(s, dw1000_now(), temp, vbat);
}

/* Wait until @p deadline, taking the chip's events as they come and
 * emitting TEMP lines as they fall due. The deadline is tested first, so
 * that a sample falling due exactly at the end of a run is left to the
 * closing one rather than taken twice. A deadline that is a slot
 * (@p before_send) returns without a sample too: one due there is the
 * slot's send's to take after it (sampler_after_send()), since a read
 * before the send makes it late by the read. A sample put off by a
 * pending send waits for that send to be over, its completion's
 * interrupt ending the wait sooner.
 *
 * A slot already overdue at the top runs the pass while a send is
 * pending, as the timeout below does: the next send would otherwise
 * find the completion standing unreported and take it over.
 *
 * With @p before_send, the wait that ends at @p deadline itself runs the
 * pass only when the latch woke it, so that the send due there is not
 * held up by a pass with nothing to take. A timeout still runs it while
 * a send is pending: a completion whose edge was missed would otherwise
 * stand unreported at the slot, and the send due there would take it
 * over or be refused as busy. With nothing pending, a timeout runs it
 * once SOLO_TICK_US has gone by since this sampler's last pass: a pass
 * on a timeout is what covers an interrupt whose edge was missed, and
 * the tick bounds how long one can go unnoticed even when every wait is
 * shorter than the tick. */
static void
sampler_wait_until(struct sampler *s, dw1000_time_t deadline,
                   bool before_send)
{
    for (;;) {
        dw1000_time_t now = dw1000_now();
        dw1000_time_t at;
        int16_t  temp;
        uint16_t vbat;

        if (now >= deadline) {
            /* A run whose slots are all overdue never reaches the waits
             * below: the tick still bounds how long a completion or an
             * edge goes unnoticed. */
            if (before_send && (dw1000_tx_is_pending(s->dw) ||
                                now - s->passed >= SOLO_TICK_US)) {
                _dw1000_probe_events_pass(s->dw);
                s->passed = dw1000_now();
            }
            return;
        }
        if (sampler_due(s, &at, &temp, &vbat)) {
            sample_emit(s, at, temp, vbat);
            now = dw1000_now();
            if (now >= deadline)
                return;
        }

        dw1000_time_t until = sampler_wake(s, now);
        if (s->deferred)
            until = s->send_over > now ? s->send_over : now + SOLO_DEFER_US;
        if (!before_send || until < deadline) {
            _dw1000_probe_events_wait(s->dw,
                                      until < deadline ? until : deadline);
            s->passed = dw1000_now();
            continue;
        }

        const bool woke = _dw1000_probe_latch_wait(deadline);
        now = dw1000_now();
        if (woke || dw1000_tx_is_pending(s->dw) ||
            now - s->passed >= SOLO_TICK_US) {
            _dw1000_probe_events_pass(s->dw);
            s->passed = dw1000_now();
        }
    }
}

/* After a slot's send: a sample due takes its reading now, once the
 * send is over, so that a run behind its slots, coming to every slot
 * late, still samples between its opening and closing lines. Waiting
 * for the send costs the next one nothing: until it is over, the next
 * send would be refused as busy, or take its completion over. A sample
 * still put off (a send not yet sighted over) stays due for the next
 * wait. */
static void
sampler_after_send(struct sampler *s)
{
    dw1000_time_t at;
    int16_t       temp;
    uint16_t      vbat;

    if (dw1000_now() < s->next)
        return;
    while (dw1000_tx_is_pending(s->dw) && dw1000_now() < s->send_over) {
        _dw1000_probe_events_wait(s->dw, s->send_over);
        s->passed = dw1000_now();
    }
    if (sampler_due(s, &at, &temp, &vbat))
        sample_emit(s, at, temp, vbat);
}


/*======================================================================*/
/* Jitter                                                               */
/*======================================================================*/

/* xorshift32: the jitter needs spread, not quality. Never 0. */
static uint32_t
solo_random(uint32_t *state)
{
    uint32_t x = *state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *state = x;
}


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
                (idle ? solo_random(&state) % (idle + 1) : 0);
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
static enum dw1000_probe_tx_refusal
stress_start(uint32_t busy_us, uint32_t period_us, uint32_t *step_us)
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
static uint32_t
stress_stop(void)
{
    atomic_store(&stress_run, false);
    dw1000_thread_join(stress_thread);
    stress_thread = NULL;
    dw1000_unpin();
    return stress_missed;
}


/*======================================================================*/
/* tx                                                                   */
/*======================================================================*/

/* The tx role's frame on the air, rounded up to the microsecond. */
static uint32_t
tx_frame_air_us(dw1000_t *dw)
{
    const uint64_t ticks = dw1000_tx_get_frame_airtime(dw,
                               sizeof(tx_payload) + DW1000_CRC_LENGTH);

    return (uint32_t)((ticks * 1000000 + DW1000_TIME_CLOCK_HZ - 1)
                      / DW1000_TIME_CLOCK_HZ);
}

/* A delayed send's retry lead, dw1000_tx_retry_lead()'s rule in
 * microseconds: how long past the read that dates it a send may wait
 * before it goes. 0 for a send at once. */
static uint32_t
tx_retry_us(uint32_t lead_us)
{
    return lead_us + lead_us / 2;
}

/* What refuses a tx run before anything is done: a jitter the gap has no
 * room for, a receiver policy the io load does not match, or a stress
 * the host cannot give (started otherwise, so that every frame runs
 * under it). */
static enum dw1000_probe_tx_refusal
tx_refusal(dw1000_t *dw, uint32_t gap_us, uint32_t jitter_us,
           const struct dw1000_probe_tx_delayed_params *p,
           uint32_t *step_us)
{
    /* Past the gap less the airtime, a frame late in its slot and the
     * next early in its own overlap, and the second is refused. */
    if (jitter_us > dw1000_probe_tx_jitter_max_us(dw, gap_us))
        return DW1000_PROBE_TX_REFUSED_JITTER;

    /* Listening between the sends the driver's way wants its keep-on:
     * without it a receiver started over a send comes back for one frame
     * only, and the load would be one frame per send whatever the peer
     * sends. The stacks' way wants it off, or it is not their way. Either
     * mismatch is refused rather than run under a load it does not apply. */
    if (p->io == DW1000_PROBE_IO_KEEP  && !dw->config->rx_keep_on)
        return DW1000_PROBE_TX_REFUSED_IO_KEEP;
    if (p->io == DW1000_PROBE_IO_REARM &&  dw->config->rx_keep_on)
        return DW1000_PROBE_TX_REFUSED_IO_REARM;

    if (p->cpu_busy_us != 0)
        return stress_start(p->cpu_busy_us, p->cpu_period_us, step_us);
    return DW1000_PROBE_TX_REFUSED_NONE;
}

/* One frame, at once or @p lead_us ahead. */
static int
tx_send(dw1000_t *dw, uint32_t lead_us)
{
#if DW1000_WITH_EXTENDED_SEND
    if (lead_us != 0) {
        /* A copy: the send writes the timestamp into the frame. */
        uint8_t frame[sizeof(tx_payload)];
        memcpy(frame, tx_payload, sizeof(frame));

        const uint32_t lead =
            (uint32_t)DW1000_USEC_TO_CLOCK((uint64_t)lead_us);
        return dw1000_tx_extended_send(dw, frame, sizeof(frame),
                     SOLO_TX_DELAYED_MODE, (size_t)0, lead,
                     dw1000_tx_retry_lead(lead));
    }
#else
    (void)lead_us;
#endif
    /* Through the send, which refuses a busy transmitter before it
     * writes: written first, the data and frame control would land
     * under a frame still on the air (Errata TX-2). */
    return dw1000_tx_send(dw, tx_payload, sizeof(tx_payload),
                          DW1000_TX_IMMEDIATE);
}

/* One body for both tx entry points: a lead of 0 sends each frame at
 * once, anything else as a delayed send that far ahead, under the load
 * the rest of @p p asks for; @p jitter_us offsets each frame in its
 * slot. */
static struct dw1000_probe_tx_result
tx_run(dw1000_t *dw, long count, uint32_t gap_us, uint32_t jitter_us,
       const struct dw1000_probe_tx_delayed_params *p,
       uint32_t interval_ms, const char *node_name,
       void (*emit_line)(const char *line))
{
    struct dw1000_probe_tx_result result = { 0 };
    const uint32_t lead_us = p->lead_us;
    struct sampler s;
    uint32_t tx_before, rx_before, consumed_before;
    long     i;

    /* Refused before the SETUP line: a refused run emits nothing. */
    result.refusal = interval_valid(interval_ms)
                   ? tx_refusal(dw, gap_us, jitter_us, p,
                                &result.stress_step_us)
                   : DW1000_PROBE_TX_REFUSED_INTERVAL;
    if (result.refusal != DW1000_PROBE_TX_REFUSED_NONE) {
        result.failed = true;
        return result;
    }

    /* The callbacks re-arm for this run alone, and are told so on every
     * path out of it below. */
    _dw1000_probe_rearm_set(p->io == DW1000_PROBE_IO_REARM);

    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_TX, node_name,
                            lead_us != 0 ? DW1000_PROBE_SEND_DELAYED
                                         : DW1000_PROBE_SEND_IMMEDIATE,
                            false);
    _dw1000_probe_events_start(dw);

    /* The receiver off, and kept off: this role heats the far end. */
    dw1000_txrx_off(dw);
    tx_before       = _dw1000_probe_tx_count();
    rx_before       = _dw1000_probe_rx_count();
    consumed_before = dw1000_tx_get_consumed(dw);
#if DW1000_WITH_EXTENDED_SEND
    if (lead_us != 0)
        dw1000_tx_reset_late_counters(dw);
#endif

    sampler_start(&s, dw, interval_ms, DW1000_PROBE_ROLE_TX,
                  node_name, emit_line);

    /* Listening from now on: under keep-on the driver puts the receiver
     * back up after every frame and every completion, and each send
     * idles it before anything it writes, so before the read that
     * dates it. A receiver that does not start fails the run, nothing
     * sent. */
    if (p->io && dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) < 0) {
        if (p->cpu_busy_us != 0)
            stress_stop();
        result.failed  = true;
        result.refusal = DW1000_PROBE_TX_REFUSED_IO_START;
        sampler_end(&s);
        _dw1000_probe_rearm_set(false);
        return result;
    }

    /* A fixed threshold, not a collision test: a frame that comes to its
     * send later than this after its slot is still pending when the next
     * comes to its own slot on time, the send returning about the lead
     * and the airtime before the frame is over. Under a jitter the next
     * slot may come early or late, so a frame below it may collide too,
     * and one above it may not. */
    const uint32_t air_us  = tx_frame_air_us(dw);
    const uint32_t busy_us = lead_us + air_us;
    result.behind_slack_us = gap_us > busy_us ? gap_us - busy_us : 0;

    /* Paced on an ABSOLUTE schedule, frame i at the start plus i gaps,
     * never "send, then sleep the gap". A send takes a moment of its own,
     * different on every host, so relative pacing gives two transmitters
     * periods a fraction of a millisecond apart, and they drift into each
     * other within a few dozen frames: DW1000.md, "Two bursts paced from
     * the end of each send drift into each other". A frame whose slot has
     * already passed goes at once, and the next keeps its own slot:
     * lateness is not carried forward. The jitter moves a frame within
     * its slot, never the slots. */
    dw1000_time_t t0    = dw1000_now();
    uint32_t      state = (uint32_t)t0 | 1u;

    for (i = 0; i < count; i++) {
        const uint32_t offset =
            jitter_us ? solo_random(&state) % jitter_us : 0;

        /* Waited through the sampler, so a gap longer than the sampling
         * interval does not suspend the sampling. */
        const dw1000_time_t slot = t0 + (dw1000_time_t)i * gap_us + offset;
        sampler_wait_until(&s, slot, true);

        result.attempted++;

        /* Dated just before the send, so a stall of the host in the wake
         * from the wait, or in the pass that ended it, is counted. */
        const dw1000_time_t at     = dw1000_now();
        const uint64_t      behind = at > slot ? at - slot : 0;
        if (behind > result.behind_slack_us)
            result.behind++;
        if (behind > result.behind_max_us)
            result.behind_max_us =
                behind < UINT32_MAX ? (uint32_t)behind : UINT32_MAX;

        /* Every attempt lands in exactly one of the four. The
         * completions the send itself takes over are counted apart from
         * those a receiver start takes over (the re-arm's), so that a
         * run tells the two apart. */
        const uint32_t consumed_at = dw1000_tx_get_consumed(dw);
        const int      sent        = tx_send(dw, lead_us);
        result.consumed_in_send += dw1000_tx_get_consumed(dw) - consumed_at;
        switch (sent) {
        case 0:
            result.started++;
            s.send_over = at + tx_retry_us(lead_us) + air_us;
            break;
#if DW1000_WITH_EXTENDED_SEND
        case DW1000_TX_ERR_TOO_LATE:
            result.late++;
            /* The send idled the receiver, and no completion is coming
             * to re-arm it. A refusal here is mended by the next
             * completion, which re-arms as well. */
            if (p->io == DW1000_PROBE_IO_REARM)
                (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
            break;
#endif
        case DW1000_TX_ERR_BUSY:      result.busy++;    break;
        default:                      result.refused++; break;
        }

        sampler_after_send(&s);
    }

    /* The last completions, before the closing sample and the count: the
     * last frame may wait out its retry lead before its airtime. A
     * completion the next send took over is counted apart: it is not
     * coming, and is not missing. */
    const dw1000_time_t deadline = dw1000_now() + tx_retry_us(lead_us) +
                                   air_us + SOLO_TX_SETTLE_US;
    for (;;) {
        result.completed = _dw1000_probe_tx_count() - tx_before;
        result.consumed  = dw1000_tx_get_consumed(dw) - consumed_before;
        if (result.completed + result.consumed >= result.started ||
            dw1000_now() >= deadline)
            break;
        _dw1000_probe_events_wait(dw, deadline);
    }

    /* The receiver stopped before the stress is joined, so that nothing
     * heard while the stress winds down is counted. */
    if (p->io) {
        _dw1000_probe_events_poll(dw);
        dw1000_txrx_off(dw);
        result.received = _dw1000_probe_rx_count() - rx_before;
    }
    if (p->cpu_busy_us != 0)
        result.stress_missed = stress_stop();

    sampler_end(&s);
    _dw1000_probe_rearm_set(false);
    return result;
}

uint32_t
dw1000_probe_tx_jitter_max_us(dw1000_t *dw, uint32_t gap_us)
{
    const uint32_t air_us = tx_frame_air_us(dw);

    return (gap_us > air_us) ? gap_us - air_us : 0;
}

struct dw1000_probe_tx_result
dw1000_probe_tx_run(dw1000_t *dw, long count, uint32_t gap_us,
                    uint32_t jitter_us,
                    uint32_t interval_ms, const char *node_name,
                    void (*emit_line)(const char *line))
{
    static const struct dw1000_probe_tx_delayed_params now = { 0 };

    return tx_run(dw, count, gap_us, jitter_us, &now, interval_ms,
                  node_name, emit_line);
}

#if DW1000_WITH_EXTENDED_SEND
struct dw1000_probe_tx_result
dw1000_probe_tx_delayed_run(dw1000_t *dw, long count, uint32_t gap_us,
                            const struct dw1000_probe_tx_delayed_params *p,
                            uint32_t interval_ms, const char *node_name,
                            void (*emit_line)(const char *line))
{
    return tx_run(dw, count, gap_us, 0, p, interval_ms, node_name,
                  emit_line);
}
#endif


/*======================================================================*/
/* rx                                                                   */
/*======================================================================*/

/* One body for both rx entry points: @p settle NULL is a timed run of
 * @p seconds, sampled every @p interval_ms; otherwise the rule decides
 * the end and the sampling interval. */
static struct dw1000_probe_rx_result
rx_run(dw1000_t *dw, uint32_t seconds, uint32_t interval_ms,
       const struct dw1000_probe_settle_params *settle,
       const char *node_name, void (*emit_line)(const char *line))
{
    struct dw1000_probe_rx_result result;
    struct dw1000_probe_settle rule;
    struct sampler s;
    uint32_t rx_before, err_before, ovrr_before, seen;
    bool     rearm = !dw->config->dblbuff;
    int      rc;

    memset(&result, 0, sizeof(result));
    result.settle = DW1000_PROBE_SETTLE_SAMPLING;
    if (settle != NULL)
        interval_ms = settle->interval_ms;

    /* Refused before the SETUP line: a refused run emits nothing. */
    if (!interval_valid(interval_ms)) {
        result.failed = true;
        return result;
    }

    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_RX, node_name,
                            DW1000_PROBE_SEND_NONE, false);
    _dw1000_probe_events_start(dw);

    if (settle != NULL)
        dw1000_probe_settle_start(&rule, settle);

    sampler_start(&s, dw, interval_ms, DW1000_PROBE_ROLE_RX,
                  node_name, emit_line);

    /* From IDLE, with no chip-side timeout: the listening is bounded by
     * this loop's clock, not by the chip's 16-bit microsecond field. */
    rx_before  = _dw1000_probe_rx_count();
    err_before = _dw1000_probe_rx_error_count();
    ovrr_before = _dw1000_probe_rx_ovrr_count();
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);

    if (rc < 0) {
        result.failed = true;
        sampler_end(&s);
        return result;
    }

    seen = rx_before;
    /* From the receiver's start, not from the opening sample before it:
     * the listening is what the seconds are for. The sampling slots move
     * with it, or the last slot would fall just before the end and print
     * the same elapsed time as the closing sample. */
    const dw1000_time_t listen_from = dw1000_now();
    dw1000_time_t end = listen_from + (dw1000_time_t)seconds * 1000000u;
    s.next += listen_from - s.start;

    for (;;) {
        dw1000_time_t at;
        int16_t  temp;
        uint16_t vbat;

        /* The end first, for the reason sampler_wait_until() gives. */
        if (settle == NULL && dw1000_now() >= end)
            break;

        /* Single buffered, the receiver is re-armed here after every
         * frame (see dw1000_probe_rx_run() in solo.h), right after the
         * pass that took it. */
        if (rearm) {
            uint32_t now_seen = _dw1000_probe_rx_count();
            if (now_seen != seen) {
                seen = now_seen;
                dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
            }
        }

        if (sampler_due(&s, &at, &temp, &vbat)) {
            if (settle == NULL) {
                sample_emit(&s, at, temp, vbat);
            } else if (dw1000_probe_settle_feed(&rule, temp)
                       != DW1000_PROBE_SETTLE_SAMPLING) {
                char line[DW1000_PROBE_RECORD_MAX];

                dw1000_probe_settle_format(line, sizeof(line), &rule,
                                           elapsed_ds(&s, at), &s.origin);
                emit_line(line);
                s.lines++;
                result.settle = rule.state;
                if (rule.state == DW1000_PROBE_SETTLE_SETTLED ||
                    rule.state == DW1000_PROBE_SETTLE_GAVE_UP)
                    break;
            }
        }
        dw1000_time_t until = sampler_wake(&s, dw1000_now());
        if (settle == NULL && end < until)
            until = end;
        _dw1000_probe_events_wait(dw, until);
    }

    /* Stop listening, then count: a frame delivered after this is not
     * this run's. */
    _dw1000_probe_events_poll(dw);
    dw1000_txrx_off(dw);
    result.received = _dw1000_probe_rx_count()       - rx_before;
    result.rejected = _dw1000_probe_rx_error_count() - err_before;
    result.overruns = _dw1000_probe_rx_ovrr_count() - ovrr_before;

    result.elapsed_ds = (uint32_t)((dw1000_now() - listen_from) / 100000u);
    sampler_end(&s);
    return result;
}

struct dw1000_probe_rx_result
dw1000_probe_rx_run(dw1000_t *dw, uint32_t seconds, uint32_t interval_ms,
                    const char *node_name,
                    void (*emit_line)(const char *line))
{
    return rx_run(dw, seconds, interval_ms, NULL, node_name, emit_line);
}

struct dw1000_probe_rx_result
dw1000_probe_rx_settle_run(dw1000_t *dw,
                           const struct dw1000_probe_settle_params *params,
                           const char *node_name,
                           void (*emit_line)(const char *line))
{
    return rx_run(dw, 0, params->interval_ms, params, node_name, emit_line);
}


/*======================================================================*/
/* temperature                                                          */
/*======================================================================*/

struct dw1000_probe_temperature_result
dw1000_probe_temperature_run(dw1000_t *dw, uint32_t seconds,
                             uint32_t interval_ms, const char *node_name,
                             void (*emit_line)(const char *line))
{
    struct dw1000_probe_temperature_result result = { 0 };
    struct sampler s;

    /* Refused before the SETUP line: a refused run emits nothing. */
    if (!interval_valid(interval_ms)) {
        result.failed = true;
        return result;
    }

    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_TEMPERATURE, node_name,
                            DW1000_PROBE_SEND_NONE, false);
    _dw1000_probe_events_start(dw);

    /* Radio stopped: this is the baseline, and the cooling curve. */
    dw1000_txrx_off(dw);

    sampler_start(&s, dw, interval_ms, DW1000_PROBE_ROLE_TEMPERATURE,
                  node_name, emit_line);

    if (seconds > 0) {
        sampler_wait_until(&s, s.start +
                           (dw1000_time_t)seconds * 1000000u, false);
        sampler_end(&s);
    }

    result.samples = s.lines;
    return result;
}


/*======================================================================*/
/* What the node is                                                     */
/*======================================================================*/

size_t
dw1000_probe_info_format(char *buf, size_t len, const dw1000_t *dw)
{
    return (size_t)snprintf(buf, len,
        "--< Chip >--------------\n"
        "Device id       : 0x%08lx\n"
        "Chip id (OTP)   : 0x%08lx\n"
        "Lot id  (OTP)   : 0x%08lx\n"
        "OTP revision    : %u\n"
        "XTAL trim       : 0x%02x\n"
        "--< OTP calibration references >--\n"
        "Vbat @ 3.3V     : %u\n"
        "Vbat @ 3.7V     : %u\n"
        "Temp @ 23C      : %u\n"
        "Temp @ ant. cal.: %u\n"
        "--< Driver >------------\n"
        "Version         : %s",
        (unsigned long)dw->id.device,
        (unsigned long)dw->id.chip,
        (unsigned long)dw->id.lot,
        (unsigned)dw->otp_rev,
        (unsigned)dw->xtrim,
        (unsigned)dw->ref_vbat_33,
        (unsigned)dw->ref_vbat_37,
        (unsigned)dw->ref_temp_23,
        (unsigned)dw->ref_temp_ant,
        DW1000_VERSION_FULL);
}

size_t
dw1000_probe_power_format(char *buf, size_t len, dw1000_t *dw)
{
    uint32_t reg;
    uint8_t  half_db;
    unsigned tenths;
    char     level[16];

    reg = dw1000_tx_get_power(dw);

    half_db = dw1000_tx_power_to_05db(reg);
    tenths  = half_db * 5u;
    if (half_db == UINT8_MAX)
        snprintf(level, sizeof level, "off");
    else
        snprintf(level, sizeof level, "%u.%u dB", tenths / 10, tenths % 10);
    return (size_t)snprintf(buf, len,
        "TX power: %s (applied, read back from chip; TX_POWER=0x%08lx)",
        level, (unsigned long)reg);
}
