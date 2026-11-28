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
 * WHERE THESE CAME FROM. All three were written as shell commands in the
 * Zephyr application (zephyr-redskin/probe/src/shell.c, `probe tx`,
 * `probe rx`, `probe temp`), so the Raspberry Pi application did not
 * have them, and "the same instrument on both platforms" was true of the
 * exchange alone. They are mechanism by probe/DESIGN.md's split line, so
 * they moved here, and the two shells are left choosing values. Three
 * things changed on the way, each stated where it lives below: tx paces
 * its frames on an absolute schedule rather than from the end of each
 * send; a sample that falls due late is taken once rather than once per
 * interval it missed (the shell version emitted several identical-time
 * lines); and a gap between frames longer than the sampling interval no
 * longer suspends the sampling.
 *
 * Counting is the capture's (exchange.c, read through capture.h): a
 * role snapshots the monotonic counts when it starts and takes the
 * difference when it ends, so nothing is reset and no role can disturb
 * another's account.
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

/* How often a role's loop wakes to look at the clock, double buffered:
 * sampling is all it watches, and a sample owed is taken at most this
 * late. */
#define SOLO_TICK_US        50000U

/* How soon a sample put off by a pending send is tried again: a delayed
 * send is over within its lead and airtime, a fraction of a millisecond
 * at the probe's radio, and a later try would land on the next send. */
#define SOLO_DEFER_US       100U

/* Single buffered, the rx role re-arms the receiver itself after every
 * frame (see dw1000_probe_rx_run() in solo.h), so its loop turns at the
 * exchange's own frame-watching rate: the receiver is off for at most
 * this long per frame. */
#define SOLO_TICK_REARM_US    500U

/* After the tx role's last frame, how long its completions get to be
 * reported. A frame this short is on the air well under a millisecond,
 * so this is slack for the event thread, not a measured bound. */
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
};

size_t
dw1000_probe_sampled_lines(uint32_t seconds, uint32_t interval_ms)
{
    return (size_t)((uint64_t)seconds * 1000u / interval_ms) + 2;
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
            dw1000_sleep(2000);
        dw1000_bus_lock();
        if (dw1000_tx_is_pending(dw))
            dw1000_process_events(dw);
        read = dw1000_read_temp_vbat(dw, temp, vbat);
        dw1000_bus_unlock();
    }
    return read;
}

/* A reading, unless a send is pending: dw1000_read_temp_vbat() writes RF
 * and calibration registers that the User Manual has the host configure
 * in IDLE only (§3.1), and a delayed send waits for its time, or is on
 * the air, until the driver has seen it over. The pending query reads
 * the driver's record, which only a sighting ends: a dropped send raises
 * no interrupt, so a last send dropped with nothing after it would put
 * the sample off for ever. A pass sights it, under the lock the event
 * thread takes for its own, its callbacks then running on this thread. */
static bool
read_die_idle(dw1000_t *dw, int16_t *temp, uint16_t *vbat)
{
    bool idle;

    dw1000_bus_lock();
    if (dw1000_tx_is_pending(dw))
        dw1000_process_events(dw);
    idle = !dw1000_tx_is_pending(dw);
    if (idle)
        dw1000_read_temp_vbat(dw, temp, vbat);
    dw1000_bus_unlock();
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

static void
sampler_end(struct sampler *s)
{
    int16_t  temp;
    uint16_t vbat;

    if (read_die(s->dw, &temp, &vbat))
        sample_emit(s, dw1000_now(), temp, vbat);
}

/* Sleep until @p deadline, emitting TEMP lines as they fall due. The
 * deadline is tested first, so that a sample falling due exactly at the
 * end of a run is left to the closing one rather than taken twice. */
static void
sampler_wait_until(struct sampler *s, dw1000_time_t deadline)
{
    for (;;) {
        dw1000_time_t now = dw1000_now();
        dw1000_time_t at;
        int16_t  temp;
        uint16_t vbat;

        if (now >= deadline)
            return;
        if (sampler_due(s, &at, &temp, &vbat)) {
            sample_emit(s, at, temp, vbat);
            now = dw1000_now();
            if (now >= deadline)
                return;
        }

        uint64_t left = deadline - now;
        uint32_t tick = s->deferred ? SOLO_DEFER_US : SOLO_TICK_US;
        dw1000_sleep(left < tick ? (uint32_t)left : tick);
    }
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
 * measure. The periods are on an absolute schedule; one overrun (the
 * host held it off) starts the next from now rather than catching up. */
static atomic_bool                stress_run;
static uint32_t                   stress_busy_us, stress_period_us;
static dw1000_thread_t  *stress_thread;

static void
stress_entry(void *arg)
{
    (void)arg;

    const uint32_t idle  = stress_period_us - stress_busy_us;
    dw1000_time_t  next  = dw1000_now();
    uint32_t       state = (uint32_t)next | 1u;

    while (atomic_load(&stress_run)) {
        const dw1000_time_t until = next + stress_busy_us;
        while (dw1000_now() < until)
            ;                                       /* the load itself */

        /* idle / 2 + [0, idle]: from half to one and a half times */
        next += stress_busy_us + idle / 2 +
                (idle ? solo_random(&state) % (idle + 1) : 0);
        const dw1000_time_t now = dw1000_now();
        if (next > now)
            dw1000_sleep((uint32_t)(next - now));
        else
            next = now;
    }
}

static enum dw1000_probe_tx_refusal
stress_start(uint32_t busy_us, uint32_t period_us)
{
    if (busy_us == 0 || busy_us >= period_us)
        return DW1000_PROBE_TX_REFUSED_STRESS_DUTY;
    stress_busy_us   = busy_us;
    stress_period_us = period_us;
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

static void
stress_stop(void)
{
    atomic_store(&stress_run, false);
    dw1000_thread_join(stress_thread);
    stress_thread = NULL;
    dw1000_unpin();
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

    /* Past the gap less the airtime, a frame late in its slot and the
     * next early in its own overlap, and the second is refused. */
    if (jitter_us > dw1000_probe_tx_jitter_max_us(dw, gap_us)) {
        result.failed  = true;
        result.refusal = DW1000_PROBE_TX_REFUSED_JITTER;
        return result;
    }

    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_TX, node_name);

    /* The receiver off, and kept off: this role heats the far end. */
    dw1000_bus_lock();
    dw1000_txrx_off(dw);
    tx_before       = _dw1000_probe_tx_count();
    rx_before       = _dw1000_probe_rx_count();
    consumed_before = dw1000_tx_get_consumed(dw);
#if DW1000_WITH_EXTENDED_SEND
    if (lead_us != 0)
        dw1000_tx_reset_late_counters(dw);
#endif
    dw1000_bus_unlock();

    /* Listening between the sends the driver's way wants its keep-on:
     * without it a receiver started over a send comes back for one frame
     * only, and the load would be one frame per send whatever the peer
     * sends. The stacks' way wants it off, or it is not their way. Either
     * mismatch is refused rather than run under a load it does not apply. */
    if ((p->io == DW1000_PROBE_IO_KEEP  && !dw->config->rx_keep_on) ||
        (p->io == DW1000_PROBE_IO_REARM &&  dw->config->rx_keep_on)) {
        result.failed  = true;
        result.refusal = (p->io == DW1000_PROBE_IO_KEEP)
                       ? DW1000_PROBE_TX_REFUSED_IO_KEEP
                       : DW1000_PROBE_TX_REFUSED_IO_REARM;
        return result;
    }

    /* The stress before the first sample, so that every frame runs
     * under it; refused, nothing is sent. */
    if (p->cpu_busy_us != 0) {
        result.refusal = stress_start(p->cpu_busy_us, p->cpu_period_us);
        if (result.refusal != DW1000_PROBE_TX_REFUSED_NONE) {
            result.failed = true;
            return result;
        }
    }

    sampler_start(&s, dw, interval_ms, DW1000_PROBE_ROLE_TX,
                  node_name, emit_line);

    /* Listening from now on: under keep-on the driver puts the receiver
     * back up after every frame and every completion, and each send
     * idles it before anything it writes, so before the read that
     * dates it. */
    if (p->io) {
        dw1000_bus_lock();
        dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
        dw1000_bus_unlock();
    }

    /* A frame that comes to its send later than this after its slot is
     * still pending when the next comes to its own on time: the send
     * returns about the lead and the airtime before the frame is over.
     * A jitter can bring the next one early in its slot, and a frame
     * less late than this collides as well. */
    const uint32_t busy_us = lead_us + tx_frame_air_us(dw);
    result.behind_slack_us = gap_us > busy_us ? gap_us - busy_us : 0;

    /* Paced on an ABSOLUTE schedule, frame i at the start plus i gaps,
     * never "send, then sleep the gap". A send takes a moment of its own,
     * different on every host, so relative pacing gives two transmitters
     * periods a fraction of a millisecond apart, and they drift into each
     * other within a few dozen frames: DW1000.md, "Two bursts paced from
     * the end of each send drift into each other". The shell version of
     * this role paced relatively, and PROPAGATE.md carried it as owed. A
     * frame whose slot has already passed goes at once, and the next
     * keeps its own slot: lateness is not carried forward. The jitter
     * moves a frame within its slot, never the slots. */
    dw1000_time_t t0    = dw1000_now();
    uint32_t      state = (uint32_t)t0 | 1u;

    for (i = 0; i < count; i++) {
        const uint32_t offset =
            jitter_us ? solo_random(&state) % jitter_us : 0;
        int rc;

        /* Slept through the sampler, so a gap longer than the sampling
         * interval does not suspend the sampling. */
        const dw1000_time_t slot = t0 + (dw1000_time_t)i * gap_us + offset;
        sampler_wait_until(&s, slot);

        result.attempted++;

        /* One frame, one hold of the bus, so the event thread reports
         * completions as they happen rather than at the end. */
        dw1000_bus_lock();

        /* Dated with the bus held, so a stall of the host in the wake
         * from the sleep or in the wait for the bus is counted. */
        const dw1000_time_t at     = dw1000_now();
        const uint64_t      behind = at > slot ? at - slot : 0;
        if (behind > result.behind_slack_us)
            result.behind++;
        if (behind > result.behind_max_us)
            result.behind_max_us =
                behind < UINT32_MAX ? (uint32_t)behind : UINT32_MAX;
#if DW1000_WITH_EXTENDED_SEND
        if (lead_us != 0) {
            /* A copy: the send writes the timestamp into the frame. */
            uint8_t frame[sizeof(tx_payload)];
            memcpy(frame, tx_payload, sizeof(frame));

            const uint32_t lead =
                (uint32_t)DW1000_USEC_TO_CLOCK((uint64_t)lead_us);
            rc = dw1000_tx_extended_send(dw, frame, sizeof(frame),
                         SOLO_TX_DELAYED_MODE, (size_t)0, lead,
                         dw1000_tx_retry_lead(lead));
        } else
#endif
        {
            dw1000_tx_write_frame_data(dw, tx_payload, sizeof(tx_payload), 0);
            dw1000_tx_fctrl(dw, sizeof(tx_payload) + DW1000_CRC_LENGTH, 0,
                            DW1000_TX_IMMEDIATE);
            rc = dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
        }
        dw1000_bus_unlock();

        /* Every attempt lands in exactly one of the four. */
        switch (rc) {
        case 0:                       result.started++; break;
#if DW1000_WITH_EXTENDED_SEND
        case DW1000_TX_ERR_TOO_LATE:  result.late++;    break;
#endif
        case DW1000_TX_ERR_BUSY:      result.busy++;    break;
        default:                      result.refused++; break;
        }
    }

    /* The last completions, before the closing sample and the count. A
     * completion the next send took over is counted apart: it is not
     * coming, and is not missing. */
    dw1000_time_t deadline = dw1000_now() + SOLO_TX_SETTLE_US;
    for (;;) {
        uint32_t done, taken;

        dw1000_bus_lock();
        done  = _dw1000_probe_tx_count() - tx_before;
        taken = dw1000_tx_get_consumed(dw) - consumed_before;
        dw1000_bus_unlock();

        result.completed = done;
        result.consumed  = taken;
        if (done + taken >= result.started || dw1000_now() >= deadline)
            break;
        dw1000_sleep(1000);
    }

    if (p->cpu_busy_us != 0)
        stress_stop();
    if (p->io) {
        dw1000_bus_lock();
        dw1000_txrx_off(dw);
        result.received = _dw1000_probe_rx_count() - rx_before;
        dw1000_bus_unlock();
    }

    sampler_end(&s);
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
    uint32_t rx_before, err_before, seen;
    bool     rearm = !dw->config->dblbuff;
    uint32_t tick  = rearm ? SOLO_TICK_REARM_US : SOLO_TICK_US;
    int      rc;

    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_RX, node_name);

    memset(&result, 0, sizeof(result));
    result.settle = DW1000_PROBE_SETTLE_SAMPLING;
    if (settle != NULL) {
        dw1000_probe_settle_start(&rule, settle);
        interval_ms = settle->interval_ms;
    }

    sampler_start(&s, dw, interval_ms, DW1000_PROBE_ROLE_RX,
                  node_name, emit_line);

    /* From IDLE, with no chip-side timeout: the listening is bounded by
     * this loop's clock, not by the chip's 16-bit microsecond field. */
    dw1000_bus_lock();
    rx_before  = _dw1000_probe_rx_count();
    err_before = _dw1000_probe_rx_error_count();
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    dw1000_bus_unlock();

    if (rc < 0) {
        result.failed = true;
        sampler_end(&s);
        return result;
    }

    seen = rx_before;
    dw1000_time_t end = s.start + (dw1000_time_t)seconds * 1000000u;

    for (;;) {
        dw1000_time_t at;
        int16_t  temp;
        uint16_t vbat;

        /* The end first, for the reason sampler_wait_until() gives. */
        if (settle == NULL && dw1000_now() >= end)
            break;

        if (rearm) {
            dw1000_bus_lock();
            uint32_t now_seen = _dw1000_probe_rx_count();
            if (now_seen != seen) {
                seen = now_seen;
                dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
            }
            dw1000_bus_unlock();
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
        dw1000_sleep(tick);
    }

    /* Stop listening, then count: a frame delivered after this is not
     * this run's. */
    dw1000_bus_lock();
    dw1000_txrx_off(dw);
    result.received = _dw1000_probe_rx_count()       - rx_before;
    result.rejected = _dw1000_probe_rx_error_count() - err_before;
    dw1000_bus_unlock();

    result.elapsed_ds = elapsed_ds(&s, dw1000_now());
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
    struct dw1000_probe_temperature_result result;
    struct sampler s;

    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_TEMPERATURE, node_name);

    /* Radio stopped: this is the baseline, and the cooling curve. */
    dw1000_bus_lock();
    dw1000_txrx_off(dw);
    dw1000_bus_unlock();

    sampler_start(&s, dw, interval_ms, DW1000_PROBE_ROLE_TEMPERATURE,
                  node_name, emit_line);

    if (seconds > 0) {
        sampler_wait_until(&s, s.start +
                           (dw1000_time_t)seconds * 1000000u);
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
    unsigned tenths;

    dw1000_bus_lock();
    reg = dw1000_tx_get_power(dw);
    dw1000_bus_unlock();

    tenths = dw1000_tx_power_to_05db(reg) * 5u;
    return (size_t)snprintf(buf, len,
        "TX power: %u.%u dB (applied, read back from chip; TX_POWER=0x%08lx)",
        tenths / 10, tenths % 10, (unsigned long)reg);
}
