/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The roles a node runs on its own (tx, dsend, rx, temperature), and what it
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

#include <inttypes.h>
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
#include "random.h"
#include "run_impl.h"
#include "stress.h"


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

/* tx --io: past a read's millisecond with the receiver down, the room it
 * needs before the next slot: the read's SPI and the receiver's start. */
#define SOLO_IO_GUARD_US    400U

/* After the tx role's last frame has had its retry lead and its
 * airtime, how long its completions get to be reported: slack for the
 * host to take the last interrupt, not a measured bound. */
#define SOLO_TX_SETTLE_US  100000U

/* Content does not matter, only that a frame goes out: eight bytes and
 * the two of CRC the chip appends. Not const, because
 * dw1000_tx_write_frame_data() takes a non-const buffer. */
static uint8_t tx_payload[8] = { 'P', 'R', 'O', 'B', 'E', 'T', 'X', '!' };

#if DW1000_WITH_EXTENDED_SEND
/* The dsend role's send: its 40-bit timestamp over the first five bytes
 * of the frame, the lead and the retry its own. */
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
    bool                        rx;         /* the rx role: its lines
                                               carry the run's progress */
    bool                        restart;    /* the receiver listens
                                               through the run: a read
                                               takes it down and starts
                                               it again               */
    bool                        after_send; /* a sample due is taken
                                               after a send alone      */
    dw1000_time_t               down_since; /* the receiver down since,
                                               for the read (capture.h) */
    struct dw1000_probe_rx_progress rx_base;  /* the counts at its start */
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

/* One reading through _dw1000_probe_die_read(): the chip IDLE, a
 * millisecond after the receiver stopped, the receiver taken down for it
 * and, under @p restart, started again. */
static bool
sampler_read(struct sampler *s, bool restart, int16_t *temp, uint16_t *vbat)
{
    struct dw1000_probe_die die;

    if (!_dw1000_probe_die_read(s->dw, s->down_since, restart, &die))
        return false;
    *temp = die.temp;
    *vbat = die.vbat;
    return true;
}

/* The opening and closing readings, outside the sends. A send can still
 * read as pending there, the last one dropped and never sighted since:
 * a pass sights it, and the dropped-send check wants two sightings an
 * airtime and a millisecond apart, so a few passes 2 ms apart settle it.
 * False when the read was still refused; the outputs are then as they
 * were. */
static bool
read_die(struct sampler *s, bool restart, int16_t *temp, uint16_t *vbat)
{
    bool read = false;

    for (int i = 0 ; i < 4 && !read ; i++) {
        if (i > 0)
            _dw1000_probe_events_sleep(s->dw, dw1000_now() + 2000);
        read = sampler_read(s, restart, temp, vbat);
    }
    return read;
}

/* A reading, unless a send is pending: the read refuses while a delayed
 * send waits for its time, or is on the air, until the driver has seen
 * it over. The pending query reads the driver's record, which only a
 * sighting ends: a dropped send raises no interrupt, so a last send
 * dropped with nothing after it would put the sample off for ever. A
 * pass sights it. @p read says whether a reading was taken: the driver
 * refuses a failed SAR read or SPI transfer, and the outputs are then as
 * they were. */
static bool
read_die_idle(struct sampler *s, int16_t *temp, uint16_t *vbat, bool *read)
{
    bool idle;

    if (dw1000_tx_is_pending(s->dw))
        _dw1000_probe_events_pass(s->dw);
    idle = !dw1000_tx_is_pending(s->dw);
    *read = idle && sampler_read(s, s->restart, temp, vbat);
    return idle;
}

/* The driver's dw->state, as the rx role's TEMP lines name it. */
static const char *
driver_state_name(uint8_t state)
{
    switch (state) {
    case DW1000_STATE_IDLE:   return "idle";
    case DW1000_STATE_RX:     return "rx";
    case DW1000_STATE_RX_W4R: return "rx_w4r";
    case DW1000_STATE_TX:     return "tx";
    case DW1000_STATE_TX_W4R: return "tx_w4r";
    default:                  return "?";
    }
}

static void
sample_emit(struct sampler *s, dw1000_time_t now,
            int16_t temp, uint16_t vbat)
{
    char line[DW1000_PROBE_RECORD_MAX];

    if (s->rx) {
        /* Counts, the driver's state and the chip's, read as the line is
         * made: a stalled receiver shows flat counts, and which of the
         * two still says receiving; the event flags and buffer pointers
         * say how it came to stop. Both reads are side-effect free. */
        struct dw1000_probe_rx_progress p = {
            .frames    = _dw1000_probe_rx_count()       - s->rx_base.frames,
            .rejected  = _dw1000_probe_rx_error_count() - s->rx_base.rejected,
            .overruns  = _dw1000_probe_rx_ovrr_count()  - s->rx_base.overruns,
            .state     = driver_state_name(s->dw->state),
            .sys_state = _dw1000_reg_read32(s->dw, DW1000_REG_SYS_STATE,
                                            DW1000_OFF_NONE),
            .sys_status = _dw1000_reg_read32(s->dw, DW1000_REG_SYS_STATUS,
                                             DW1000_OFF_NONE),
        };
        dw1000_probe_temp_rx_format(line, sizeof(line), elapsed_ds(s, now),
                                    temp, vbat, &p, &s->origin);
    } else {
        dw1000_probe_temp_format(line, sizeof(line), elapsed_ds(s, now),
                                 temp, vbat, &s->origin);
    }
    s->emit_line(line);
    s->lines++;
}

/* Takes and emits the opening sample, at elapsed 0. @p rx_base, for the
 * rx role only (NULL otherwise), holds the reception counts at the run's
 * start, from which its lines count. With @p restart the receiver
 * listens through the run, and each read takes it down and starts it
 * again; without, it stays down from the opening read on, so that the
 * reads after it wait for nothing. */
static void
sampler_start(struct sampler *s, dw1000_t *dw, uint32_t interval_ms,
              dw1000_probe_role_t role, const char *node_name,
              const struct dw1000_probe_rx_progress *rx_base, bool restart,
              void (*emit_line)(const char *line))
{
    int16_t  temp;
    uint16_t vbat;

    s->dw          = dw;
    s->interval_us = interval_ms * 1000u;
    s->origin.node = node_name;
    s->origin.role = role;
    s->origin.run  = _dw1000_probe_run_id();
    s->emit_line   = emit_line;
    s->lines       = 0;
    s->deferred    = false;
    s->send_over   = 0;
    s->passed      = 0;
    s->rx          = rx_base != NULL;
    s->restart     = restart;
    s->after_send  = false;
    s->down_since  = DW1000_PROBE_DIE_DOWN_UNKNOWN;
    if (rx_base != NULL)
        s->rx_base = *rx_base;

    const bool read = read_die(s, restart, &temp, &vbat);
    if (!restart)
        s->down_since = 0;
    s->start = dw1000_now();
    s->next  = s->start + s->interval_us;
    if (read)
        sample_emit(s, s->start, temp, vbat);
}

/* A reading if one is due, not emitted: the caller decides whether it
 * becomes a TEMP line or feeds the settle rule. One reading however many
 * intervals have passed, so that every line's elapsed time is when it was
 * read; the intervals it missed are skipped, not made up. A sample due
 * while a send is pending is put off (s->deferred), still due. A read
 * the driver refuses is no reading: its interval is skipped, as a missed
 * one is, rather than retried at once. */
static bool
sampler_due(struct sampler *s, dw1000_time_t *at,
            int16_t *temp, uint16_t *vbat)
{
    dw1000_time_t now = dw1000_now();
    bool          read;

    s->deferred = false;
    if (now < s->next)
        return false;

    if (!read_die_idle(s, temp, vbat, &read)) {
        s->deferred = true;
        return false;
    }
    *at = now;
    do {
        s->next += s->interval_us;
    } while (s->next <= now);
    return read;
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

/* Whether the settle rule's verdict changed, at @p at: a window closed
 * by a reading, or the give-up time passed by the clock with the rule
 * still open, readings refused or missed. Without the clock, a run
 * whose every read is refused would never end. */
static bool
settle_closed(struct sampler *s, const struct dw1000_probe_settle_params *p,
              struct dw1000_probe_settle *rule, dw1000_time_t *at,
              int16_t *temp, uint16_t *vbat)
{
    if (sampler_due(s, at, temp, vbat) &&
        dw1000_probe_settle_feed(rule, *temp) != DW1000_PROBE_SETTLE_SAMPLING)
        return true;

    const dw1000_time_t now = dw1000_now();

    if (now - s->start < (dw1000_time_t)p->give_up_s * 1000000u)
        return false;
    *at = now;
    dw1000_probe_settle_give_up(rule);
    return true;
}

static void
sampler_end(struct sampler *s)
{
    int16_t  temp;
    uint16_t vbat;

    if (read_die(s, s->restart, &temp, &vbat))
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
        if (!s->after_send && sampler_due(s, &at, &temp, &vbat)) {
            sample_emit(s, at, temp, vbat);
            now = dw1000_now();
            if (now >= deadline)
                return;
        }

        dw1000_time_t until = s->after_send ? deadline
                                            : sampler_wake(s, now);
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
 * wait.
 *
 * Under s->after_send (tx --io) this is the one place a due sample is
 * taken, and only when the read, its millisecond with the receiver down
 * and SOLO_IO_GUARD_US more end before @p next_slot, the earliest the
 * next send can come: otherwise it stays due for a later send. */
static void
sampler_after_send(struct sampler *s, dw1000_time_t next_slot)
{
    dw1000_time_t at;
    int16_t       temp;
    uint16_t      vbat;

    if (dw1000_now() < s->next)
        return;
    if (s->after_send &&
        dw1000_now() + DW1000_PROBE_DIE_RXOFF_US + SOLO_IO_GUARD_US >
        next_slot)
        return;
    while (dw1000_tx_is_pending(s->dw) && dw1000_now() < s->send_over) {
        _dw1000_probe_events_wait(s->dw, s->send_over);
        s->passed = dw1000_now();
    }
    if (sampler_due(s, &at, &temp, &vbat))
        sample_emit(s, at, temp, vbat);
}


/*======================================================================*/
/* tx, dsend                                                            */
/*======================================================================*/

/* The tx and dsend roles' frame: tx_payload, padded with zeros after it
 * to a PSDU of @p len octets when that is longer (`--len`); the CRC the
 * chip appends is not held. */
struct tx_frame {
    uint8_t data[DW1000_PROBE_LEN_MAX - DW1000_CRC_LENGTH];
    size_t  n;
};

static void
tx_frame_make(struct tx_frame *f, uint8_t len)
{
    const size_t padded = len > DW1000_CRC_LENGTH
                        ? (size_t)len - DW1000_CRC_LENGTH : 0;

    memset(f->data, 0, sizeof(f->data));
    memcpy(f->data, tx_payload, sizeof(tx_payload));
    f->n = padded > sizeof(tx_payload) && padded <= sizeof(f->data)
         ? padded : sizeof(tx_payload);
}

/* The tx and dsend roles' frame of a PSDU length @p len (0: its own) on
 * the air, rounded up to the microsecond. */
static uint32_t
tx_frame_air_us(dw1000_t *dw, uint8_t len)
{
    struct tx_frame f;

    tx_frame_make(&f, len);

    const uint64_t ticks = dw1000_tx_get_frame_airtime(dw,
                               f.n + DW1000_CRC_LENGTH);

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

/* What refuses a tx or dsend run before anything is done: a jitter the
 * gap has no room for, a receiver policy the io load does not match, or
 * a stress the host cannot give (started otherwise, so that every frame
 * runs under it). */
static enum dw1000_probe_tx_refusal
tx_refusal(dw1000_t *dw, uint32_t gap_us, uint32_t jitter_us, uint8_t len,
           const struct dw1000_probe_dsend_params *p,
           uint32_t *step_us)
{
    /* Past the gap less the airtime, a frame late in its slot and the
     * next early in its own overlap, and the second is refused. */
    if (jitter_us > dw1000_probe_tx_jitter_max_us(dw, gap_us, len))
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
        return _dw1000_probe_stress_start(p->cpu_busy_us, p->cpu_period_us,
                                          step_us);
    return DW1000_PROBE_TX_REFUSED_NONE;
}

/* @p f, at once or @p lead_us ahead. */
static int
tx_send(dw1000_t *dw, struct tx_frame *f, uint32_t lead_us)
{
#if DW1000_WITH_EXTENDED_SEND
    if (lead_us != 0) {
        /* A copy: the send writes the timestamp into the frame. */
        uint8_t frame[sizeof(f->data)];
        memcpy(frame, f->data, f->n);

        const uint32_t lead =
            (uint32_t)DW1000_USEC_TO_CLOCK((uint64_t)lead_us);
        return dw1000_tx_extended_send(dw, frame, f->n,
                     SOLO_TX_DELAYED_MODE, (size_t)0, lead,
                     dw1000_tx_retry_lead(lead));
    }
#else
    (void)lead_us;
#endif
    /* Through the send, which refuses a busy transmitter before it
     * writes: written first, the data and frame control would land
     * under a frame still on the air (Errata TX-2). */
    return dw1000_tx_send(dw, f->data, f->n, DW1000_TX_IMMEDIATE);
}

#if DW1000_WITH_PROFILING && DW1000_WITH_EXTENDED_SEND
/* Ticks to microseconds, rounded up. */
static unsigned long
lat_us(uint64_t ticks)
{
    return (unsigned long)((ticks * 1000000u + DW1000_TIME_CLOCK_HZ - 1) /
                           DW1000_TIME_CLOCK_HZ);
}

/* The sample of rank @p rank (from 1): its bucket's upper edge, never
 * above the exact maximum; the maximum itself past the last bucket. The
 * driver's own rule for its latency line (dw1000_tx_latency_format()). */
static unsigned long
lat_rank_us(const dw1000_tx_latency_t *lat, uint32_t rank)
{
    uint32_t seen = 0;

    for (size_t b = 0; b < DW1000_TX_LATENCY_BUCKETS; b++) {
        seen += lat->bucket[b];
        if (seen >= rank) {
            uint64_t edge = (uint64_t)(b + 1) << DW1000_TX_LATENCY_SHIFT;

            return lat_us(edge < lat->max ? edge : lat->max);
        }
    }
    return lat_us(lat->max);
}

/* ` <head>_p50_us= _p95_us= _p99_us= _max_us=` of @p lat: the ranks
 * ceil(p n / 100); `-` with no sample. */
static void
lat_keys(char *buf, size_t len, const char *head,
         const dw1000_tx_latency_t *lat)
{
    const uint64_t n = lat->samples;

    if (n == 0) {
        snprintf(buf, len, " %s_p50_us=- %s_p95_us=- %s_p99_us=- %s_max_us=-",
                 head, head, head, head);
        return;
    }
    snprintf(buf, len, " %s_p50_us=%lu %s_p95_us=%lu %s_p99_us=%lu"
             " %s_max_us=%lu",
             head, lat_rank_us(lat, (uint32_t)((n * 50 + 99) / 100)),
             head, lat_rank_us(lat, (uint32_t)((n * 95 + 99) / 100)),
             head, lat_rank_us(lat, (uint32_t)((n * 99 + 99) / 100)),
             head, lat_us(lat->max));
}
#endif

/* dsend's own END keys: the driver's delayed-send counters and, with
 * DW1000_WITH_PROFILING, its latency histograms' figures, `-` where the
 * build has none. Read before anything else sends. */
static void
dsend_keys(dw1000_t *dw, char *buf, size_t len)
{
#if DW1000_WITH_EXTENDED_SEND
    dw1000_tx_late_counters_t late;
    char host[96] = " lat_p50_us=- lat_p95_us=- lat_p99_us=- lat_max_us=-";
    char strt[96] = " txstrt_p50_us=- txstrt_p95_us=- txstrt_p99_us=-"
                    " txstrt_max_us=-";
    char n[16] = "-", over[16] = "-";

    dw1000_tx_get_late_counters(dw, &late);
#if DW1000_WITH_PROFILING
    dw1000_tx_latency_t lat;

    dw1000_tx_get_latency(dw, &lat);
    lat_keys(host, sizeof(host), "lat", &lat);
    snprintf(n, sizeof(n), "%" PRIu32, lat.samples);
    snprintf(over, sizeof(over), "%" PRIu32, lat.overflow);
#if DW1000_WITH_PROFILING_TXSTRT
    dw1000_tx_get_latency_to_txstrt(dw, &lat);
    lat_keys(strt, sizeof(strt), "txstrt", &lat);
#endif
#endif
    snprintf(buf, len, " sends=%" PRIu32 " late_first=%" PRIu32
             " late_retry=%" PRIu32 " lat_n=%s lat_over=%s%s%s",
             late.sends, late.late_first, late.late_retry, n, over, host,
             strt);
#else
    (void)dw;
    snprintf(buf, len, " sends=- late_first=- late_retry=- lat_n=-"
             " lat_over=- lat_p50_us=- lat_p95_us=- lat_p99_us=-"
             " lat_max_us=- txstrt_p50_us=- txstrt_p95_us=- txstrt_p99_us=-"
             " txstrt_max_us=-");
#endif
}

/* The role's END line: its counts, and whether it failed past its SETUP
 * line (a receiver for io that did not start); dsend's own keys after
 * tx's. */
static void
tx_end(dw1000_t *dw, dw1000_probe_role_t role,
       const struct dw1000_probe_tx_result *r, const char *node_name,
       void (*emit_line)(const char *line))
{
    const struct dw1000_probe_origin origin = {
        .node = node_name,
        .role = role,
        .run  = _dw1000_probe_run_id(),
    };
    char own[384] = "";

    if (role == DW1000_PROBE_ROLE_DSEND) {
        char keys[320];

        dsend_keys(dw, keys, sizeof(keys));
        snprintf(own, sizeof(own), " late=%" PRIu32 " received=%" PRIu32
                 " stress_missed=%" PRIu32 "%s", r->late, r->received,
                 r->stress_missed, keys);
    }
    _dw1000_probe_end_emit(emit_line, &origin,
        "failed=%d attempted=%" PRIu32 " started=%" PRIu32
        " busy=%" PRIu32 " refused=%" PRIu32 " completed=%" PRIu32
        " consumed=%" PRIu32 " consumed_in_send=%" PRIu32
        " behind=%" PRIu32 " behind_slack_us=%" PRIu32
        " behind_max_us=%" PRIu32 "%s",
        r->failed ? 1 : 0, r->attempted, r->started, r->busy,
        r->refused, r->completed, r->consumed, r->consumed_in_send,
        r->behind, r->behind_slack_us, r->behind_max_us, own);
}

/* One body for tx and dsend, @p role: a lead of 0 sends each frame at
 * once, anything else as a delayed send that far ahead, under the load
 * the rest of @p p asks for; @p jitter_us offsets each frame in its
 * slot. */
static struct dw1000_probe_tx_result
tx_run(dw1000_t *dw, dw1000_probe_role_t role, long count, uint32_t gap_us,
       uint32_t jitter_us, uint8_t len,
       const struct dw1000_probe_dsend_params *p,
       uint32_t interval_ms, const char *node_name,
       void (*emit_line)(const char *line))
{
    struct dw1000_probe_tx_result result = { 0 };
    const uint32_t lead_us = p->lead_us;
    struct dw1000_probe_params ran;
    struct sampler s;
    uint32_t tx_before, rx_before, consumed_before;
    long     i;

    /* Refused before the SETUP line: a refused run emits nothing. */
    result.refusal = interval_valid(interval_ms)
                   ? tx_refusal(dw, gap_us, jitter_us, len, p,
                                &result.stress_step_us)
                   : DW1000_PROBE_TX_REFUSED_INTERVAL;
    if (result.refusal != DW1000_PROBE_TX_REFUSED_NONE) {
        result.failed = true;
        return result;
    }

    /* The callbacks re-arm for this run alone, and are told so on every
     * path out of it below. */
    _dw1000_probe_rearm_set(p->io == DW1000_PROBE_IO_REARM);

    _dw1000_probe_params_for(&ran, dw, role);
    ran.count       = count;
    ran.gap_us      = gap_us;
    ran.jitter_us   = jitter_us;
    ran.len         = len;
    ran.dsend       = *p;
    ran.interval_ms = interval_ms;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            lead_us != 0 ? DW1000_PROBE_SEND_DELAYED
                                         : DW1000_PROBE_SEND_IMMEDIATE,
                            false, len);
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

    /* Listening from now on: under keep-on the driver puts the receiver
     * back up after every frame and every completion, and each send
     * idles it before anything it writes, so before the read that
     * dates it. A receiver that does not start fails the run, nothing
     * sent, and no sample taken. Under io each sample takes the
     * receiver down for its read, a millisecond after the stop, and
     * starts it again: the opening one after the start, the others
     * after a send far enough from the next slot (sampler_after_send()). */
    if (p->io) {
        if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) < 0) {
            if (p->cpu_busy_us != 0)
                _dw1000_probe_stress_stop();
            result.failed  = true;
            result.refusal = DW1000_PROBE_TX_REFUSED_IO_START;
            _dw1000_probe_rearm_set(false);
            tx_end(dw, role, &result, node_name, emit_line);
            return result;
        }
    }
    sampler_start(&s, dw, interval_ms, role, node_name, NULL, p->io != 0,
                  emit_line);
    s.after_send = p->io != 0;

    /* A fixed threshold, not a collision test: a frame that comes to its
     * send later than this after its slot is still pending when the next
     * comes to its own slot on time, the send returning about the lead
     * and the airtime before the frame is over. Under a jitter the next
     * slot may come early or late, so a frame below it may collide too,
     * and one above it may not. */
    struct tx_frame frame;

    tx_frame_make(&frame, len);

    const uint32_t air_us  = tx_frame_air_us(dw, len);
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
            jitter_us ? _dw1000_probe_random(&state) % jitter_us : 0;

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
        const int      sent        = tx_send(dw, &frame, lead_us);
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

        sampler_after_send(&s, t0 + (dw1000_time_t)(i + 1) * gap_us);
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

    /* The closing sample, the receiver stopped for its read and started
     * again, then stopped before the stress is joined, so that nothing
     * heard while the stress winds down is counted. */
    if (p->io) {
        _dw1000_probe_events_poll(dw);
        sampler_end(&s);
        dw1000_txrx_off(dw);
        result.received = _dw1000_probe_rx_count() - rx_before;
    }
    if (p->cpu_busy_us != 0)
        result.stress_missed = _dw1000_probe_stress_stop();

    if (!p->io)
        sampler_end(&s);
    _dw1000_probe_rearm_set(false);
    tx_end(dw, role, &result, node_name, emit_line);
    return result;
}

uint32_t
dw1000_probe_tx_jitter_max_us(dw1000_t *dw, uint32_t gap_us, uint8_t len)
{
    const uint32_t air_us = tx_frame_air_us(dw, len);

    return (gap_us > air_us) ? gap_us - air_us : 0;
}

struct dw1000_probe_tx_result
dw1000_probe_tx_run(dw1000_t *dw, long count, uint32_t gap_us,
                    uint32_t jitter_us, uint8_t len,
                    uint32_t interval_ms, const char *node_name,
                    void (*emit_line)(const char *line))
{
    static const struct dw1000_probe_dsend_params now = { 0 };

    return tx_run(dw, DW1000_PROBE_ROLE_TX, count, gap_us, jitter_us, len,
                  &now, interval_ms, node_name, emit_line);
}

#if DW1000_WITH_EXTENDED_SEND
struct dw1000_probe_tx_result
dw1000_probe_dsend_run(dw1000_t *dw, long count, uint32_t gap_us,
                       const struct dw1000_probe_dsend_params *p,
                       uint32_t interval_ms, const char *node_name,
                       void (*emit_line)(const char *line))
{
    return tx_run(dw, DW1000_PROBE_ROLE_DSEND, count, gap_us, 0, 0, p,
                  interval_ms, node_name, emit_line);
}
#endif


/*======================================================================*/
/* rx                                                                   */
/*======================================================================*/

/* The rx role's END line: its counts, the settle rule's verdict (`-`
 * without the rule), and whether its receiver failed to start. */
static void
rx_end(const struct dw1000_probe_rx_result *r, bool settle,
       const char *node_name, void (*emit_line)(const char *line))
{
    const struct dw1000_probe_origin origin = {
        .node = node_name,
        .role = DW1000_PROBE_ROLE_RX,
        .run  = _dw1000_probe_run_id(),
    };

    _dw1000_probe_end_emit(emit_line, &origin,
        "failed=%d elapsed_s=%" PRIu32 ".%" PRIu32 " received=%" PRIu32
        " rejected=%" PRIu32 " overruns=%" PRIu32 " settle=%s",
        r->failed ? 1 : 0, r->elapsed_ds / 10, r->elapsed_ds % 10,
        r->received, r->rejected, r->overruns,
        settle ? dw1000_probe_settle_state_name(r->settle) : "-");
}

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
    struct dw1000_probe_params ran;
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

    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_RX);
    ran.seconds     = seconds;
    ran.interval_ms = interval_ms;
    ran.settle      = settle != NULL;
    if (settle != NULL)
        ran.settle_params = *settle;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            DW1000_PROBE_SEND_NONE, false, 0);
    _dw1000_probe_events_start(dw);

    if (settle != NULL)
        dw1000_probe_settle_start(&rule, settle);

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
        rx_end(&result, settle != NULL, node_name, emit_line);
        return result;
    }

    /* From the receiver's start: the listening is what the seconds are
     * for. The opening sample follows, and the sampling slots count from
     * it. Each sample takes the receiver down for its read, a
     * millisecond after the stop, and starts it again; single buffered,
     * one that finds it stopped by a frame leaves it to the re-arm
     * below. */
    seen = rx_before;
    const dw1000_time_t listen_from = dw1000_now();
    dw1000_time_t end = listen_from + (dw1000_time_t)seconds * 1000000u;
    const struct dw1000_probe_rx_progress base = {
        .frames   = rx_before,
        .rejected = err_before,
        .overruns = ovrr_before,
    };
    sampler_start(&s, dw, interval_ms, DW1000_PROBE_ROLE_RX,
                  node_name, &base, true, emit_line);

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

        if (settle == NULL) {
            if (sampler_due(&s, &at, &temp, &vbat))
                sample_emit(&s, at, temp, vbat);
        } else if (settle_closed(&s, settle, &rule, &at, &temp, &vbat)) {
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
        dw1000_time_t until = sampler_wake(&s, dw1000_now());
        if (settle == NULL && end < until)
            until = end;
        _dw1000_probe_events_wait(dw, until);
    }

    /* The closing sample, the receiver stopped for its read and started
     * again, then stop listening and count: a frame delivered after this
     * is not this run's. */
    _dw1000_probe_events_poll(dw);
    sampler_end(&s);
    dw1000_txrx_off(dw);
    result.received = _dw1000_probe_rx_count()       - rx_before;
    result.rejected = _dw1000_probe_rx_error_count() - err_before;
    result.overruns = _dw1000_probe_rx_ovrr_count() - ovrr_before;

    result.elapsed_ds = (uint32_t)((dw1000_now() - listen_from) / 100000u);
    rx_end(&result, settle != NULL, node_name, emit_line);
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

/* Until the rule decides, the radio stopped: a reading every interval
 * fed to the rule, not emitted, a SETTLE line per window. */
static void
temperature_settle(struct sampler *s,
                   const struct dw1000_probe_settle_params *settle,
                   struct dw1000_probe_temperature_result *r)
{
    struct dw1000_probe_settle rule;

    dw1000_probe_settle_start(&rule, settle);
    for (;;) {
        dw1000_time_t at;
        int16_t  temp;
        uint16_t vbat;

        if (settle_closed(s, settle, &rule, &at, &temp, &vbat)) {
            char line[DW1000_PROBE_RECORD_MAX];

            dw1000_probe_settle_format(line, sizeof(line), &rule,
                                       elapsed_ds(s, at), &s->origin);
            s->emit_line(line);
            r->settle = rule.state;
            if (rule.state == DW1000_PROBE_SETTLE_SETTLED ||
                rule.state == DW1000_PROBE_SETTLE_GAVE_UP)
                return;
        }
        _dw1000_probe_events_wait(s->dw, sampler_wake(s, dw1000_now()));
    }
}

/* One body for both temperature entry points: @p settle NULL is a run
 * of @p seconds, sampled every @p interval_ms; otherwise the rule decides
 * the end and the sampling interval. */
static struct dw1000_probe_temperature_result
temperature_run(dw1000_t *dw, uint32_t seconds, uint32_t interval_ms,
                const struct dw1000_probe_settle_params *settle,
                const char *node_name, void (*emit_line)(const char *line))
{
    struct dw1000_probe_temperature_result result = { 0 };
    struct dw1000_probe_params ran;
    struct sampler s;

    result.settle = DW1000_PROBE_SETTLE_SAMPLING;
    if (settle != NULL)
        interval_ms = settle->interval_ms;

    /* Refused before the SETUP line: a refused run emits nothing. */
    if (!interval_valid(interval_ms)) {
        result.failed = true;
        return result;
    }

    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_TEMPERATURE);
    ran.seconds     = seconds;
    ran.interval_ms = interval_ms;
    ran.settle      = settle != NULL;
    if (settle != NULL)
        ran.settle_params = *settle;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            DW1000_PROBE_SEND_NONE, false, 0);
    _dw1000_probe_events_start(dw);

    /* Radio stopped: this is the baseline, and the cooling curve. */
    dw1000_txrx_off(dw);

    sampler_start(&s, dw, interval_ms, DW1000_PROBE_ROLE_TEMPERATURE,
                  node_name, NULL, false, emit_line);

    if (settle != NULL) {
        temperature_settle(&s, settle, &result);
        sampler_end(&s);
    } else if (seconds > 0) {
        sampler_wait_until(&s, s.start +
                           (dw1000_time_t)seconds * 1000000u, false);
        sampler_end(&s);
    }

    /* TEMP lines alone: a SETTLE line is no sample. */
    result.samples = s.lines;
    _dw1000_probe_end_emit(emit_line, &s.origin,
                           "samples=%" PRIu32 " settle=%s rxoff=-",
                           result.samples,
                           settle != NULL
                           ? dw1000_probe_settle_state_name(result.settle)
                           : "-");
    return result;
}

/* A wait below this is spun on the clock, so that the short delays of
 * --rxoff are kept as closely as the host can; a longer one sleeps to
 * within it first. */
#define RXOFF_SPIN_US 2000u

/* One die read of --rxoff: PMSC_STATE, then the read, @p r->after_us
 * counted from @p from to the read. */
static void
rxoff_read(dw1000_t *dw, dw1000_time_t from,
           struct dw1000_probe_rxoff_read *r)
{
    int16_t  temp;
    uint16_t vbat;

    r->pmsc = _dw1000_probe_die_pmsc(dw);
    const dw1000_time_t at = dw1000_now();
    r->read     = dw1000_read_temp_vbat(dw, &temp, &vbat);
    r->after_us = (uint32_t)(at - from);
    if (r->read) {
        r->temp = temp;
        r->vbat = vbat;
    }
}

/* One cycle (solo.h's figure): false when the receiver did not start. */
static bool
rxoff_cycle(dw1000_t *dw, uint32_t delay_us,
            struct dw1000_probe_rxoff_read *on,
            struct dw1000_probe_rxoff_read *off)
{
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) < 0)
        return false;
    const dw1000_time_t started = dw1000_now();

    _dw1000_probe_events_sleep(dw, started + DW1000_PROBE_RXOFF_ON_US);
    rxoff_read(dw, started, on);

    /* Taken first, whether or not a wake is latched: dw1000_txrx_off()
     * drops the pending events. */
    _dw1000_probe_events_pass(dw);
    dw1000_txrx_off(dw);
    const dw1000_time_t stopped = dw1000_now();
    const dw1000_time_t until   = stopped + delay_us;

    if (delay_us > RXOFF_SPIN_US)
        _dw1000_probe_events_sleep(dw, until - RXOFF_SPIN_US);
    while (dw1000_now() < until)
        ;
    rxoff_read(dw, stopped, off);
    return true;
}

struct dw1000_probe_temperature_result
dw1000_probe_temperature_rxoff_run(dw1000_t *dw, uint32_t reps,
                                   const char *node_name,
                                   void (*emit_line)(const char *line))
{
    static const uint32_t delays[] = DW1000_PROBE_RXOFF_DELAYS_US;
    struct dw1000_probe_temperature_result result = { 0 };
    struct dw1000_probe_params ran;
    const struct dw1000_probe_origin origin = {
        .node = node_name,
        .role = DW1000_PROBE_ROLE_TEMPERATURE,
        .run  = _dw1000_probe_run_id(),
    };

    result.settle = DW1000_PROBE_SETTLE_SAMPLING;
    /* Refused before the SETUP line: a refused run emits nothing. */
    if (reps == 0 || reps > DW1000_PROBE_RXOFF_REPS_MAX) {
        result.failed = true;
        return result;
    }

    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_TEMPERATURE);
    ran.seconds = 0;
    ran.settle  = false;
    ran.rxoff   = reps;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            DW1000_PROBE_SEND_NONE, false, 0);
    _dw1000_probe_events_start(dw);

    for (uint32_t rep = 1; rep <= reps; rep++) {
        struct dw1000_probe_rxoff      r;
        struct dw1000_probe_rxoff_read on;
        char line[DW1000_PROBE_RECORD_MAX];
        bool cycled = true;

        memset(&r, 0, sizeof(r));
        r.rep = rep;
        for (unsigned i = 0; i < DW1000_PROBE_RXOFF_DELAYS && cycled; i++)
            cycled = rxoff_cycle(dw, delays[i], i == 0 ? &r.on : &on,
                                 &r.off[i]);
        if (!cycled)
            break;
        dw1000_probe_rxoff_format(line, sizeof(line), &r, &origin);
        emit_line(line);
        result.rxoff++;
    }
    dw1000_txrx_off(dw);

    _dw1000_probe_end_emit(emit_line, &origin,
                           "samples=0 settle=- rxoff=%" PRIu32,
                           result.rxoff);
    return result;
}

struct dw1000_probe_temperature_result
dw1000_probe_temperature_run(dw1000_t *dw, uint32_t seconds,
                             uint32_t interval_ms, const char *node_name,
                             void (*emit_line)(const char *line))
{
    return temperature_run(dw, seconds, interval_ms, NULL, node_name,
                           emit_line);
}

struct dw1000_probe_temperature_result
dw1000_probe_temperature_settle_run(
    dw1000_t *dw, const struct dw1000_probe_settle_params *params,
    const char *node_name, void (*emit_line)(const char *line))
{
    return temperature_run(dw, 0, params->interval_ms, params, node_name,
                           emit_line);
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
