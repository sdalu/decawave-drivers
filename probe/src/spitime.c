/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The spitime role: per driver operation, the host time of one call,
 * sampled; `spitime calls` the driver's calls, `spitime events` its
 * event pass and the turnaround. See <dw1000/probe/spitime.h> for the contract and
 * probe/DESIGN.md, "The spitime role", for the operations.
 *
 * The clock is the host's (spitime.h); the first operation, `empty`,
 * times the clock alone, and its median is taken off every other
 * sample.
 *
 * Each operation is a function that does what the chip needs before a
 * sample, times the one driver call, does what the chip needs after it,
 * and says whether the sample is kept: false when the call was refused.
 * The octets and the accesses of the call are the driver's own count
 * around it (DW1000_WITH_SPI_COUNT), which the role needs: without it
 * this file compiles to nothing. With DW1000_PROBE_SPITIME_TEST_HOOK the
 * suite counts them on the bus too and compares, sample by sample
 * (tests/probe/spitime.c).
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_send.h>
#include <dw1000/dw1000_version.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/spitime.h>

#include "capture.h"
#include "fmt.h"
#include "run_impl.h"

#if DW1000_WITH_SPI_COUNT

/*======================================================================*/
/* The clock                                                            */
/*======================================================================*/

/* The lead of the delayed operations: above the longest preamble's
 * airtime (4096 symbols, about 4.2 ms), and long enough that the TRXOFF
 * after the sample takes the send back before its instant. */
#if !defined(DW1000_PROBE_SPITIME_LEAD_US)
#define DW1000_PROBE_SPITIME_LEAD_US 10000u
#endif
#define SPT_LEAD_US   DW1000_PROBE_SPITIME_LEAD_US

/* A delayed send taken back this close to its instant, or later, may
 * have gone on the air: a host stall between the arm and the TRXOFF. */
#define SPT_AIR_MARGIN_US 1000u

/* How long a send's completion is waited for after a sample. */
#define SPT_DONE_US  100000u

#define SPT_CLOCK_MASK ((1ull << DW1000_TIME_CLOCK_BITS) - 1)

static inline uint32_t
spt_clock(void)
{
#if DW1000_CYCLE_CLOCK
    return _dw1000_cycles_get();
#else
    return (uint32_t)dw1000_now();
#endif
}

static uint32_t
spt_hz(void)
{
#if DW1000_CYCLE_CLOCK
    return _dw1000_cycles_hz();
#else
    return 1000000u;
#endif
}

#if DW1000_PROBE_SPITIME_TEST_HOOK
/* The suite's: called around each timed call, outside the time; and
 * with each sample kept, before and after the empty median is taken
 * off. */
void _dw1000_probe_spitime_hook(const char *op, bool begin);
void _dw1000_probe_spitime_sample(const char *op, uint32_t raw_ns,
                                  uint32_t net_ns);
#define SPT_HOOK(op, begin) _dw1000_probe_spitime_hook(op, begin)
#define SPT_SAMPLE(op, raw, net) _dw1000_probe_spitime_sample(op, raw, net)
#else
#define SPT_HOOK(op, begin) do { } while (0)
#define SPT_SAMPLE(op, raw, net) do { (void)(raw); (void)(net); } while (0)
#endif

/* What became of a sample: the call returned as it should (ok); a send
 * whose completion never came, taken back by TRXOFF (unfinished); a
 * pass that took something else than the event it waited for (other); a
 * delayed send taken back so near its instant that it may have gone on
 * the air (aired). Every outcome is kept; each but ok is counted on
 * the line. */
enum { SPT_OK, SPT_UNFINISHED, SPT_OTHER, SPT_AIRED, SPT_OUTCOMES };

struct spt {
    dw1000_t   *dw;
    const char *op;          /* the operation being sampled            */
    uint64_t    ticks;       /* the last sample, on the clock          */
    uint32_t    octets;      /* its octets and accesses, as counted     */
    uint32_t    accesses;
    uint8_t     outcome;     /* SPT_OK, or what else became of it       */
    bool        ticks_chip;  /* the sample's ticks are the chip's: a
                                latency                                */
    bool        no_event;    /* the sample waited and no event came     */
    uint32_t    mask;        /* the interrupts the chip holds enabled   */
    uint32_t    event_us;    /* a pass operation's wait for its event   */
    uint32_t    empty_ns;    /* the empty line's median: taken off every
                                other sample                           */
    uint8_t     frame[127];  /* what the writes and the sends carry    */
    uint8_t     rx[127];     /* where the reads land                   */
};

/* The run's, for the callbacks' hooks. */
static struct spt *spt_cur;

/* The driver's SPI count around the call: two loads, no SPI, outside
 * the clock's reads, where they would add to the time. */
#define SPT_COUNT_BEGIN(s)                                              \
    uint32_t o0_, a0_;                                                  \
    dw1000_spi_count_get((s)->dw, &o0_, &a0_)
#define SPT_COUNT_END(s)                                                \
    do {                                                                \
        uint32_t o1_, a1_;                                              \
        dw1000_spi_count_get((s)->dw, &o1_, &a1_);                      \
        (s)->octets   = o1_ - o0_;                                      \
        (s)->accesses = a1_ - a0_;                                      \
    } while (0)

/* The call, timed: the clock read before and after, nothing else. */
#define SPT_TIME(s, ...)                                                \
    do {                                                                \
        SPT_HOOK((s)->op, true);                                        \
        SPT_COUNT_BEGIN(s);                                             \
        const uint32_t t0_ = spt_clock();                               \
        __VA_ARGS__;                                                    \
        const uint32_t t1_ = spt_clock();                               \
        SPT_COUNT_END(s);                                               \
        SPT_HOOK((s)->op, false);                                       \
        (s)->ticks = (uint32_t)(t1_ - t0_);                             \
    } while (0)


/*======================================================================*/
/* Between the samples                                                  */
/*======================================================================*/

/* A send started: its completion waited for, so that the transmitter is
 * free for the next sample (no SPI read in _dw1000_tx_on_air()); taken
 * back by TRXOFF if none comes, and the sample marked unfinished: the
 * call's time stands, counted in unfinished=. */
static void
spt_tx_wait(struct spt *s, uint32_t before)
{
    const dw1000_time_t deadline = dw1000_now() + SPT_DONE_US;

    while (_dw1000_probe_tx_count() == before && dw1000_now() < deadline)
        _dw1000_probe_events_wait(s->dw, deadline);
    if (_dw1000_probe_tx_count() == before) {
        dw1000_txrx_off(s->dw);
        s->outcome = SPT_UNFINISHED;
    }
}

/* A short frame in the transmit buffer, its frame control set: what
 * txstart and dxstart send. */
static void
spt_load_short(struct spt *s)
{
    dw1000_tx_write_frame_data(s->dw, s->frame, 12, 0);
    (void)dw1000_tx_fctrl(s->dw, 12 + DW1000_CRC_LENGTH, 0,
                          DW1000_TX_IMMEDIATE);
}


/*======================================================================*/
/* The operations                                                       */
/*======================================================================*/

/* Nothing between the two clock reads: what the clock itself costs. */
static bool
op_empty(struct spt *s)
{
    SPT_TIME(s, (void)0);
    return true;
}

static bool
op_finfo(struct spt *s)
{
    size_t length;
    bool   ranging;

    SPT_TIME(s, dw1000_rx_get_frame_info(s->dw, &length, &ranging));
    return true;
}

static bool
spt_rxread(struct spt *s, size_t n)
{
    SPT_TIME(s, dw1000_rx_read_frame_data(s->dw, s->rx, n, 0));
    return true;
}

static bool op_rxread36(struct spt *s)  { return spt_rxread(s, 36);  }
static bool op_rxread127(struct spt *s) { return spt_rxread(s, 127); }

static bool
spt_txwrite(struct spt *s, size_t n)
{
    SPT_TIME(s, dw1000_tx_write_frame_data(s->dw, s->frame, n, 0));
    return true;
}

static bool op_txwrite36(struct spt *s)  { return spt_txwrite(s, 36);  }
static bool op_txwrite127(struct spt *s) { return spt_txwrite(s, 127); }

static bool
op_rxstamp(struct spt *s)
{
    uint64_t t;

    SPT_TIME(s, t = dw1000_rx_get_rmarker_time(s->dw));
    (void)t;
    return true;
}

/* SYS_STATUS, 4 octets: the read of dw1000_pending_interrupt(). */
static bool
op_status(struct spt *s)
{
    bool pending;

    SPT_TIME(s, pending = dw1000_pending_interrupt(s->dw));
    (void)pending;
    return true;
}

static bool
op_fctrl(struct spt *s)
{
    int rc;

    SPT_TIME(s, rc = dw1000_tx_fctrl(s->dw, 12 + DW1000_CRC_LENGTH, 0,
                                     DW1000_TX_IMMEDIATE));
    return rc == 0;
}

static bool
op_txstart(struct spt *s)
{
    const uint32_t before = _dw1000_probe_tx_count();
    int rc;

    SPT_TIME(s, rc = dw1000_tx_start(s->dw, DW1000_TX_IMMEDIATE));
    if (rc != 0)
        return false;
    spt_tx_wait(s, before);
    return true;
}

/* A delayed send armed at @p armed (dw1000_now()), its instant
 * SPT_LEAD_US out, taken back by TRXOFF: when the take-back comes within
 * SPT_AIR_MARGIN_US of the instant or after it, the frame may have gone
 * on the air, and the sample is outcome aired. */
static void
spt_takeback(struct spt *s, dw1000_time_t armed)
{
    if (dw1000_now() - armed + SPT_AIR_MARGIN_US >= SPT_LEAD_US)
        s->outcome = SPT_AIRED;
    dw1000_txrx_off(s->dw);
}

/* DX_TIME written and the delayed start, then taken back by TRXOFF. The
 * SYS_TIME read that dates it is outside the time. */
static bool
op_dxstart(struct spt *s)
{
    const dw1000_time_t armed = dw1000_now();
    const uint64_t dx = (dw1000_get_system_time(s->dw) +
                         DW1000_USEC_TO_CLOCK((uint64_t)SPT_LEAD_US)) &
                        SPT_CLOCK_MASK;
    int rc;

    SPT_TIME(s, { dw1000_txrx_set_time(s->dw, dx);
                  rc = dw1000_tx_start(s->dw, DW1000_TX_DELAYED_START); });
    spt_takeback(s, armed);
    return rc == 0;
}

/* The extended send's timestamp, 40 bits, at TS_OFFSET_IN: inside the
 * frame as after a MAC header, where its write takes a 2-octet SPI
 * header. */
#define TS_OFFSET_IN  10u

/* The extended send's flags, as a responder's reply and the dsend
 * role's send take them: the 40-bit timestamp, little endian, the send
 * delayed. */
#define SPT_DX_FLAGS (DW1000_TX_DELAYED_EMBED_TIMESTAMP               | \
                      DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT         | \
                      DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN | \
                      DW1000_TX_DELAYED_DELAY)

#if DW1000_WITH_EXTENDED_SEND
/* The dsend role's send (solo.c), its timestamp at TS_OFFSET_IN:
 * the frame, its frame control, the dating SYS_TIME read, DX_TIME, the
 * timestamp, the delayed start; then taken back by TRXOFF. No retry: a
 * late one is dropped. */
static bool
op_dxstamp10(struct spt *s)
{
    const uint32_t lead =
        (uint32_t)DW1000_USEC_TO_CLOCK((uint64_t)SPT_LEAD_US);
    uint8_t frame[DW1000_PROBE_SPITIME_FRAME_LEN];
    int rc;

    const dw1000_time_t armed = dw1000_now();
    memcpy(frame, s->frame, sizeof(frame));
    SPT_TIME(s, rc = dw1000_tx_extended_send(s->dw, frame, sizeof(frame),
                     SPT_DX_FLAGS | DW1000_TX_DELAYED_RETRY_DELAY,
                     (size_t)TS_OFFSET_IN, lead, (uint32_t)0));
    spt_takeback(s, armed);
    return rc == 0;
}
#endif

static bool
op_rxstart(struct spt *s)
{
    int rc;

    SPT_TIME(s, rc = dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE));
    dw1000_txrx_off(s->dw);
    return rc >= 0;
}

static bool
op_rxstart_nosync(struct spt *s)
{
    int rc;

    SPT_TIME(s, rc = dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE |
                                            DW1000_RX_NO_DBLBUFF_SYNC));
    dw1000_txrx_off(s->dw);
    return rc >= 0;
}

static bool
op_drift(struct spt *s)
{
    double d;

    SPT_TIME(s, d = dw1000_rx_get_clock_drift(s->dw));
    (void)d;
    return true;
}

static bool
op_power(struct spt *s)
{
    double signal, firstpath;

    SPT_TIME(s, dw1000_rx_get_power_estimate(s->dw, &signal, &firstpath));
    return true;
}

static bool
op_tempvbat(struct spt *s)
{
    int16_t  temp;
    uint16_t vbat;
    bool     ok;

    SPT_TIME(s, ok = dw1000_read_temp_vbat(s->dw, &temp, &vbat));
    return ok;
}

/* The read-out of a frame in rx_ok, as capture_rx_frame() (capture.c)
 * makes it: the same calls, in the same order. */
static bool
op_rxframe(struct spt *s)
{
    dw1000_t       *dw = s->dw;
    double          signal, firstpath, carrier;
    int32_t         ttck_offset;
    uint32_t        ttck_interval;
    uint64_t        rx_time;
    dw1000_rxdiag_t diag;

    SPT_TIME(s, {
        dw1000_rx_read_frame_data(dw, s->rx, DW1000_PROBE_SPITIME_FRAME_LEN,
                                  0);
        rx_time = dw1000_rx_get_rmarker_time(dw);
        dw1000_rx_get_power_estimate(dw, &signal, &firstpath);
        dw1000_rx_get_time_tracking(dw, &ttck_offset, &ttck_interval);
        carrier = dw1000_rx_get_carrier_drift(dw);
        dw1000_rx_get_diagnostics(dw, &diag);
    });
    (void)rx_time;
    (void)carrier;
    return true;
}

/* The tx role's send (solo.c): dw1000_tx_send(), at once. */
static bool
op_txframe(struct spt *s)
{
    const uint32_t before = _dw1000_probe_tx_count();
    int rc;

    SPT_TIME(s, rc = dw1000_tx_send(s->dw, s->frame,
                                    DW1000_PROBE_SPITIME_FRAME_LEN,
                                    DW1000_TX_IMMEDIATE));
    if (rc != 0)
        return false;
    spt_tx_wait(s, before);
    return true;
}

/*----------------------------------------------------------------------*/
/* The event pass                                                       */
/*----------------------------------------------------------------------*/

/* One pass of the driver, dw1000_process_events(), timed alone: the
 * latch waited for first and the interrupts masked around it, both
 * untimed, as the probe's own pass does. False when no event came in
 * the run's event wait. */
static bool
spt_pass(struct spt *s)
{
    const dw1000_time_t deadline = dw1000_now() + s->event_us;

    /* A wake with nothing pending (an edge the last unmask left) is no
     * event: the status read that tells, untimed, and wait on. */
    do {
        if (!_dw1000_probe_latch_wait(deadline)) {
            s->no_event = true;
            return false;
        }
    } while (!dw1000_pending_interrupt(s->dw));
    dw1000_interrupt(s->dw, s->mask, false);
    SPT_TIME(s, (void)dw1000_process_events(s->dw));
    dw1000_interrupt(s->dw, s->mask, true);
    return true;
}

/* A send's completion: dw1000_tx_send() at once, untimed, then the pass
 * that reports it. Refused if no event came, the send taken back: no
 * pass was timed; other if the pass did not report the send. */
static bool
op_txdone(struct spt *s)
{
    const uint32_t before = _dw1000_probe_tx_count();

    if (dw1000_tx_send(s->dw, s->frame, DW1000_PROBE_SPITIME_FRAME_LEN,
                       DW1000_TX_IMMEDIATE) != 0)
        return false;
    if (!spt_pass(s)) {
        dw1000_txrx_off(s->dw);
        _dw1000_probe_events_pass(s->dw);
        return false;
    }
    if (_dw1000_probe_tx_count() == before)
        s->outcome = SPT_OTHER;
    return true;
}

/* A frame's pass. Refused when no event came; other when the pass
 * reported no frame. */
static bool
op_rxpass(struct spt *s)
{
    const uint32_t before = _dw1000_probe_rx_count();

    if (!spt_pass(s))
        return false;
    if (_dw1000_probe_rx_count() == before)
        s->outcome = SPT_OTHER;
    return true;
}

/*----------------------------------------------------------------------*/
/* Latencies on the chip's clock, and the reply's turnaround             */
/*----------------------------------------------------------------------*/

/* What the callbacks' hooks note for the latency operations: SYS_TIME as
 * the callback begins (one read, 6 octets, inside the pass), and for a
 * send its TX_STAMP; for the turnaround, the host clock as rx_ok begins
 * and as the reply is accepted, and the reply's return code. */
static struct {
    int      mode;           /* SPT_LAT_*                              */
    uint64_t sys;            /* SYS_TIME as the callback began         */
    uint64_t stamp;          /* tx_done: TX_STAMP                       */
    bool     seen;
    uint32_t t0, t1;         /* turnaround: host clock                  */
    dw1000_time_t armed;     /* turnaround: dw1000_now() at the reply   */
    int      rc;             /* turnaround: the reply's return code     */
} spt_lat;

enum { SPT_LAT_NONE, SPT_LAT_EOF, SPT_LAT_TURN };

static void
spt_lat_rx_hook(bool begin)
{
    dw1000_t *dw = spt_cur->dw;

    if (spt_lat.mode == SPT_LAT_EOF) {
        if (begin) {
            spt_lat.sys  = dw1000_get_system_time(dw);
            spt_lat.seen = true;
        }
        return;
    }
    if (begin) {
        spt_lat.t0 = spt_clock();
        return;
    }
    /* The reply a responder makes from rx_ok: the extended send, its
     * timestamp inside the frame, dated from its own SYS_TIME read. */
    uint8_t frame[DW1000_PROBE_SPITIME_FRAME_LEN];

    memset(frame, 0x5a, sizeof(frame));
    spt_lat.armed = dw1000_now();
#if DW1000_WITH_EXTENDED_SEND
    spt_lat.rc = dw1000_tx_extended_send(dw, frame, sizeof(frame),
                     SPT_DX_FLAGS, (size_t)TS_OFFSET_IN,
                     (uint32_t)DW1000_USEC_TO_CLOCK((uint64_t)SPT_LEAD_US),
                     (uint32_t)0);
#else
    spt_lat.rc = -1;
#endif
    spt_lat.t1   = spt_clock();
    spt_lat.seen = true;
}

static void
spt_lat_tx_hook(bool begin)
{
    if (!begin)
        return;
    spt_lat.sys   = dw1000_get_system_time(spt_cur->dw);
    spt_lat.stamp = dw1000_tx_get_rmarker_time(spt_cur->dw);
    spt_lat.seen  = true;
}

/* The sample's time, a latency, @p end less @p start, in chip ticks.
 * Negative (past half the 40-bit period) when the stamps do not hold:
 * the sample is then outcome other and keeps the pass's time, on the
 * host clock, as every other-outcome sample does. */
static void
spt_lat_set(struct spt *s, uint64_t end, uint64_t start)
{
    const uint64_t d = (end - start) & SPT_CLOCK_MASK;

    if (d > SPT_CLOCK_MASK / 2) {
        s->outcome = SPT_OTHER;
        return;
    }
    s->ticks      = d;
    s->ticks_chip = true;
}

/* The air after the RMARKER: the PHY header and the data, @p length
 * octets with the CRC, at the radio's rate. */
static uint64_t
spt_air_after(dw1000_t *dw, size_t length)
{
    return dw1000_tx_get_frame_airtime(dw, length) -
           dw1000_tx_get_preamble_airtime(dw);
}

/* End of a received frame to rx_ok: SYS_TIME as rx_ok begins, less the
 * frame's RMARKER (RX_STAMP with the receive antenna delay put back)
 * and the air after it, in chip ticks; the interrupt, the host's wake
 * and the pass's first reads. */
static bool
op_eof2cb_rx(struct spt *s)
{
    const uint32_t before = _dw1000_probe_rx_count();
    struct rx_capture f;

    spt_lat.seen = false;
    if (!spt_pass(s))
        return false;
    if (_dw1000_probe_rx_count() == before || !spt_lat.seen) {
        s->outcome = SPT_OTHER;
        return true;
    }
    _dw1000_probe_rx_frame_at(_dw1000_probe_rx_count() - 1, &f);
    const uint64_t rmarker = f.rx_time + s->dw->config->rx_antenna_delay;
    spt_lat_set(s, spt_lat.sys, rmarker + spt_air_after(s->dw, f.length));
    return true;
}

static void
spt_eof_tx_up(struct spt *s)
{
    (void)s;
    _dw1000_probe_tx_done_hook_set(spt_lat_tx_hook);
}

static void
spt_eof_tx_down(struct spt *s)
{
    (void)s;
    _dw1000_probe_tx_done_hook_set(NULL);
}

/* End of a sent frame to tx_done: SYS_TIME as tx_done begins, less the
 * frame's RMARKER (TX_STAMP less the transmit antenna delay) and the air
 * after it. The send and the pass are txdone's. */
static bool
op_eof2cb_tx(struct spt *s)
{
    spt_lat.seen = false;
    if (!op_txdone(s))
        return false;
    if (s->outcome == SPT_OTHER || !spt_lat.seen) {
        s->outcome = SPT_OTHER;
        return true;
    }
    const uint64_t rmarker = spt_lat.stamp - s->dw->config->tx_antenna_delay;
    spt_lat_set(s, spt_lat.sys,
                rmarker + spt_air_after(s->dw,
                                        DW1000_PROBE_SPITIME_FRAME_LEN +
                                        DW1000_CRC_LENGTH));
    return true;
}

/* rx_ok's start to its reply accepted, on the host clock: the read-out
 * and the extended send, as a responder makes them. The reply, set
 * SPT_LEAD_US out, is taken back by TRXOFF, outcome aired when that came
 * too near its instant. Refused when the chip found the reply late. */
static bool
op_turnaround(struct spt *s)
{
    const uint32_t before = _dw1000_probe_rx_count();

    spt_lat.seen = false;
    if (!spt_pass(s))
        return false;
    if (spt_lat.seen && spt_lat.rc == 0)
        spt_takeback(s, spt_lat.armed);
    else
        dw1000_txrx_off(s->dw);
    _dw1000_probe_events_pass(s->dw);
    (void)dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE);
    if (_dw1000_probe_rx_count() == before || !spt_lat.seen) {
        s->outcome = SPT_OTHER;
        return true;
    }
    if (spt_lat.rc != 0)
        return false;
    s->ticks = spt_lat.t1 - spt_lat.t0;
    return true;
}

/*----------------------------------------------------------------------*/
/* The receiver, for the reception passes                               */
/*----------------------------------------------------------------------*/

/* The receiver up, any sender's frames arriving, with the probe's
 * read-out or the minimal one (@p minimal), rx_ok's hook in @p mode
 * (SPT_LAT_*, none for SPT_LAT_NONE). rx_ok re-arms it as a stack does
 * (single buffered; double buffered the driver does), but for the
 * turnaround: its reply holds the transmitter, so the sample takes the
 * reply back and re-arms. */
static void
spt_rx_up(struct spt *s, bool minimal, int mode)
{
    spt_lat.mode = mode;
    _dw1000_probe_capture_minimal_set(minimal);
    _dw1000_probe_rx_ok_hook_set(mode != SPT_LAT_NONE ? spt_lat_rx_hook
                                                      : NULL);
    _dw1000_probe_rearm_set(mode != SPT_LAT_TURN);
    (void)dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE);
}

static void spt_rx_full(struct spt *s) { spt_rx_up(s, false, SPT_LAT_NONE); }
static void spt_rx_min(struct spt *s)  { spt_rx_up(s, true, SPT_LAT_NONE); }
static void spt_rx_eof(struct spt *s)  { spt_rx_up(s, true, SPT_LAT_EOF); }
static void spt_rx_turn(struct spt *s) { spt_rx_up(s, true, SPT_LAT_TURN); }

static void
spt_rx_down(struct spt *s)
{
    dw1000_txrx_off(s->dw);
    _dw1000_probe_events_pass(s->dw);
    _dw1000_probe_rearm_set(false);
    _dw1000_probe_rx_ok_hook_set(NULL);
    _dw1000_probe_capture_minimal_set(false);
    spt_lat.mode = SPT_LAT_NONE;
}

struct spt_op {
    const char *name;
    const char *call;        /* the public call(s) the sample times,
                                `+` between several                    */
    bool        events;      /* spitime events', not spitime calls'; the
                                empty operation is both's               */
    void      (*setup)(struct spt *s);   /* once, before the samples */
    bool      (*sample)(struct spt *s);  /* kept, or false: refused  */
    void      (*teardown)(struct spt *s);/* once, after them         */
    bool        raw_only;    /* a difference of two timed spans, each
                                with the clock's cost: not net of it  */
};

/* rxframe's calls, as capture_rx_frame() makes them; the turnaround's,
 * the minimal read-out and the reply. */
#define SPT_CALL_RXFRAME                                                \
    "dw1000_rx_read_frame_data+dw1000_rx_get_rmarker_time+"            \
    "dw1000_rx_get_power_estimate+dw1000_rx_get_time_tracking+"        \
    "dw1000_rx_get_carrier_drift+dw1000_rx_get_diagnostics"
#define SPT_CALL_TURNAROUND                                             \
    "dw1000_rx_read_frame_data+dw1000_rx_get_rmarker_time+"            \
    "dw1000_tx_extended_send"

/* `empty` first, in both sets: its median is taken off the others. The
 * calls need no partner; the events, the event pass and the turnaround,
 * a sender's frames. */
static const struct spt_op spt_ops[] = {
    { .name = "empty", .call = "-", .sample = op_empty },
    { .name = "finfo", .call = "dw1000_rx_get_frame_info",
      .sample = op_finfo },
    { .name = "rxread36", .call = "dw1000_rx_read_frame_data",
      .sample = op_rxread36 },
    { .name = "rxread127", .call = "dw1000_rx_read_frame_data",
      .sample = op_rxread127 },
    { .name = "txwrite36", .call = "dw1000_tx_write_frame_data",
      .sample = op_txwrite36 },
    { .name = "txwrite127", .call = "dw1000_tx_write_frame_data",
      .sample = op_txwrite127 },
    { .name = "rxstamp", .call = "dw1000_rx_get_rmarker_time",
      .sample = op_rxstamp },
    { .name = "status", .call = "dw1000_pending_interrupt",
      .sample = op_status },
    { .name = "fctrl", .call = "dw1000_tx_fctrl", .sample = op_fctrl },
    { .name = "txstart", .call = "dw1000_tx_start",
      .setup = spt_load_short, .sample = op_txstart },
    { .name = "dxstart", .call = "dw1000_txrx_set_time+dw1000_tx_start",
      .setup = spt_load_short, .sample = op_dxstart },
#if DW1000_WITH_EXTENDED_SEND
    { .name = "dxstamp10", .call = "dw1000_tx_extended_send",
      .sample = op_dxstamp10 },
#endif
    { .name = "rxstart", .call = "dw1000_rx_start", .sample = op_rxstart },
    { .name = "rxstart_nosync", .call = "dw1000_rx_start",
      .sample = op_rxstart_nosync },
    { .name = "drift", .call = "dw1000_rx_get_clock_drift",
      .sample = op_drift },
    { .name = "power", .call = "dw1000_rx_get_power_estimate",
      .sample = op_power },
    { .name = "tempvbat", .call = "dw1000_read_temp_vbat",
      .sample = op_tempvbat },
    { .name = "rxframe", .call = SPT_CALL_RXFRAME, .sample = op_rxframe },
    { .name = "txframe", .call = "dw1000_tx_send", .sample = op_txframe },
    { .name = "txdone", .events = true, .call = "dw1000_process_events",
      .sample = op_txdone },
    { .name = "rxpass", .events = true, .call = "dw1000_process_events",
      .setup = spt_rx_full, .sample = op_rxpass,
      .teardown = spt_rx_down },
    { .name = "rxpass_min", .events = true, .call = "dw1000_process_events",
      .setup = spt_rx_min, .sample = op_rxpass,
      .teardown = spt_rx_down },
    { .name = "eof2cb_rx", .events = true, .call = "dw1000_process_events",
      .setup = spt_rx_eof, .sample = op_eof2cb_rx,
      .teardown = spt_rx_down, .raw_only = true },
    { .name = "eof2cb_tx", .events = true, .call = "dw1000_process_events",
      .setup = spt_eof_tx_up, .sample = op_eof2cb_tx,
      .teardown = spt_eof_tx_down, .raw_only = true },
    { .name = "turnaround", .events = true, .call = SPT_CALL_TURNAROUND,
      .setup = spt_rx_turn, .sample = op_turnaround,
      .teardown = spt_rx_down, .raw_only = true },
};

/*======================================================================*/
/* The samples and the lines                                            */
/*======================================================================*/

/* The paths one operation's samples took, told apart by their octets
 * and accesses: one line each, the most taken first. More than
 * SPT_PATHS_MAX are refused. */
#define SPT_PATHS_MAX 8u

/* Waits in a row with no event after which a pass operation gives up. */
#define SPT_IDLE_MAX 3u

struct spt_path {
    uint32_t bytes, accesses;
    uint32_t n;             /* samples on the path                     */
    uint32_t floored;       /* of them, below the empty median: net 0  */
    uint32_t outcomes[SPT_OUTCOMES]; /* of them, per outcome            */
};

/* One operation's samples, static as the header says: the path's index
 * in the high word, the raw time in ns in the low one, so that one sort
 * groups the paths and orders each by time. */
static uint64_t spt_key[DW1000_PROBE_SPITIME_COUNT_MAX];

/* Heapsort, in place: no allocation, no libc qsort(), and n log n for
 * the Unix build's larger buffers. */
static void
spt_sift(uint64_t *v, uint32_t root, uint32_t n)
{
    for (;;) {
        uint32_t child = 2 * root + 1;

        if (child >= n)
            return;
        if (child + 1 < n && v[child + 1] > v[child])
            child++;
        if (v[root] >= v[child])
            return;
        const uint64_t t = v[root];
        v[root]  = v[child];
        v[child] = t;
        root     = child;
    }
}

static void
spt_sort(uint64_t *v, uint32_t n)
{
    for (uint32_t i = n / 2; i-- > 0; )
        spt_sift(v, i, n);
    for (uint32_t end = n; end-- > 1; ) {
        const uint64_t t = v[0];
        v[0]   = v[end];
        v[end] = t;
        spt_sift(v, 0, end);
    }
}

/* @p ticks of the host clock at @p hz, or with @p chip of SYS_TIME at
 * 63.8976 GHz (ticks * 10000 / 638976, rounded), in ns. */
static uint32_t
spt_to_ns(uint64_t ticks, uint32_t hz, bool chip)
{
    const uint64_t ns = chip ? (ticks * 10000u + 638976u / 2) / 638976u
                      : hz   ? ticks * 1000000000u / hz : 0;

    return ns > UINT32_MAX ? UINT32_MAX : (uint32_t)ns;
}

/* What the host clock counts: elapsed time, or the CPU's own (a DWT
 * stopped in WFI); dw1000_now() is elapsed. */
static const char *
spt_clock_kind(void)
{
    if (!DW1000_CYCLE_CLOCK)
        return "elapsed";
#if defined(DW1000_CYCLE_CLOCK_ELAPSED)
    return DW1000_CYCLE_CLOCK_ELAPSED ? "elapsed" : "cpu";
#else
    return "-";
#endif
}

static void
spt_banner(const struct dw1000_probe_spitime_params *p, uint32_t hz,
           bool framed,
           const struct dw1000_probe_origin *o,
           void (*emit_line)(const char *line))
{
    char line[DW1000_PROBE_RECORD_MAX];

    snprintf(line, sizeof(line),
             "SPITIME count=%" PRIu32 " clock=host clock_hz=%" PRIu32
             " clock_kind=%s"
             " frame=%d opt=%s sched=%s governor=%s driver=%s"
             " app=%s firmware=%s node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
             p->count, hz, spt_clock_kind(), framed ? 1 : 0, fmt_str(p->opt),
             fmt_str(p->sched), fmt_str(p->governor),
             DW1000_VERSION_FULL, fmt_str(p->app),
             fmt_str(p->firmware), fmt_str(o->node),
             DW1000_PROBE_ROLE_ARGS(o->role), fmt_str(o->run));
    emit_line(line);
}

/* The index of the path @p b, @p a in @p paths, added if new;
 * SPT_PATHS_MAX when the table is full. */
static uint32_t
spt_path_of(struct spt_path *paths, uint32_t *npaths, uint32_t b,
            uint32_t a)
{
    for (uint32_t i = 0; i < *npaths; i++)
        if (paths[i].bytes == b && paths[i].accesses == a)
            return i;
    if (*npaths == SPT_PATHS_MAX)
        return SPT_PATHS_MAX;
    paths[*npaths] = (struct spt_path){ .bytes = b, .accesses = a };
    return (*npaths)++;
}

/* One SPIOP line: @p path of @p op, ranked @p rank of @p npaths, its raw
 * times sorted in @p key, net of @p off; with no @p path, the line of an
 * operation that kept no sample, `-` for every figure. */
static void
spt_line(const struct spt_op *op, uint32_t rank, uint32_t npaths,
         const struct spt_path *path, const uint64_t *key, uint32_t refused,
         uint32_t off, const struct dw1000_probe_origin *o,
         void (*emit_line)(const char *line))
{
    enum { V_RANK, V_BYTES, V_ACC, V_UNFINISHED, V_OTHER, V_AIRED,
           V_FLOORED, V_MED, V_P99, V_MIN, V_MAX, V_N };
    char line[DW1000_PROBE_RECORD_MAX];
    char v[V_N][12];
    const uint32_t n = path != NULL ? path->n : 0;

    for (unsigned k = 0; k < V_N; k++)
        snprintf(v[k], sizeof(v[k]), "-");
    if (path != NULL) {
        /* Nearest rank: the ceil(n/2)-th and the ceil(0.99 n)-th. Net is
         * raw less the empty median, floored at 0: monotone, so the
         * ranks hold. */
        const uint32_t med = (n + 1) / 2;
        const uint32_t p99 = (uint32_t)(((uint64_t)n * 99 + 99) / 100);
        const uint32_t at[] = {
            [V_RANK] = rank, [V_BYTES] = path->bytes,
            [V_ACC] = path->accesses,
            [V_UNFINISHED] = path->outcomes[SPT_UNFINISHED],
            [V_OTHER] = path->outcomes[SPT_OTHER],
            [V_AIRED] = path->outcomes[SPT_AIRED],
            [V_FLOORED] = path->floored,
            [V_MED] = med - 1, [V_P99] = p99 - 1, [V_MIN] = 0,
            [V_MAX] = n - 1,
        };

        for (unsigned k = 0; k < V_N; k++) {
            uint32_t x = at[k];

            if (k >= V_MED) {
                x = (uint32_t)key[x];
                x = x > off ? x - off : 0u;
            }
            snprintf(v[k], sizeof(v[k]), "%" PRIu32, x);
        }
    }
    snprintf(line, sizeof(line),
             "SPIOP op=%s call=%s path=%s paths=%" PRIu32 " bytes=%s"
             " accesses=%s"
             " count=%" PRIu32 " refused=%" PRIu32 " unfinished=%s other=%s"
             " aired=%s floored=%s"
             " median_ns=%s p99_ns=%s min_ns=%s max_ns=%s"
             " node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
             op->name, op->call, v[V_RANK], npaths, v[V_BYTES], v[V_ACC],
             n, refused, v[V_UNFINISHED], v[V_OTHER], v[V_AIRED],
             v[V_FLOORED], v[V_MED], v[V_P99], v[V_MIN], v[V_MAX],
             fmt_str(o->node),
             DW1000_PROBE_ROLE_ARGS(o->role), fmt_str(o->run));
    emit_line(line);
}

/* @p count samples of @p op, one line per path it took. */
static void
spt_run_op(struct spt *s, const struct spt_op *op, uint32_t count,
           uint32_t hz, const struct dw1000_probe_origin *o,
           void (*emit_line)(const char *line),
           struct dw1000_probe_spitime_result *r)
{
    struct spt_path paths[SPT_PATHS_MAX];
    uint32_t        npaths = 0, kept = 0, refused = 0;
    uint32_t        idle = 0;   /* samples in a row that waited for nothing */

    s->op = op->name;
    if (op->setup != NULL)
        op->setup(s);
    const bool     empty = op->sample == op_empty;
    const uint32_t off   = empty || op->raw_only ? 0 : s->empty_ns;

    for (uint32_t i = 0; i < count; i++) {
        s->outcome    = SPT_OK;
        s->ticks_chip = false;
        s->no_event   = false;

        /* A refused call has no time. Three waits in a row with no
         * event (no sender on the air) give the operation up, the rest
         * of its samples refused: a run with no sender then ends in
         * seconds, not days. */
        if (!op->sample(s)) {
            refused++;
            if (!s->no_event)
                idle = 0;
            else if (++idle == SPT_IDLE_MAX) {
                refused += count - 1 - i;
                r->gave_up++;
                break;
            }
            continue;
        }
        idle = 0;
        const uint32_t pi = spt_path_of(paths, &npaths, s->octets,
                                        s->accesses);
        if (pi == SPT_PATHS_MAX) {
            /* A ninth path: refused */
            refused++;
            continue;
        }

        const uint32_t raw = spt_to_ns(s->ticks, hz, s->ticks_chip);
        const uint32_t net = raw > off ? raw - off : 0;

        paths[pi].n++;
        paths[pi].outcomes[s->outcome]++;
        paths[pi].floored += off != 0 && raw < off;
        SPT_SAMPLE(op->name, raw, net);
        spt_key[kept++] = ((uint64_t)pi << 32) | raw;
    }
    if (op->teardown != NULL)
        op->teardown(s);
    r->dropped += refused;
    r->kept    += kept;
    r->ops++;

    if (kept == 0) {
        spt_line(op, 0, 0, NULL, NULL, refused, 0, o, emit_line);
        return;
    }

    /* Grouped by path, each by time; then the paths emitted from the most
     * taken, ranked 0 up. */
    spt_sort(spt_key, kept);
    uint32_t start[SPT_PATHS_MAX];
    for (uint32_t i = 0, at = 0; i < npaths; i++) {
        start[i] = at;
        at += paths[i].n;
    }
    bool done[SPT_PATHS_MAX] = { false };
    for (uint32_t rank = 0; rank < npaths; rank++) {
        uint32_t best = SPT_PATHS_MAX;

        for (uint32_t i = 0; i < npaths; i++)
            if (!done[i] && (best == SPT_PATHS_MAX ||
                             paths[i].n > paths[best].n))
                best = i;
        done[best] = true;
        if (empty && rank == 0)
            s->empty_ns = (uint32_t)spt_key[start[best] +
                                            (paths[best].n + 1) / 2 - 1];
        spt_line(op, rank, npaths, &paths[best], &spt_key[start[best]],
                 refused, off, o, emit_line);
    }
}

struct dw1000_probe_spitime_result
dw1000_probe_spitime_run(dw1000_t *dw,
                         const struct dw1000_probe_spitime_params *p,
                         const char *node_name,
                         void (*emit_line)(const char *line))
{
    struct dw1000_probe_spitime_result result = { 0 };
    const struct dw1000_probe_origin origin = {
        .node = node_name, .role = DW1000_PROBE_ROLE_SPITIME,
        .run  = _dw1000_probe_run_id(),
    };
    struct dw1000_probe_params ran;
    static struct spt s;

    /* Refused before the SETUP line: a refused run emits nothing. */
    if (p->count < 1 || p->count > DW1000_PROBE_SPITIME_COUNT_MAX) {
        result.failed = true;
        return result;
    }

    const uint32_t hz = spt_hz();

    /* The frames on the air are the immediate ones: the delayed sends
     * are taken back before their instant. */
    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_SPITIME);
    ran.spitime = *p;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            DW1000_PROBE_SEND_IMMEDIATE, false, 0);
    _dw1000_probe_events_start(dw);

    /* From IDLE, the receiver with no chip-side timeout. */
    _dw1000_probe_rearm_reset();
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);

    /* Frames first, any sender's: the chip resets with the probe, and
     * until a frame the power estimate and the read-out of a frame stop
     * at a preamble count of 0, 16 octets short. Double buffered the
     * count is RX_FINFO of the host side buffer, which after one frame
     * is the other one, so a frame in each: two. The banner says whether
     * they came. */
    if (p->frame_wait_us > 0) {
        const uint32_t      want     = dw->config->dblbuff ? 2 : 1;
        const uint32_t      before   = _dw1000_probe_rx_count();
        const dw1000_time_t deadline = dw1000_now() + p->frame_wait_us;

        if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) >= 0)
            while (_dw1000_probe_rx_count() - before < want &&
                   dw1000_now() < deadline)
                _dw1000_probe_events_wait(dw, deadline);
        result.framed = _dw1000_probe_rx_count() - before >= want;
        dw1000_txrx_off(dw);
    }
    spt_banner(p, hz, result.framed, &origin, emit_line);

    memset(&s, 0, sizeof(s));
    s.dw   = dw;
    s.mask = dw1000_interrupt_get_mask(dw);
    s.event_us = p->event_wait_us != 0 ? p->event_wait_us
                                       : DW1000_PROBE_SPITIME_EVENT_WAIT_US;
    spt_cur = &s;
    for (size_t i = 0; i < sizeof(s.frame); i++)
        s.frame[i] = (uint8_t)i;

    for (size_t i = 0; i < sizeof(spt_ops) / sizeof(spt_ops[0]); i++)
        if (i == 0 || spt_ops[i].events == p->events)
            spt_run_op(&s, &spt_ops[i], p->count, hz, &origin, emit_line,
                       &result);

    spt_cur = NULL;
    dw1000_txrx_off(dw);

    /* The events with the driver's re-arm stamp on: one line for the
     * run, over the frames the probe's full read-out took. */
    struct dw1000_probe_rearm stamped;
    _dw1000_probe_rearm_get(&stamped);
    if (p->events && (stamped.n > 0 || stamped.other > 0)) {
        char line[DW1000_PROBE_RECORD_MAX];

        dw1000_probe_rearm_format(line, sizeof(line), &stamped, &origin);
        emit_line(line);
    }
    _dw1000_probe_end_emit(emit_line, &origin,
                           "framed=%d ops=%" PRIu32 " kept=%" PRIu32
                           " dropped=%" PRIu32 " gave_up=%" PRIu32,
                           result.framed ? 1 : 0, result.ops, result.kept,
                           result.dropped, result.gave_up);
    return result;
}

#endif /* DW1000_WITH_SPI_COUNT */
