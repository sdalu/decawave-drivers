/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The spitime role: per driver operation, the host time of one call,
 * sampled. See <dw1000/probe/spitime.h> for the contract and
 * probe/DESIGN.md, "The spitime role", for the operations.
 *
 * The clock is the host's or the chip's SYS_TIME (spitime.h); the first
 * operation, `empty`, times the clock alone, and with either clock its
 * median is taken off every other sample.
 *
 * Each operation is a function that does what the chip needs before a
 * sample, times the one driver call, does what the chip needs after it,
 * and returns the octets that call put on the SPI bus for the path it
 * took, 0 when the call was refused. The octets are counted from the
 * driver's source, register by register, below; with
 * DW1000_PROBE_SPITIME_TEST_HOOK the suite counts them on the bus and
 * compares, sample by sample (tests/probe/spitime.c).
 *
 * A diagnostic run (params.counters, DW1000_PROBE_SPITIME_EXTRAS) adds
 * three metrics per sample: the host's instructions and cycles, read
 * just outside the clock reads, and the time inside SPI transfers, the
 * driver's span (DW1000_WITH_PROFILING_SPI) opened and closed just
 * inside them. Each covers the span the sample's time does: a part of
 * the pass, or a latency, is cut at the callback's hook as its time is.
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


/*======================================================================*/
/* The octets, from the driver's source                                 */
/*======================================================================*/

/* The SPI header of a register access at sub-index @p off: 1 octet, 2
 * below 128, 3 from 128 (_dw1000_spi_header(), dw1000.c). */
#define HDR(off)   ((off) == 0 ? 1u : (off) < 128 ? 2u : 3u)

/* One access of @p n octets at sub-index @p off. */
#define ACC(off, n) (HDR(off) + (uint32_t)(n))

/* SYS_STATUS, SYS_MASK, TX_FCTRL, RX_FINFO, RX_TTCKI: 4 octets at 0. */
#define B_WORD        ACC(0, 4)
/* SYS_TIME, DX_TIME, RX_STAMP: 5 octets at 0. */
#define B_TIME        ACC(0, 5)
/* SYS_CTRL, one octet at 0: TXSTRT, TRXOFF. */
#define B_SYS_CTRL    ACC(0, 1)

/* _dw1000_tx_start() with DW1000_TX_DELAYED_START, accepted: the TX clock
 * forced (PMSC_CTRL0 read and written), the TX events cleared, SYS_CTRL,
 * HPDWARN and TXPUTE read (SYS_STATUS, 2 octets at 3); with
 * DW1000_WITH_PROFILING_TXSTRT, SYS_TIME after the SYS_CTRL write. */
#define B_TX_DELAYED  (2 * ACC(DW1000_OFF_PMSC_CTRL0, 1) + B_WORD +        \
                       B_SYS_CTRL + ACC(3, 2) +                           \
                       (DW1000_WITH_PROFILING_TXSTRT ? B_TIME : 0))

/* _dw1000_tx_arm() with no dating from the caller (dw1000_tx_start()):
 * SYS_TIME and DX_TIME read. */
#define B_TX_ARM      (2 * B_TIME)

/* dw1000_txrx_idle(), which a send makes first with rxauto: SYS_MASK read,
 * cleared and restored, TRXOFF (_dw1000_txrx_off(), dw1000_txrx.c). */
#define B_TX_IDLE     (3 * B_WORD + B_SYS_CTRL)

/* dw1000_rx_start(): the buffer sync's SYS_STATUS read (made whatever the
 * buffering, _dw1000_rx_sync_dblbuff()), then RXENAB, 2 octets of
 * SYS_CTRL. DW1000_RX_NO_DBLBUFF_SYNC leaves out the read. */
#define B_RX_ENAB     ACC(0, 2)
#define B_RX_START    (B_WORD + B_RX_ENAB)

/* dw1000_rx_get_time_tracking(): RX_TTCKI and RX_TTCKO, 4 octets each. */
#define B_TTRACK      (2 * B_WORD)

/* dw1000_read_temp_vbat(): RF_CONF at 0x11 and twice at 0x12, one octet
 * each; TC_SARC (2 octets) cleared and set; TC_SARL (2 octets) read;
 * TC_SARC cleared. */
#define B_TEMPVBAT    (ACC(0x11, 1) + 2 * ACC(0x12, 1) +                  \
                       3 * ACC(DW1000_OFF_TC_SARC, 2) +                   \
                       ACC(DW1000_OFF_TC_SARL, 2))

/* The extended send's timestamp, 40 bits: at the frame's start
 * (dxstamp), and at TS_OFFSET_IN, inside the frame as after a MAC
 * header, where its write takes a 2-octet SPI header (dxstamp10). */
#define TS_OFFSET     0u
#define TS_OFFSET_IN  10u
#define TS_LEN        5u

/* The preamble accumulation count (_dw1000_rx_get_pacc_count()): RX_FINFO,
 * and single buffered DRX_RXPACC_NOSAT, which double buffered is the
 * driver's sample. */
static uint32_t
b_pacc(const dw1000_t *dw)
{
    return B_WORD +
           (dw->config->dblbuff ? 0 : ACC(DW1000_OFF_DRX_RXPACC_NOSAT, 2));
}

/* dw1000_rx_get_power_estimate(): the count, then, when it leaves an
 * estimate (@p full), FP_AMPL1, FP_AMPL2, FP_AMPL3 and CIR_PWR. */
static uint32_t
b_power(const dw1000_t *dw, bool full)
{
    return b_pacc(dw) +
           (full ? ACC(DW1000_OFF_RX_TIME_FP_AMPL1, 2) +
                   ACC(DW1000_OFF_RX_FQUAL_FP_AMPL2, 2) +
                   ACC(DW1000_OFF_RX_FQUAL_FP_AMPL3, 2) +
                   ACC(DW1000_OFF_RX_FQUAL_CIR_PWR, 2)
                 : 0);
}

/* dw1000_rx_get_carrier_drift(): DRX_CAR_INT single buffered; double
 * buffered the driver's sample, and with rxauto no read at all. */
static uint32_t
b_carrier(const dw1000_t *dw)
{
    return dw->config->dblbuff ? 0
                               : ACC(DW1000_OFF_DRX_CAR_INT,
                                     DW1000_LEN_DRX_CAR_INT);
}

/* dw1000_rx_get_diagnostics(): RXPACC and RXPACC_NOSAT as the count reads
 * them, FP_INDEX, FP_AMPL1, STD_NOISE, FP_AMPL2, FP_AMPL3, CIR_PWR. */
static uint32_t
b_diag(const dw1000_t *dw)
{
    return b_pacc(dw) +
           ACC(DW1000_OFF_RX_TIME_FP_INDEX, 2) +
           ACC(DW1000_OFF_RX_TIME_FP_AMPL1, 2) +
           ACC(DW1000_OFF_RX_FQUAL_STD_NOISE, 2) +
           ACC(DW1000_OFF_RX_FQUAL_FP_AMPL2, 2) +
           ACC(DW1000_OFF_RX_FQUAL_FP_AMPL3, 2) +
           ACC(DW1000_OFF_RX_FQUAL_CIR_PWR, 2);
}

/* The send's idle check (_dw1000_tx_idle(), dw1000_send.c), the
 * transmitter free and the receiver off: nothing, or with rxauto the
 * idle. */
static uint32_t
b_tx_idle(const dw1000_t *dw)
{
    return dw->config->rxauto ? B_TX_IDLE : 0;
}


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

/* The chip the hook of rx_ok counts on: the run's. */
static dw1000_t *spt_dw;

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
/* The suite's: called around each timed call, outside the time (with
 * the chip's clock, inside its two reads, so that they are not counted);
 * and with each sample kept, before and after the empty median is taken
 * off. */
void _dw1000_probe_spitime_hook(const char *op, bool begin);
void _dw1000_probe_spitime_sample(const char *op, uint32_t raw_ns,
                                  uint32_t net_ns);
#define SPT_HOOK(op, begin) _dw1000_probe_spitime_hook(op, begin)
#define SPT_SAMPLE(op, raw, net) _dw1000_probe_spitime_sample(op, raw, net)
/* And with the SPI span and the count, per timed call: the transfers the
 * span saw and the accesses the count did. */
void _dw1000_probe_spitime_span(const char *op, uint32_t transfers,
                                uint32_t accesses);
#else
#define SPT_HOOK(op, begin) do { } while (0)
#define SPT_SAMPLE(op, raw, net) do { (void)(raw); (void)(net); } while (0)
#endif

/* What became of a sample: the call returned as it should (ok); a send
 * whose completion never came, taken back by TRXOFF (unfinished); a
 * pass that took something else than the event it waited for (other). */
enum { SPT_OK, SPT_UNFINISHED, SPT_OTHER, SPT_AIRED };
static const char *const spt_outcome_name[] = {
    "ok", "unfinished", "other", "aired",
};

/* The model of an operation whose octets the source model does not
 * follow (the event pass): its octets are the count's alone, `-`
 * without DW1000_WITH_SPI_COUNT. */
#define SPT_LIVE UINT32_MAX

/* The diagnostic run's metrics: instructions, cycles, bus time. */
enum { SPT_X_INSTR, SPT_X_CYCLES, SPT_X_BUS, SPT_NX };

/* The SPI span, in a diagnostic run of a build that has it. */
#define SPT_SPAN (DW1000_PROBE_SPITIME_EXTRAS && DW1000_WITH_PROFILING_SPI)

/* Which span of the sample its metrics cover, as its time does: the
 * timed call; the callback, between the hook's two marks; the call less
 * the callback; the call's start to the callback's. */
enum { SPT_V_CALL, SPT_V_CB, SPT_V_DRIVER, SPT_V_TO_CB };

/* The metrics at one instant: the counters (UINT64_MAX for one the host
 * lacks) and the span's cycles and transfers since the call began. */
struct spt_mark {
    uint64_t instr, cycles;
    uint64_t bus;
    uint32_t transfers;
};

/* The marks: the call's begin and end, the callback's begin and end. */
enum { SPT_M_BEGIN, SPT_M_END, SPT_M_CB0, SPT_M_CB1, SPT_NM };

struct spt {
    dw1000_t   *dw;
    bool        chip;        /* timed on SYS_TIME                      */
    const char *op;          /* the operation being sampled            */
    uint64_t    ticks;       /* the last sample, on the clock          */
    uint32_t    octets;      /* its octets and accesses, as counted
                                (DW1000_WITH_SPI_COUNT)                */
    uint32_t    accesses;
    uint8_t     outcome;     /* SPT_OK, or what else became of it       */
    bool        ticks_chip;  /* the sample's ticks are the chip's, the
                                run's clock whichever: a latency       */
    bool        no_event;    /* the sample waited and no event came     */
    uint32_t    mask;        /* the interrupts the chip holds enabled   */
    uint32_t    event_us;    /* a pass operation's wait for its event   */
    uint32_t    empty_ns;    /* the empty line's median: taken off every
                                other sample, either clock             */
    uint8_t     frame[127];  /* what the writes and the sends carry    */
    uint8_t     rx[127];     /* where the reads land                   */
#if DW1000_PROBE_SPITIME_EXTRAS
    bool        counters;    /* the counters run (dw1000_counters_open) */
    bool        span;        /* the SPI span runs                       */
    bool        timing;      /* inside a timed call: the hooks mark     */
    uint8_t     view;        /* the operation's span: SPT_V_*           */
    uint8_t     marked;      /* the marks taken, a bit per SPT_M_*      */
    uint64_t    span_cyc;    /* the span so far in the call: its cycles */
    uint32_t    span_cnt;    /*  and its transfers                      */
    struct spt_mark at[SPT_NM];
    uint32_t    empty_x[SPT_NX]; /* the empty line's medians            */
#endif
};

/* The run's, for the callbacks' hooks. */
static struct spt *spt_cur;

#if DW1000_PROBE_SPITIME_EXTRAS
/* The span closed: what it held added to the call's. */
static void
spt_span_close(struct spt *s)
{
#if SPT_SPAN
    uint32_t c, n;

    dw1000_spi_span_close(s->dw, &c, &n, NULL);  /* octets: the count's */
    s->span_cyc += c;
    s->span_cnt += n;
#else
    (void)s;
#endif
}

static void
spt_span_open(struct spt *s)
{
#if SPT_SPAN
    dw1000_spi_span_open(s->dw);
#else
    (void)s;
#endif
}

/* Mark @p i: the counters read, and the span's so far. */
static void
spt_mark(struct spt *s, unsigned i)
{
    struct spt_mark *m = &s->at[i];

    m->bus       = s->span_cyc;
    m->transfers = s->span_cnt;
    if (s->counters)
        dw1000_counters_read(&m->instr, &m->cycles);
    else
        m->instr = m->cycles = UINT64_MAX;
    s->marked |= (uint8_t)(1u << i);
}

/* Before the clock's first read: the counters' first reading. */
static void
spt_x_begin(struct spt *s)
{
    if (!s->counters && !s->span)
        return;
    s->marked   = 0;
    s->span_cyc = 0;
    s->span_cnt = 0;
    s->timing   = true;
    spt_mark(s, SPT_M_BEGIN);
}

/* After the clock's last read: the last one. */
static void
spt_x_end(struct spt *s)
{
    if (!s->counters && !s->span)
        return;
    spt_mark(s, SPT_M_END);
    s->timing = false;
}

/* Inside the clock's reads, around the call: the span. */
static void
spt_x_open(struct spt *s)
{
    if (s->span)
        spt_span_open(s);
}

static void
spt_x_close(struct spt *s)
{
    if (s->span)
        spt_span_close(s);
}

/* A callback's hook, at its start (@p begin) or its end: the span cut
 * there and the counters read, when the operation's metrics cover a
 * part of the call. */
static void
spt_x_cb(bool begin)
{
    struct spt *s = spt_cur;

    if (s == NULL || !s->timing || s->view == SPT_V_CALL)
        return;
    if (s->span) {
        spt_span_close(s);
        spt_span_open(s);
    }
    spt_mark(s, begin ? SPT_M_CB0 : SPT_M_CB1);
}
#define SPT_X_BEGIN(s) spt_x_begin(s)
#define SPT_X_END(s)   spt_x_end(s)
#define SPT_X_OPEN(s)  spt_x_open(s)
#define SPT_X_CLOSE(s) spt_x_close(s)
#define SPT_X_CB(b)    spt_x_cb(b)
#else
#define SPT_X_BEGIN(s) do { } while (0)
#define SPT_X_END(s)   do { } while (0)
#define SPT_X_OPEN(s)  do { } while (0)
#define SPT_X_CLOSE(s) do { } while (0)
#define SPT_X_CB(b)    do { } while (0)
#endif

/* The suite's span check: the call's transfers as the span saw them,
 * against its accesses as the count did. */
#if DW1000_PROBE_SPITIME_TEST_HOOK && SPT_SPAN && DW1000_WITH_SPI_COUNT
#define SPT_SPAN_HOOK(s)                                                \
    do {                                                                \
        if ((s)->span)                                                  \
            _dw1000_probe_spitime_span((s)->op, (s)->span_cnt,          \
                                       (s)->accesses);                  \
    } while (0)
#else
#define SPT_SPAN_HOOK(s) do { } while (0)
#endif

/* The driver's SPI count around the call (DW1000_WITH_SPI_COUNT): two
 * loads, no SPI, so inside the chip's clock reads and outside the
 * host's, where they would add to the time. */
#if DW1000_WITH_SPI_COUNT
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
#else
#define SPT_COUNT_BEGIN(s) do { } while (0)
#define SPT_COUNT_END(s)   do { } while (0)
#endif

/* The call, timed: the clock read before and after, nothing else. The
 * chip's two SYS_TIME reads are outside the hook's window and the
 * count's, so that the octets counted are the call's own. In a
 * diagnostic run the counters are read just outside the host clock's
 * reads (inside the chip's), and the SPI span is open just around the
 * call. */
#define SPT_TIME(s, ...)                                                \
    do {                                                                \
        if ((s)->chip) {                                                \
            const uint64_t c0_ = dw1000_get_system_time((s)->dw);       \
            SPT_HOOK((s)->op, true);                                    \
            SPT_COUNT_BEGIN(s);                                         \
            SPT_X_BEGIN(s);                                             \
            SPT_X_OPEN(s);                                              \
            __VA_ARGS__;                                                \
            SPT_X_CLOSE(s);                                             \
            SPT_X_END(s);                                               \
            SPT_COUNT_END(s);                                           \
            SPT_SPAN_HOOK(s);                                           \
            SPT_HOOK((s)->op, false);                                   \
            const uint64_t c1_ = dw1000_get_system_time((s)->dw);       \
            (s)->ticks = (c1_ - c0_) & SPT_CLOCK_MASK;                  \
        } else {                                                        \
            SPT_HOOK((s)->op, true);                                    \
            SPT_COUNT_BEGIN(s);                                         \
            SPT_X_BEGIN(s);                                             \
            const uint32_t t0_ = spt_clock();                           \
            SPT_X_OPEN(s);                                              \
            __VA_ARGS__;                                                \
            SPT_X_CLOSE(s);                                             \
            const uint32_t t1_ = spt_clock();                           \
            SPT_X_END(s);                                               \
            SPT_COUNT_END(s);                                           \
            SPT_SPAN_HOOK(s);                                           \
            SPT_HOOK((s)->op, false);                                   \
            (s)->ticks = (uint32_t)(t1_ - t0_);                         \
        }                                                               \
    } while (0)


/*======================================================================*/
/* Between the samples                                                  */
/*======================================================================*/

/* A send started: its completion waited for, so that the transmitter is
 * free for the next sample (no SPI read in _dw1000_tx_on_air()); taken
 * back by TRXOFF if none comes, and the sample marked unfinished: the
 * call's time stands, on a path of its own (outcome=unfinished). */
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
static uint32_t
op_empty(struct spt *s)
{
    SPT_TIME(s, (void)0);
    return 0;
}

static uint32_t
op_finfo(struct spt *s)
{
    size_t length;
    bool   ranging;

    SPT_TIME(s, dw1000_rx_get_frame_info(s->dw, &length, &ranging));
    return B_WORD;
}

static uint32_t
spt_rxread(struct spt *s, size_t n)
{
    SPT_TIME(s, dw1000_rx_read_frame_data(s->dw, s->rx, n, 0));
    return ACC(0, n);
}

static uint32_t op_rxread12(struct spt *s)  { return spt_rxread(s, 12);  }
static uint32_t op_rxread36(struct spt *s)  { return spt_rxread(s, 36);  }
static uint32_t op_rxread127(struct spt *s) { return spt_rxread(s, 127); }

static uint32_t
spt_txwrite(struct spt *s, size_t n)
{
    SPT_TIME(s, dw1000_tx_write_frame_data(s->dw, s->frame, n, 0));
    return ACC(0, n);
}

static uint32_t op_txwrite12(struct spt *s)  { return spt_txwrite(s, 12);  }
static uint32_t op_txwrite36(struct spt *s)  { return spt_txwrite(s, 36);  }
static uint32_t op_txwrite127(struct spt *s) { return spt_txwrite(s, 127); }

static uint32_t
op_rxstamp(struct spt *s)
{
    uint64_t t;

    SPT_TIME(s, t = dw1000_rx_get_rmarker_time(s->dw));
    (void)t;
    return B_TIME;
}

/* SYS_STATUS, 4 octets: the read of dw1000_pending_interrupt(). */
static uint32_t
op_status(struct spt *s)
{
    bool pending;

    SPT_TIME(s, pending = dw1000_pending_interrupt(s->dw));
    (void)pending;
    return B_WORD;
}

static uint32_t
op_fctrl(struct spt *s)
{
    int rc;

    SPT_TIME(s, rc = dw1000_tx_fctrl(s->dw, 12 + DW1000_CRC_LENGTH, 0,
                                     DW1000_TX_IMMEDIATE));
    return rc == 0 ? B_WORD : 0;
}

static uint32_t
op_txstart(struct spt *s)
{
    const uint32_t before = _dw1000_probe_tx_count();
    int rc;

    SPT_TIME(s, rc = dw1000_tx_start(s->dw, DW1000_TX_IMMEDIATE));
    if (rc != 0)
        return 0;
    spt_tx_wait(s, before);
    return B_SYS_CTRL;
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
static uint32_t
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
    return rc == 0 ? B_TIME + B_TX_DELAYED + B_TX_ARM : 0;
}

#if DW1000_WITH_EXTENDED_SEND
/* The delayed tx role's send (solo.c): the frame, its frame control, the
 * dating SYS_TIME read, DX_TIME, the timestamp, the delayed start; then
 * taken back by TRXOFF. No retry: a late one is dropped. */
static uint32_t
spt_dxstamp(struct spt *s, size_t ts_offset)
{
    const uint32_t lead =
        (uint32_t)DW1000_USEC_TO_CLOCK((uint64_t)SPT_LEAD_US);
    uint8_t frame[DW1000_PROBE_SPITIME_FRAME_LEN];
    int rc;

    const dw1000_time_t armed = dw1000_now();
    memcpy(frame, s->frame, sizeof(frame));
    SPT_TIME(s, rc = dw1000_tx_extended_send(s->dw, frame, sizeof(frame),
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP              |
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT        |
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
                     DW1000_TX_DELAYED_DELAY                        |
                     DW1000_TX_DELAYED_RETRY_DELAY,
                     ts_offset, lead, (uint32_t)0));
    spt_takeback(s, armed);
    if (rc != 0)
        return 0;
    return b_tx_idle(s->dw) + ACC(0, sizeof(frame)) + B_WORD +
           B_TIME + B_TIME + ACC(ts_offset, TS_LEN) + B_TX_DELAYED +
           /* the latency sample's SYS_TIME read */
           (DW1000_WITH_PROFILING ? B_TIME : 0);
}

static uint32_t
op_dxstamp(struct spt *s)
{
    return spt_dxstamp(s, TS_OFFSET);
}

static uint32_t
op_dxstamp10(struct spt *s)
{
    return spt_dxstamp(s, TS_OFFSET_IN);
}
#endif

static uint32_t
op_rxstart(struct spt *s)
{
    int rc;

    SPT_TIME(s, rc = dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE));
    dw1000_txrx_off(s->dw);
    return rc >= 0 ? B_RX_START : 0;
}

static uint32_t
op_rxstart_nosync(struct spt *s)
{
    int rc;

    SPT_TIME(s, rc = dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE |
                                            DW1000_RX_NO_DBLBUFF_SYNC));
    dw1000_txrx_off(s->dw);
    return rc >= 0 ? B_RX_ENAB : 0;
}

static uint32_t
op_drift(struct spt *s)
{
    double d;

    SPT_TIME(s, d = dw1000_rx_get_clock_drift(s->dw));
    (void)d;
    return B_TTRACK;
}

static uint32_t
op_power(struct spt *s)
{
    double signal, firstpath;

    SPT_TIME(s, dw1000_rx_get_power_estimate(s->dw, &signal, &firstpath));
    return b_power(s->dw, !(isinf(signal) && signal < 0));
}

static uint32_t
op_tempvbat(struct spt *s)
{
    int16_t  temp;
    uint16_t vbat;
    bool     ok;

    SPT_TIME(s, ok = dw1000_read_temp_vbat(s->dw, &temp, &vbat));
    return ok ? B_TEMPVBAT : 0;
}

/* The read-out of a frame in rx_ok, as capture_rx_frame() (capture.c)
 * makes it: the same calls, in the same order. */
static uint32_t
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
    return ACC(0, DW1000_PROBE_SPITIME_FRAME_LEN) + B_TIME +
           b_power(dw, !(isinf(signal) && signal < 0)) + B_TTRACK +
           b_carrier(dw) + b_diag(dw);
}

/* The tx role's send (solo.c): dw1000_tx_send(), at once. */
static uint32_t
op_txframe(struct spt *s)
{
    const uint32_t before = _dw1000_probe_tx_count();
    int rc;

    SPT_TIME(s, rc = dw1000_tx_send(s->dw, s->frame,
                                    DW1000_PROBE_SPITIME_FRAME_LEN,
                                    DW1000_TX_IMMEDIATE));
    if (rc != 0)
        return 0;
    spt_tx_wait(s, before);
    return b_tx_idle(s->dw) + ACC(0, DW1000_PROBE_SPITIME_FRAME_LEN) +
           B_WORD + B_SYS_CTRL;
}

/*----------------------------------------------------------------------*/
/* The event pass                                                       */
/*----------------------------------------------------------------------*/

/* The probe's pass masks the chip's interrupts around the driver's call
 * (capture.c, _dw1000_probe_events_pass()): what that costs, the two
 * dw1000_interrupt() calls, each a read-modify-write of SYS_MASK. */
static uint32_t
op_irqmask(struct spt *s)
{
    SPT_TIME(s, { dw1000_interrupt(s->dw, s->mask, false);
                  dw1000_interrupt(s->dw, s->mask, true); });
    return SPT_LIVE;
}

/* rx_ok's span inside the pass, on the host clock, and its octets: set
 * by the hook capture.c calls around the read-out (and, single
 * buffered, the re-arm after it). */
static struct {
    uint32_t t0, t1;
    uint32_t o0, o1, a0, a1;
    bool     seen;
} spt_cb;

static void
spt_rx_ok_hook(bool begin)
{
    if (begin) {
        SPT_X_CB(true);
#if DW1000_WITH_SPI_COUNT
        dw1000_spi_count_get(spt_dw, &spt_cb.o0, &spt_cb.a0);
#endif
        spt_cb.t0 = spt_clock();
        return;
    }
    spt_cb.t1 = spt_clock();
#if DW1000_WITH_SPI_COUNT
    dw1000_spi_count_get(spt_dw, &spt_cb.o1, &spt_cb.a1);
#endif
    SPT_X_CB(false);
    spt_cb.seen = true;
}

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
    spt_cb.seen = false;
    dw1000_interrupt(s->dw, s->mask, false);
    SPT_TIME(s, (void)dw1000_process_events(s->dw));
    dw1000_interrupt(s->dw, s->mask, true);
    return true;
}

/* A send's completion: dw1000_tx_send() at once, untimed, then the pass
 * that reports it. Refused if no event came, the send taken back: no
 * pass was timed; other if the pass did not report the send. */
static uint32_t
op_txdone(struct spt *s)
{
    const uint32_t before = _dw1000_probe_tx_count();

    if (dw1000_tx_send(s->dw, s->frame, DW1000_PROBE_SPITIME_FRAME_LEN,
                       DW1000_TX_IMMEDIATE) != 0)
        return 0;
    if (!spt_pass(s)) {
        dw1000_txrx_off(s->dw);
        _dw1000_probe_events_pass(s->dw);
        return 0;
    }
    if (_dw1000_probe_tx_count() == before)
        s->outcome = SPT_OTHER;
    return SPT_LIVE;
}

/* The receiver up, any sender's frames arriving, rx_ok re-arming it as a
 * stack does (single buffered; double buffered the driver does), with
 * the probe's read-out or the minimal one. */
static void
spt_rx_up(struct spt *s, bool minimal)
{
    _dw1000_probe_capture_minimal_set(minimal);
    _dw1000_probe_rx_ok_hook_set(spt_rx_ok_hook);
    _dw1000_probe_rearm_set(true);
    (void)dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE);
}
static void spt_rx_up_full(struct spt *s) { spt_rx_up(s, false); }
static void spt_rx_up_min(struct spt *s)  { spt_rx_up(s, true);  }

static void
spt_rx_down(struct spt *s)
{
    dw1000_txrx_off(s->dw);
    _dw1000_probe_events_pass(s->dw);
    _dw1000_probe_rearm_set(false);
    _dw1000_probe_rx_ok_hook_set(NULL);
    _dw1000_probe_capture_minimal_set(false);
}

/* Which span of a reception pass a sample keeps. */
enum { SPT_RX_PASS, SPT_RX_DRIVER, SPT_RX_CALLBACK };

/* A frame's pass, one of three views of it: the whole pass, rx_ok
 * (the read-out, and single buffered the re-arm), or the driver's part,
 * the whole less rx_ok. Refused when no event came; other when the
 * pass reported no frame. */
static uint32_t
spt_rx(struct spt *s, int view)
{
    const uint32_t before = _dw1000_probe_rx_count();

    if (!spt_pass(s))
        return 0;
    if (_dw1000_probe_rx_count() == before || !spt_cb.seen) {
        s->outcome = SPT_OTHER;
        return SPT_LIVE;
    }
    const uint32_t cb_ticks = spt_cb.t1 - spt_cb.t0;
#if DW1000_WITH_SPI_COUNT
    const uint32_t cb_oct = spt_cb.o1 - spt_cb.o0;
    const uint32_t cb_acc = spt_cb.a1 - spt_cb.a0;
#else
    const uint32_t cb_oct = 0, cb_acc = 0;
#endif
    switch (view) {
    case SPT_RX_CALLBACK:
        s->ticks    = cb_ticks;
        s->octets   = cb_oct;
        s->accesses = cb_acc;
        break;
    case SPT_RX_DRIVER:
        s->ticks    = s->ticks > cb_ticks ? s->ticks - cb_ticks : 0;
        s->octets  -= cb_oct;
        s->accesses -= cb_acc;
        break;
    default:
        break;
    }
    return SPT_LIVE;
}

static uint32_t op_rxpass(struct spt *s)   { return spt_rx(s, SPT_RX_PASS); }
static uint32_t op_rxdriver(struct spt *s) { return spt_rx(s, SPT_RX_DRIVER); }
static uint32_t op_rxcb(struct spt *s) { return spt_rx(s, SPT_RX_CALLBACK); }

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
    if (spt_lat.mode == SPT_LAT_EOF) {
        if (begin) {
            SPT_X_CB(true);
            spt_lat.sys  = dw1000_get_system_time(spt_dw);
            spt_lat.seen = true;
        }
        return;
    }
    if (begin) {
        SPT_X_CB(true);
        spt_lat.t0 = spt_clock();
        return;
    }
    /* The reply a responder makes from rx_ok: the extended send, its
     * timestamp inside the frame, dated from its own SYS_TIME read. */
    uint8_t frame[DW1000_PROBE_SPITIME_FRAME_LEN];

    memset(frame, 0x5a, sizeof(frame));
    spt_lat.armed = dw1000_now();
#if DW1000_WITH_EXTENDED_SEND
    spt_lat.rc = dw1000_tx_extended_send(spt_dw, frame, sizeof(frame),
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP              |
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT        |
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
                     DW1000_TX_DELAYED_DELAY,
                     (size_t)TS_OFFSET_IN,
                     (uint32_t)DW1000_USEC_TO_CLOCK((uint64_t)SPT_LEAD_US),
                     (uint32_t)0);
#else
    spt_lat.rc = -1;
#endif
    spt_lat.t1   = spt_clock();
    SPT_X_CB(false);
    spt_lat.seen = true;
}

static void
spt_lat_tx_hook(bool begin)
{
    if (!begin)
        return;
    SPT_X_CB(true);
    spt_lat.sys   = dw1000_get_system_time(spt_dw);
    spt_lat.stamp = dw1000_tx_get_rmarker_time(spt_dw);
    spt_lat.seen  = true;
}

/* The sample's time, a latency, @p end less @p start, in chip ticks.
 * Negative (past half the 40-bit period) when the stamps do not hold:
 * the sample is then outcome other and keeps the pass's time, on the
 * run's clock, as every other-outcome sample does. */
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

/* rx_ok's hook in end-of-frame mode, the minimal read-out, re-armed as a
 * stack does. */
static void
spt_eof_rx_up(struct spt *s)
{
    spt_lat.mode = SPT_LAT_EOF;
    _dw1000_probe_capture_minimal_set(true);
    _dw1000_probe_rx_ok_hook_set(spt_lat_rx_hook);
    _dw1000_probe_rearm_set(true);
    (void)dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE);
}

/* End of a received frame to rx_ok: SYS_TIME as rx_ok begins, less the
 * frame's RMARKER (RX_STAMP with the receive antenna delay put back)
 * and the air after it, in chip ticks; the interrupt, the host's wake
 * and the pass's first reads. */
static uint32_t
op_eof2cb_rx(struct spt *s)
{
    const uint32_t before = _dw1000_probe_rx_count();
    struct rx_capture f;

    spt_lat.seen = false;
    if (!spt_pass(s))
        return 0;
    if (_dw1000_probe_rx_count() == before || !spt_lat.seen) {
        s->outcome = SPT_OTHER;
        return SPT_LIVE;
    }
    _dw1000_probe_rx_frame_at(_dw1000_probe_rx_count() - 1, &f);
    const uint64_t rmarker = f.rx_time + s->dw->config->rx_antenna_delay;
    spt_lat_set(s, spt_lat.sys, rmarker + spt_air_after(s->dw, f.length));
    return SPT_LIVE;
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
 * after it. The send, the wait and the pass are the txdone operation's. */
static uint32_t
op_eof2cb_tx(struct spt *s)
{
    const uint32_t before = _dw1000_probe_tx_count();

    spt_lat.seen = false;
    if (dw1000_tx_send(s->dw, s->frame, DW1000_PROBE_SPITIME_FRAME_LEN,
                       DW1000_TX_IMMEDIATE) != 0)
        return 0;
    if (!spt_pass(s)) {
        dw1000_txrx_off(s->dw);
        _dw1000_probe_events_pass(s->dw);
        return 0;
    }
    if (_dw1000_probe_tx_count() == before || !spt_lat.seen) {
        s->outcome = SPT_OTHER;
        return SPT_LIVE;
    }
    const uint64_t rmarker = spt_lat.stamp - s->dw->config->tx_antenna_delay;
    spt_lat_set(s, spt_lat.sys,
                rmarker + spt_air_after(s->dw,
                                        DW1000_PROBE_SPITIME_FRAME_LEN +
                                        DW1000_CRC_LENGTH));
    return SPT_LIVE;
}

/* The receiver up for the turnaround: the minimal read-out, then rx_ok
 * makes the reply; not re-armed by rx_ok, since the reply holds the
 * transmitter: the sample takes the reply back and re-arms. */
static void
spt_turn_up(struct spt *s)
{
    spt_lat.mode = SPT_LAT_TURN;
    _dw1000_probe_capture_minimal_set(true);
    _dw1000_probe_rx_ok_hook_set(spt_lat_rx_hook);
    (void)dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE);
}

/* rx_ok's start to its reply accepted, on the host clock: the read-out
 * and the extended send, as a responder makes them. The reply, set
 * SPT_LEAD_US out, is taken back by TRXOFF, outcome aired when that came
 * too near its instant. Refused when the chip found the reply late. */
static uint32_t
op_turnaround(struct spt *s)
{
    const uint32_t before = _dw1000_probe_rx_count();

    spt_lat.seen = false;
    if (!spt_pass(s))
        return 0;
    if (spt_lat.seen && spt_lat.rc == 0)
        spt_takeback(s, spt_lat.armed);
    else
        dw1000_txrx_off(s->dw);
    _dw1000_probe_events_pass(s->dw);
    (void)dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE);
    if (_dw1000_probe_rx_count() == before || !spt_lat.seen) {
        s->outcome = SPT_OTHER;
        return SPT_LIVE;
    }
    if (spt_lat.rc != 0)
        return 0;
    s->ticks = spt_lat.t1 - spt_lat.t0;
    return SPT_LIVE;
}

static void
spt_lat_down(struct spt *s)
{
    spt_rx_down(s);
    spt_lat.mode = SPT_LAT_NONE;
}

struct spt_op {
    const char *name;
    void      (*setup)(struct spt *s);   /* once, before the samples */
    uint32_t  (*sample)(struct spt *s);  /* the octets, 0 if refused */
    void      (*teardown)(struct spt *s);/* once, after them         */
    bool        host_only;   /* timed on the host clock: left out with
                                the chip's                            */
    bool        raw_only;    /* a difference of two timed spans, each
                                with the clock's cost: not net of it  */
    uint8_t     view;        /* the span its metrics cover: SPT_V_*  */
};

/* `empty` first: its median is what either clock takes off the others. */
static const struct spt_op spt_ops[] = {
    { .name = "empty", .sample = op_empty },
    { .name = "finfo", .sample = op_finfo },
    { .name = "rxread12", .sample = op_rxread12 },
    { .name = "rxread36", .sample = op_rxread36 },
    { .name = "rxread127", .sample = op_rxread127 },
    { .name = "txwrite12", .sample = op_txwrite12 },
    { .name = "txwrite36", .sample = op_txwrite36 },
    { .name = "txwrite127", .sample = op_txwrite127 },
    { .name = "rxstamp", .sample = op_rxstamp },
    { .name = "status", .sample = op_status },
    { .name = "fctrl", .sample = op_fctrl },
    { .name = "txstart", .setup = spt_load_short, .sample = op_txstart },
    { .name = "dxstart", .setup = spt_load_short, .sample = op_dxstart },
#if DW1000_WITH_EXTENDED_SEND
    { .name = "dxstamp", .sample = op_dxstamp },
    { .name = "dxstamp10", .sample = op_dxstamp10 },
#endif
    { .name = "rxstart", .sample = op_rxstart },
    { .name = "rxstart_nosync", .sample = op_rxstart_nosync },
    { .name = "drift", .sample = op_drift },
    { .name = "power", .sample = op_power },
    { .name = "tempvbat", .sample = op_tempvbat },
    { .name = "rxframe", .sample = op_rxframe },
    { .name = "txframe", .sample = op_txframe },
    { .name = "irqmask", .sample = op_irqmask },
    { .name = "txdone", .sample = op_txdone, .host_only = true },
    { .name = "rxpass",
       .setup = spt_rx_up_full, .sample = op_rxpass, .teardown = spt_rx_down,
       .host_only = true },
    { .name = "rxdriver",
       .setup = spt_rx_up_full, .sample = op_rxdriver, .teardown = spt_rx_down,
       .host_only = true, .raw_only = true, .view = SPT_V_DRIVER },
    { .name = "rxcb",
       .setup = spt_rx_up_full, .sample = op_rxcb, .teardown = spt_rx_down,
       .host_only = true, .view = SPT_V_CB },
    { .name = "rxpass_min",
       .setup = spt_rx_up_min, .sample = op_rxpass, .teardown = spt_rx_down,
       .host_only = true },
    { .name = "rxdriver_min",
       .setup = spt_rx_up_min, .sample = op_rxdriver, .teardown = spt_rx_down,
       .host_only = true, .raw_only = true, .view = SPT_V_DRIVER },
    { .name = "rxcb_min",
       .setup = spt_rx_up_min, .sample = op_rxcb, .teardown = spt_rx_down,
       .host_only = true, .view = SPT_V_CB },
    { .name = "eof2cb_rx",
       .setup = spt_eof_rx_up, .sample = op_eof2cb_rx, .teardown = spt_lat_down,
       .raw_only = true,
       .view = SPT_V_TO_CB },
    { .name = "eof2cb_tx",
       .setup = spt_eof_tx_up, .sample = op_eof2cb_tx,
       .teardown = spt_eof_tx_down, .raw_only = true,
       .view = SPT_V_TO_CB },
    { .name = "turnaround",
       .setup = spt_turn_up, .sample = op_turnaround, .teardown = spt_lat_down,
       .host_only = true, .raw_only = true, .view = SPT_V_CB },
};


/*======================================================================*/
/* The samples and the lines                                            */
/*======================================================================*/

/* The paths one operation's samples took, told apart by their octets,
 * accesses and model, and by whether a send's completion came: one line
 * each, the most taken first. More than SPT_PATHS_MAX are refused. */
#define SPT_PATHS_MAX 8u

/* Waits in a row with no event after which a pass operation gives up. */
#define SPT_IDLE_MAX 3u

struct spt_path {
    uint32_t bytes, accesses, model;
    uint8_t  outcome;       /* SPT_OK, SPT_UNFINISHED, SPT_OTHER       */
    uint32_t n;             /* samples on the path                     */
    uint32_t mismatched;    /* of them, counted octets != model        */
    uint32_t floored;       /* of them, below the empty median: net 0  */
#if DW1000_PROBE_SPITIME_EXTRAS
    uint32_t nx[SPT_NX];    /* of them, with each metric measured       */
#endif
};

/* One operation's samples, static as the header says: the path's index
 * in the high word, the raw time in ns in the low one, so that one sort
 * groups the paths and orders each by time. */
static uint64_t spt_key[DW1000_PROBE_SPITIME_COUNT_MAX];

#if DW1000_PROBE_SPITIME_EXTRAS
/* The diagnostic run's metrics, keyed the same way: per metric, the
 * samples that have it. */
static uint64_t spt_xkey[SPT_NX][DW1000_PROBE_SPITIME_COUNT_MAX];

/* A counter from one mark to another: UINT64_MAX when either lacks it. */
static uint64_t
spt_xdiff(uint64_t a, uint64_t b)
{
    return (a == UINT64_MAX || b == UINT64_MAX) ? UINT64_MAX : b - a;
}

/* The metrics from mark @p a to mark @p b into @p v. */
static void
spt_x_span(const struct spt *s, unsigned a, unsigned b, uint64_t v[SPT_NX])
{
    v[SPT_X_INSTR]  = spt_xdiff(s->at[a].instr, s->at[b].instr);
    v[SPT_X_CYCLES] = spt_xdiff(s->at[a].cycles, s->at[b].cycles);
    v[SPT_X_BUS]    = s->span ? s->at[b].bus - s->at[a].bus : UINT64_MAX;
}

/* The sample's metrics, over the span its time covers (the operation's
 * view, when the sample took it: an outcome other keeps the whole
 * call's time, and so its metrics); UINT64_MAX for one not measured.
 * The bus time in ns. */
static void
spt_x_sample(const struct spt *s, uint64_t v[SPT_NX])
{
    const uint8_t cb   = (1u << SPT_M_CB0) | (1u << SPT_M_CB1);
    const uint8_t call = (1u << SPT_M_BEGIN) | (1u << SPT_M_END);
    uint8_t       view = s->view;
    const uint8_t need = view == SPT_V_TO_CB ? (1u << SPT_M_CB0)
                       : view == SPT_V_CALL  ? 0 : cb;

    for (unsigned k = 0; k < SPT_NX; k++)
        v[k] = UINT64_MAX;
    if ((!s->counters && !s->span) || (s->marked & call) != call)
        return;
    if (s->outcome != SPT_OK || (s->marked & need) != need)
        view = SPT_V_CALL;
    switch (view) {
    case SPT_V_CB:
        spt_x_span(s, SPT_M_CB0, SPT_M_CB1, v);
        break;
    case SPT_V_TO_CB:
        spt_x_span(s, SPT_M_BEGIN, SPT_M_CB0, v);
        break;
    case SPT_V_DRIVER: {
        uint64_t c[SPT_NX];

        spt_x_span(s, SPT_M_BEGIN, SPT_M_END, v);
        spt_x_span(s, SPT_M_CB0, SPT_M_CB1, c);
        for (unsigned k = 0; k < SPT_NX; k++)
            if (v[k] != UINT64_MAX)
                v[k] = v[k] > c[k] ? v[k] - c[k] : 0;
        break;
    }
    default:
        spt_x_span(s, SPT_M_BEGIN, SPT_M_END, v);
        break;
    }
#if SPT_SPAN
    if (v[SPT_X_BUS] != UINT64_MAX)
        v[SPT_X_BUS] = v[SPT_X_BUS] > UINT64_MAX / 1000000000u
                     ? (uint64_t)UINT32_MAX
                     : v[SPT_X_BUS] * 1000000000u / _dw1000_cycles_hz();
#endif
}
#endif

/* The median and the p99 of a metric's @p m samples in @p key, sorted,
 * net of @p off, floored at 0, into @p med and @p p99; `-` for none. */
static void
spt_metric(const uint64_t *key, uint32_t m, uint32_t off, char *med,
           char *p99, size_t len)
{
    if (m == 0) {
        snprintf(med, len, "-");
        snprintf(p99, len, "-");
        return;
    }
    const uint32_t r50 = (uint32_t)key[(m + 1) / 2 - 1];
    const uint32_t r99 = (uint32_t)key[((uint64_t)m * 99 + 99) / 100 - 1];

    snprintf(med, len, "%" PRIu32, r50 > off ? r50 - off : 0u);
    snprintf(p99, len, "%" PRIu32, r99 > off ? r99 - off : 0u);
}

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
 * stopped in WFI); the chip's and dw1000_now() are elapsed. */
static const char *
spt_clock_kind(bool chip)
{
    if (chip || !DW1000_CYCLE_CLOCK)
        return "elapsed";
#if defined(DW1000_CYCLE_CLOCK_ELAPSED)
    return DW1000_CYCLE_CLOCK_ELAPSED ? "elapsed" : "cpu";
#else
    return "-";
#endif
}

static void
spt_banner(const struct dw1000_probe_spitime_params *p, uint32_t hz,
           bool chip, bool framed, bool counters,
           const struct dw1000_probe_origin *o,
           void (*emit_line)(const char *line))
{
    char line[DW1000_PROBE_RECORD_MAX];
    char hz_s[12];

    snprintf(hz_s, sizeof(hz_s), "%" PRIu32, hz);

    snprintf(line, sizeof(line),
             "SPITIME count=%" PRIu32 " clock=%s clock_hz=%s clock_kind=%s"
             " frame=%d opt=%s sched=%s governor=%s counters=%d driver=%s"
             " app=%s firmware=%s node=%s role=" DW1000_PROBE_ROLE_FMT " run=-",
             p->count, chip ? "chip" : "host", chip ? "-" : hz_s,
             spt_clock_kind(chip), framed ? 1 : 0, fmt_str(p->opt),
             fmt_str(p->sched), fmt_str(p->governor), counters ? 1 : 0,
             DW1000_VERSION_FULL, fmt_str(p->app),
             fmt_str(p->firmware), fmt_str(o->node),
             DW1000_PROBE_ROLE_ARGS(o->role));
    emit_line(line);
}

/* The index of the path @p b, @p a, @p m, @p outcome in @p paths,
 * added if new; SPT_PATHS_MAX when the table is full. */
static uint32_t
spt_path_of(struct spt_path *paths, uint32_t *npaths, uint32_t b,
            uint32_t a, uint32_t m, uint8_t outcome)
{
    for (uint32_t i = 0; i < *npaths; i++)
        if (paths[i].bytes == b && paths[i].accesses == a &&
            paths[i].model == m && paths[i].outcome == outcome)
            return i;
    if (*npaths == SPT_PATHS_MAX)
        return SPT_PATHS_MAX;
    paths[*npaths] = (struct spt_path){
        .bytes = b, .accesses = a, .model = m, .outcome = outcome,
    };
    return (*npaths)++;
}

/* The diagnostic metrics of one path: per metric, its samples sorted
 * (@p key), how many (@p n, 0 for none) and the empty median taken off
 * (@p off). */
struct spt_xline {
    const uint64_t *key[SPT_NX];
    uint32_t        n[SPT_NX];
    uint32_t        off[SPT_NX];
};

/* One SPIOP line: @p path of @p op, ranked @p rank of @p npaths, its raw
 * times sorted in @p key, net of @p off, and its metrics @p x. */
static void
spt_line(const struct spt_op *op, uint32_t rank, uint32_t npaths,
         const struct spt_path *path, const uint64_t *key, uint32_t refused,
         uint32_t off, const struct spt_xline *x,
         const struct dw1000_probe_origin *o,
         void (*emit_line)(const char *line))
{
    char line[DW1000_PROBE_RECORD_MAX];
    char acc_s[12], model_s[12], mm_s[12], bytes_s[12];
    char xmed[SPT_NX][12], xp99[SPT_NX][12];
    const bool counted = DW1000_WITH_SPI_COUNT;
    const uint32_t n = path->n;

    for (unsigned k = 0; k < SPT_NX; k++)
        spt_metric(x->key[k], x->n[k], x->off[k], xmed[k], xp99[k],
                   sizeof(xmed[k]));

    /* Nearest rank: the ceil(n/2)-th and the ceil(0.99 n)-th. Net is raw
     * less the empty median, floored at 0: monotone, so the ranks hold. */
    const uint32_t med = (n + 1) / 2;
    const uint32_t p99 = (uint32_t)(((uint64_t)n * 99 + 99) / 100);
#define SPT_RAW(i)  ((uint32_t)key[(i)])
#define SPT_NET(i)  (SPT_RAW(i) > off ? SPT_RAW(i) - off : 0u)

    snprintf(acc_s, sizeof(acc_s), "%" PRIu32, path->accesses);
    snprintf(model_s, sizeof(model_s), "%" PRIu32, path->model);
    snprintf(bytes_s, sizeof(bytes_s), "%" PRIu32, path->bytes);
    /* An operation the model does not follow: its octets are the
     * count's, none without it. */
    const bool live = path->model == SPT_LIVE;
    snprintf(mm_s, sizeof(mm_s), "%" PRIu32, path->mismatched);
    snprintf(line, sizeof(line),
             "SPIOP op=%s path=%" PRIu32 " paths=%" PRIu32
             " bytes=%s accesses=%s src=%s model=%s mismatch=%s"
             " outcome=%s count=%" PRIu32 " refused=%" PRIu32
             " floored=%" PRIu32
             " median_ns=%" PRIu32 " p99_ns=%" PRIu32 " min_ns=%" PRIu32
             " max_ns=%" PRIu32 " raw_median_ns=%" PRIu32
             " raw_p99_ns=%" PRIu32 " instr_median=%s instr_p99=%s"
             " cycles_median=%s cycles_p99=%s bus_median_ns=%s"
             " bus_p99_ns=%s node=%s"
             " role=" DW1000_PROBE_ROLE_FMT " run=-",
             op->name, rank, npaths, counted || !live ? bytes_s : "-",
             counted ? acc_s : "-", counted ? "bus" : "source",
             counted && !live ? model_s : "-", counted ? mm_s : "-",
             spt_outcome_name[path->outcome], n, refused,
             path->floored,
             SPT_NET(med - 1), SPT_NET(p99 - 1), SPT_NET(0), SPT_NET(n - 1),
             SPT_RAW(med - 1), SPT_RAW(p99 - 1),
             xmed[SPT_X_INSTR], xp99[SPT_X_INSTR],
             xmed[SPT_X_CYCLES], xp99[SPT_X_CYCLES],
             xmed[SPT_X_BUS], xp99[SPT_X_BUS],
             fmt_str(o->node), DW1000_PROBE_ROLE_ARGS(o->role));
#undef SPT_RAW
#undef SPT_NET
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

/* The pass operations take the host clock: with the chip's they are
 * left out, no line. */
if (op->host_only && s->chip)
    return;
s->op = op->name;
if (op->setup != NULL)
    op->setup(s);
const bool     empty = op->sample == op_empty;
const uint32_t off   = empty || op->raw_only ? 0 : s->empty_ns;
#if DW1000_PROBE_SPITIME_EXTRAS
    uint32_t nx[SPT_NX] = { 0 };

    s->view = op->view;
#endif

    uint32_t idle = 0;      /* samples in a row that waited for nothing */

    for (uint32_t i = 0; i < count; i++) {
        s->outcome    = SPT_OK;
        s->ticks_chip = false;
        s->no_event   = false;
        const uint32_t m = op->sample(s);

        /* 0 is a refusal, but for `empty`, which has none. Three waits in
         * a row with no event (no sender on the air) give the operation
         * up, the rest of its samples refused: a run with no sender then
         * ends in seconds, not days. */
        if (m == 0 && !empty) {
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
#if DW1000_WITH_SPI_COUNT
        /* The octets as counted; the model, from the source, is the
         * check: a sample where the two differ is counted, and kept. */
        const uint32_t b = s->octets, a = s->accesses;
#else
        const uint32_t b = m, a = 0;
#endif
        const uint32_t pi = spt_path_of(paths, &npaths, b, a, m,
                                        s->outcome);
        if (pi == SPT_PATHS_MAX) {
            /* A ninth path: refused, its mismatch still counted */
            r->mismatched += DW1000_WITH_SPI_COUNT && m != SPT_LIVE &&
                             b != m;
            refused++;
            continue;
        }

        const uint32_t raw = spt_to_ns(s->ticks, hz,
                                       s->chip || s->ticks_chip);
        const uint32_t net = raw > off ? raw - off : 0;

        paths[pi].n++;
        paths[pi].mismatched += DW1000_WITH_SPI_COUNT && m != SPT_LIVE &&
                                b != m;
        paths[pi].floored    += off != 0 && raw < off;
        SPT_SAMPLE(op->name, raw, net);
        spt_key[kept++] = ((uint64_t)pi << 32) | raw;
#if DW1000_PROBE_SPITIME_EXTRAS
        uint64_t v[SPT_NX];

        spt_x_sample(s, v);
        for (unsigned k = 0; k < SPT_NX; k++) {
            if (v[k] == UINT64_MAX)
                continue;
            paths[pi].nx[k]++;
            spt_xkey[k][nx[k]++] = ((uint64_t)pi << 32) |
                                   (v[k] > UINT32_MAX ? UINT32_MAX : v[k]);
        }
#endif
    }
    if (op->teardown != NULL)
        op->teardown(s);
#if DW1000_PROBE_SPITIME_EXTRAS
    s->view = SPT_V_CALL;
#endif
    r->dropped += refused;
    r->kept    += kept;
    r->ops++;
    for (uint32_t i = 0; i < npaths; i++)
        r->mismatched += paths[i].mismatched;

    if (kept == 0) {
        char line[DW1000_PROBE_RECORD_MAX];

        snprintf(line, sizeof(line),
                 "SPIOP op=%s path=- paths=0 bytes=- accesses=- src=%s"
                 " model=- mismatch=- outcome=- count=0 refused=%" PRIu32
                 " floored=- median_ns=- p99_ns=- min_ns=- max_ns=-"
                 " raw_median_ns=- raw_p99_ns=-"
                 " instr_median=- instr_p99=- cycles_median=- cycles_p99=-"
                 " bus_median_ns=- bus_p99_ns=- node=%s"
                 " role=" DW1000_PROBE_ROLE_FMT " run=-",
                 op->name, DW1000_WITH_SPI_COUNT ? "bus" : "source",
                 refused, fmt_str(o->node), DW1000_PROBE_ROLE_ARGS(o->role));
        emit_line(line);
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
#if DW1000_PROBE_SPITIME_EXTRAS
    /* The same, per metric, over the samples that have it. */
    uint32_t xstart[SPT_NX][SPT_PATHS_MAX];
    for (unsigned k = 0; k < SPT_NX; k++) {
        spt_sort(spt_xkey[k], nx[k]);
        for (uint32_t i = 0, at = 0; i < npaths; i++) {
            xstart[k][i] = at;
            at += paths[i].nx[k];
        }
    }
#endif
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

        struct spt_xline x = { .n = { 0 } };
#if DW1000_PROBE_SPITIME_EXTRAS
        for (unsigned k = 0; k < SPT_NX; k++) {
            const uint32_t m = paths[best].nx[k];

            x.key[k] = &spt_xkey[k][xstart[k][best]];
            x.n[k]   = m;
            x.off[k] = empty || op->raw_only ? 0 : s->empty_x[k];
            if (empty && rank == 0)
                s->empty_x[k] = m == 0 ? 0 :
                    (uint32_t)x.key[k][(m + 1) / 2 - 1];
        }
#endif
        spt_line(op, rank, npaths, &paths[best], &spt_key[start[best]],
                 refused, off, &x, o, emit_line);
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
        .node = node_name, .role = DW1000_PROBE_ROLE_SPITIME, .run = NULL,
    };
    static struct spt s;

    /* Refused before the SETUP line: a refused run emits nothing. */
    if (p->count < 1 || p->count > DW1000_PROBE_SPITIME_COUNT_MAX ||
        (p->clock != DW1000_PROBE_SPITIME_CLOCK_HOST &&
         p->clock != DW1000_PROBE_SPITIME_CLOCK_CHIP)) {
        result.failed = true;
        return result;
    }

    const uint32_t hz   = spt_hz();
    const bool     chip = p->clock == DW1000_PROBE_SPITIME_CLOCK_CHIP;

    /* The frames on the air are the immediate ones: the delayed sends
     * are taken back before their instant. */
    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_SPITIME, node_name,
                            DW1000_PROBE_SEND_IMMEDIATE, false, 0);
    _dw1000_probe_events_start(dw);

    /* From IDLE, the receiver with no chip-side timeout. */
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
    /* A diagnostic run: the counters, where the host has them, and the
     * SPI span, where the build does. The banner says whether the
     * counters ran. */
#if DW1000_PROBE_SPITIME_EXTRAS
    const bool counters = p->counters && dw1000_counters_open();
#else
    const bool counters = false;
#endif
    spt_banner(p, hz, chip, result.framed, counters, &origin, emit_line);

    memset(&s, 0, sizeof(s));
#if DW1000_PROBE_SPITIME_EXTRAS
    s.counters = counters;
    s.span     = SPT_SPAN && p->counters;
#endif
    s.dw   = dw;
    s.chip = chip;
    s.mask = dw1000_interrupt_get_mask(dw);
    s.event_us = p->event_wait_us != 0 ? p->event_wait_us
                                       : DW1000_PROBE_SPITIME_EVENT_WAIT_US;
    spt_dw = dw;
    spt_cur = &s;
    for (size_t i = 0; i < sizeof(s.frame); i++)
        s.frame[i] = (uint8_t)i;

    for (size_t i = 0; i < sizeof(spt_ops) / sizeof(spt_ops[0]); i++)
        spt_run_op(&s, &spt_ops[i], p->count, hz, &origin, emit_line,
                   &result);

    spt_cur = NULL;
    if (counters)
        dw1000_counters_close();
    dw1000_txrx_off(dw);
    return result;
}
