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
#define SPT_LEAD_US   10000u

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
/* The suite's: called around each timed call, outside the time (with
 * the chip's clock, inside its two reads, so that they are not counted);
 * and with each sample kept, before and after the empty median is taken
 * off. */
void _dw1000_probe_spitime_hook(const char *op, bool begin);
void _dw1000_probe_spitime_sample(const char *op, uint32_t raw_ns,
                                  uint32_t net_ns);
#define SPT_HOOK(op, begin) _dw1000_probe_spitime_hook(op, begin)
#define SPT_SAMPLE(op, raw, net) _dw1000_probe_spitime_sample(op, raw, net)
#else
#define SPT_HOOK(op, begin) do { } while (0)
#define SPT_SAMPLE(op, raw, net) do { } while (0)
#endif

struct spt {
    dw1000_t   *dw;
    bool        chip;        /* timed on SYS_TIME                      */
    const char *op;          /* the operation being sampled            */
    uint64_t    ticks;       /* the last sample, on the clock          */
    uint32_t    octets;      /* its octets and accesses, as counted
                                (DW1000_WITH_SPI_COUNT)                */
    uint32_t    accesses;
    uint32_t    empty_ns;    /* the empty line's median: taken off every
                                other sample, either clock             */
    uint8_t     frame[127];  /* what the writes and the sends carry    */
    uint8_t     rx[127];     /* where the reads land                   */
};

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
 * count's, so that the octets counted are the call's own. */
#define SPT_TIME(s, ...)                                                \
    do {                                                                \
        if ((s)->chip) {                                                \
            const uint64_t c0_ = dw1000_get_system_time((s)->dw);       \
            SPT_HOOK((s)->op, true);                                    \
            SPT_COUNT_BEGIN(s);                                         \
            __VA_ARGS__;                                                \
            SPT_COUNT_END(s);                                           \
            SPT_HOOK((s)->op, false);                                   \
            const uint64_t c1_ = dw1000_get_system_time((s)->dw);       \
            (s)->ticks = (c1_ - c0_) & SPT_CLOCK_MASK;                  \
        } else {                                                        \
            SPT_HOOK((s)->op, true);                                    \
            SPT_COUNT_BEGIN(s);                                         \
            const uint32_t t0_ = spt_clock();                           \
            __VA_ARGS__;                                                \
            const uint32_t t1_ = spt_clock();                           \
            SPT_COUNT_END(s);                                           \
            SPT_HOOK((s)->op, false);                                   \
            (s)->ticks = (uint32_t)(t1_ - t0_);                         \
        }                                                               \
    } while (0)


/*======================================================================*/
/* Between the samples                                                  */
/*======================================================================*/

/* A send started: its completion waited for, so that the transmitter is
 * free for the next sample (no SPI read in _dw1000_tx_on_air()); taken
 * back by TRXOFF if none comes. */
static void
spt_tx_wait(struct spt *s, uint32_t before)
{
    const dw1000_time_t deadline = dw1000_now() + SPT_DONE_US;

    while (_dw1000_probe_tx_count() == before && dw1000_now() < deadline)
        _dw1000_probe_events_wait(s->dw, deadline);
    if (_dw1000_probe_tx_count() == before)
        dw1000_txrx_off(s->dw);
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

/* DX_TIME written and the delayed start, then taken back by TRXOFF. The
 * SYS_TIME read that dates it is outside the time. */
static uint32_t
op_dxstart(struct spt *s)
{
    const uint64_t dx = (dw1000_get_system_time(s->dw) +
                         DW1000_USEC_TO_CLOCK((uint64_t)SPT_LEAD_US)) &
                        SPT_CLOCK_MASK;
    int rc;

    SPT_TIME(s, { dw1000_txrx_set_time(s->dw, dx);
                  rc = dw1000_tx_start(s->dw, DW1000_TX_DELAYED_START); });
    dw1000_txrx_off(s->dw);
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

    memcpy(frame, s->frame, sizeof(frame));
    SPT_TIME(s, rc = dw1000_tx_extended_send(s->dw, frame, sizeof(frame),
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP              |
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT        |
                     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
                     DW1000_TX_DELAYED_DELAY                        |
                     DW1000_TX_DELAYED_RETRY_DELAY,
                     ts_offset, lead, (uint32_t)0));
    dw1000_txrx_off(s->dw);
    if (rc != 0)
        return 0;
    return b_tx_idle(s->dw) + ACC(0, sizeof(frame)) + B_WORD +
           B_TIME + B_TIME + ACC(ts_offset, TS_LEN) + B_TX_DELAYED +
           /* the latency sample's SYS_TIME read */
           (DW1000_WITH_PROFILING ? B_TIME : 0);
}

static uint32_t op_dxstamp(struct spt *s)   { return spt_dxstamp(s, TS_OFFSET); }
static uint32_t op_dxstamp10(struct spt *s) { return spt_dxstamp(s, TS_OFFSET_IN); }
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

struct spt_op {
    const char *name;
    void      (*setup)(struct spt *s);   /* once, before the samples */
    uint32_t  (*sample)(struct spt *s);  /* the octets, 0 if refused */
};

/* `empty` first: its median is what either clock takes off the others. */
static const struct spt_op spt_ops[] = {
    { "empty",          NULL,           op_empty          },
    { "finfo",          NULL,           op_finfo          },
    { "rxread12",       NULL,           op_rxread12       },
    { "rxread36",       NULL,           op_rxread36       },
    { "rxread127",      NULL,           op_rxread127      },
    { "txwrite12",      NULL,           op_txwrite12      },
    { "txwrite36",      NULL,           op_txwrite36      },
    { "txwrite127",     NULL,           op_txwrite127     },
    { "rxstamp",        NULL,           op_rxstamp        },
    { "status",         NULL,           op_status         },
    { "fctrl",          NULL,           op_fctrl          },
    { "txstart",        spt_load_short, op_txstart        },
    { "dxstart",        spt_load_short, op_dxstart        },
#if DW1000_WITH_EXTENDED_SEND
    { "dxstamp",        NULL,           op_dxstamp        },
    { "dxstamp10",      NULL,           op_dxstamp10      },
#endif
    { "rxstart",        NULL,           op_rxstart        },
    { "rxstart_nosync", NULL,           op_rxstart_nosync },
    { "drift",          NULL,           op_drift          },
    { "power",          NULL,           op_power          },
    { "tempvbat",       NULL,           op_tempvbat       },
    { "rxframe",        NULL,           op_rxframe        },
    { "txframe",        NULL,           op_txframe        },
};


/*======================================================================*/
/* The samples and the lines                                            */
/*======================================================================*/

/* One operation's samples, in ns: static, as the header says. */
static uint32_t spt_ns[DW1000_PROBE_SPITIME_COUNT_MAX];

static void
spt_sort(uint32_t *v, uint32_t n)
{
    for (uint32_t i = 1; i < n; i++) {
        const uint32_t x = v[i];
        uint32_t       j = i;

        for (; j > 0 && v[j - 1] > x; j--)
            v[j] = v[j - 1];
        v[j] = x;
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

static void
spt_banner(const struct dw1000_probe_spitime_params *p, uint32_t hz,
           bool chip, bool framed, const struct dw1000_probe_origin *o,
           void (*emit_line)(const char *line))
{
    char line[DW1000_PROBE_RECORD_MAX];
    char hz_s[12];

    snprintf(hz_s, sizeof(hz_s), "%" PRIu32, hz);

    snprintf(line, sizeof(line),
             "SPITIME count=%" PRIu32 " clock=%s clock_hz=%s frame=%d"
             " driver=%s"
             " app=%s firmware=%s node=%s role=%s run=-",
             p->count, chip ? "chip" : "host", chip ? "-" : hz_s,
             framed ? 1 : 0,
             DW1000_VERSION_FULL, fmt_str(p->app),
             fmt_str(p->firmware), fmt_str(o->node),
             dw1000_probe_role_name(o->role));
    emit_line(line);
}

/* @p count samples of @p op, its line emitted. */
static void
spt_run_op(struct spt *s, const struct spt_op *op, uint32_t count,
           uint32_t hz, const struct dw1000_probe_origin *o,
           void (*emit_line)(const char *line),
           struct dw1000_probe_spitime_result *r)
{
    char     line[DW1000_PROBE_RECORD_MAX];
    char     acc_s[12], model_s[12], mm_s[12];
    uint32_t bytes = 0, accesses = 0, model = 0, kept = 0, mismatched = 0;

    s->op = op->name;
    if (op->setup != NULL)
        op->setup(s);
    const bool empty = op->sample == op_empty;

    for (uint32_t i = 0; i < count; i++) {
        const uint32_t m = op->sample(s);

        /* 0 is a refusal, but for `empty`, which has none. */
        if (m == 0 && !empty) {
            r->dropped++;
            continue;
        }
#if DW1000_WITH_SPI_COUNT
        /* The octets as counted; the model, from the source, is the
         * check: a sample where the two differ is counted, and kept. */
        const uint32_t b = s->octets;
        if (m != b)
            mismatched++;
#else
        const uint32_t b = m;
#endif
        /* Kept only on the path of the first sample kept: one line, one
         * octet count. */
        if (kept != 0 && b != bytes) {
            r->dropped++;
            continue;
        }
        if (kept == 0) {
            bytes    = b;
            model    = m;
            accesses = s->accesses;
        }

        /* Net of the clock's own cost, either clock. */
        const uint32_t raw = spt_to_ns(s->ticks, hz, s->chip);
        const uint32_t off = empty ? 0 : s->empty_ns;
        const uint32_t net = raw > off ? raw - off : 0;

        SPT_SAMPLE(op->name, raw, net);
        spt_ns[kept++] = net;
    }
    r->kept       += kept;
    r->mismatched += mismatched;
    r->ops++;

    /* Counted, the accesses and the model of the first sample kept;
     * computed, neither. */
    snprintf(acc_s, sizeof(acc_s), "%" PRIu32, accesses);
    snprintf(model_s, sizeof(model_s), "%" PRIu32, model);
    snprintf(mm_s, sizeof(mm_s), "%" PRIu32, mismatched);
    const bool counted = DW1000_WITH_SPI_COUNT;

    if (kept == 0) {
        snprintf(line, sizeof(line),
                 "SPIOP op=%s bytes=- accesses=- src=%s model=- mismatch=-"
                 " count=0 median_ns=- p99_ns=- min_ns=-"
                 " max_ns=- node=%s role=%s run=-", op->name,
                 counted ? "bus" : "source",
                 fmt_str(o->node), dw1000_probe_role_name(o->role));
        emit_line(line);
        return;
    }

    /* Nearest rank, both: the ceil(n/2)-th and the ceil(0.99 n)-th. */
    spt_sort(spt_ns, kept);
    const uint32_t med = (kept + 1) / 2;
    const uint32_t p99 = (uint32_t)(((uint64_t)kept * 99 + 99) / 100);
    if (empty)
        s->empty_ns = spt_ns[med - 1];
    snprintf(line, sizeof(line),
             "SPIOP op=%s bytes=%" PRIu32 " accesses=%s src=%s model=%s"
             " mismatch=%s count=%" PRIu32
             " median_ns=%" PRIu32 " p99_ns=%" PRIu32 " min_ns=%" PRIu32
             " max_ns=%" PRIu32 " node=%s role=%s run=-",
             op->name, bytes, counted ? acc_s : "-",
             counted ? "bus" : "source", counted ? model_s : "-",
             counted ? mm_s : "-",
             kept, spt_ns[med - 1], spt_ns[p99 - 1],
             spt_ns[0], spt_ns[kept - 1], fmt_str(o->node),
             dw1000_probe_role_name(o->role));
    emit_line(line);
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
    spt_banner(p, hz, chip, result.framed, &origin, emit_line);

    memset(&s, 0, sizeof(s));
    s.dw   = dw;
    s.chip = chip;
    for (size_t i = 0; i < sizeof(s.frame); i++)
        s.frame[i] = (uint8_t)i;

    for (size_t i = 0; i < sizeof(spt_ops) / sizeof(spt_ops[0]); i++)
        spt_run_op(&s, &spt_ops[i], p->count, hz, &origin, emit_line,
                   &result);

    dw1000_txrx_off(dw);
    return result;
}
