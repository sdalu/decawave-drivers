/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The capture every role reads, exchange.c's and solo.c's alike: the
 * event pass the roles run on their thread, the probe's four radio
 * callbacks (<dw1000/probe/callbacks.h>), the ring they fill and the
 * counts they keep (see capture.h), and in CIR mode the accumulator
 * reads rx_ok makes.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/callbacks.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/record.h>

#include "capture.h"


/*======================================================================*/
/* The event pass, on the role's thread                                 */
/*======================================================================*/

/* The interrupts the chip holds enabled, read back when a role starts. */
static uint32_t events_mask;

void
_dw1000_probe_events_start(dw1000_t *dw)
{
    events_mask = dw1000_interrupt_get_mask(dw);
}

/* The interrupt line is edge-triggered on the hosts the probe runs on
 * (a GPIO edge, the emulation's low-to-high transition), and the chip
 * holds it high while an unmasked status bit is set: an event landing
 * during the pass would keep it high and raise no edge. Masked for the
 * pass, the line drops; unmasked after, it rises again, a fresh edge,
 * if anything is still pending. */
void
_dw1000_probe_events_pass(dw1000_t *dw)
{
    dw1000_interrupt(dw, events_mask, false);
    dw1000_process_events(dw);
    dw1000_interrupt(dw, events_mask, true);
}

/* The pass runs on a timeout too: it costs a few SPI transactions, and
 * it covers an interrupt whose edge was missed. A wait with a send due
 * at its end cannot afford those transactions on every timeout: it runs
 * the pass while a send is still pending, a completion's edge being the
 * one a send cannot do without, and otherwise once a tick has gone by
 * (solo.c, sampler_wait_until()). */
bool
_dw1000_probe_latch_wait(dw1000_time_t deadline)
{
    const dw1000_time_t now  = dw1000_now();
    const uint64_t      left = deadline > now ? deadline - now : 0;

    return dw1000_wait(left < UINT32_MAX ? (uint32_t)left : UINT32_MAX);
}

bool
_dw1000_probe_events_wait(dw1000_t *dw, dw1000_time_t deadline)
{
    const bool woke = _dw1000_probe_latch_wait(deadline);

    _dw1000_probe_events_pass(dw);
    return woke;
}

void
_dw1000_probe_events_poll(dw1000_t *dw)
{
    if (dw1000_wait(0))
        _dw1000_probe_events_pass(dw);
}

void
_dw1000_probe_events_sleep(dw1000_t *dw, dw1000_time_t until)
{
    while (dw1000_now() < until)
        _dw1000_probe_events_wait(dw, until);
}

uint8_t
_dw1000_probe_die_pmsc(dw1000_t *dw)
{
    uint32_t state = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATE,
                                        DW1000_OFF_NONE);

    return (uint8_t)((state & DW1000_MSK_SYS_STATE_PMSC_STATE) >>
                     DW1000_SFT_SYS_STATE_PMSC_STATE);
}

bool
_dw1000_probe_die_read(dw1000_t *dw, dw1000_time_t down_since,
                       bool restart, struct dw1000_probe_die *die)
{
    bool took = false;

    die->read = false;
    _dw1000_probe_events_pass(dw);

    uint8_t pmsc = _dw1000_probe_die_pmsc(dw);

    if (pmsc == DW1000_VAL_SYS_STATE_PMSC_RX ||
        pmsc == DW1000_VAL_SYS_STATE_PMSC_RX_WAIT) {
        dw1000_txrx_off(dw);
        took       = true;
        down_since = DW1000_PROBE_DIE_DOWN_UNKNOWN;
    } else if (dw1000_tx_is_pending(dw)) {
        die->pmsc = pmsc;
        return false;
    }
    if (down_since == DW1000_PROBE_DIE_DOWN_UNKNOWN)
        down_since = dw1000_now();
    _dw1000_probe_events_sleep(dw, down_since + DW1000_PROBE_DIE_RXOFF_US);

    die->pmsc = pmsc = _dw1000_probe_die_pmsc(dw);
    if (pmsc == DW1000_VAL_SYS_STATE_PMSC_IDLE)
        die->read = dw1000_read_temp_vbat(dw, &die->temp, &die->vbat);
    if (took && restart)
        (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    return die->read;
}


/*======================================================================*/
/* Capture: filled by the radio event callbacks                         */
/*======================================================================*/

/* The counters are plain, not atomic: the only writer is the
 * probe's radio callback, called from inside
 * dw1000_process_events(), which only the role's own thread calls, and
 * every reader below is that thread. */

/* Frames are held in a ring, not in a single slot.
 *
 * The exchange is a sequence of waits with gaps between them, and a peer
 * that answers during a gap used to be lost: one slot held only the
 * newest frame, and frame_wait() wrote off everything from the gap
 * without looking at it. That cost an entire pairing: a Unix initiator
 * against a board responder resolved 0 of 20, every run, because its
 * REPORT arrived about 110 us after its FINAL while the responder took
 * some 240 us to get back into a wait. The frame had been received
 * perfectly and was sitting in the slot when it was discarded.
 *
 * Four entries is not a tuned number. It is "more than the one frame a
 * two-node exchange can produce in a gap", with room for a burst, at
 * ~170 bytes each. */
#define RX_RING 4u

static struct rx_capture rx_ring[RX_RING];
static uint32_t          rx_frame_seq;   /* frames captured, monotonic */
static uint32_t          tx_done_seq;
static uint32_t          rx_error_seq;   /* frames the chip rejected     */
static uint32_t          rx_reject_seq[DW1000_PROBE_REJECT__COUNT];
                                         /* ... by first reason         */
static uint32_t          rx_ovrr_seq;    /* receiver overruns (RXOVRR)   */
static uint32_t          rx_timeout_seq; /* receive timeouts             */

/* The re-arm times, from a frame's end to the driver's stamp: 2 us bins
 * to 1022 us, 1 KiB, small enough for a board. Counted in rx_ok, no SPI
 * access: the stamp is the driver's, the frame's end the RMARKER (the
 * RX_STAMP with the receive antenna delay put back) and the air after
 * it, computed from the radio. */
#define REARM_BIN_US 2u
#define REARM_BINS   512u

static uint16_t rearm_hist[REARM_BINS];
static uint32_t rearm_n, rearm_over, rearm_other;
static uint32_t rearm_min_us, rearm_max_us;

static void
capture_rearm(dw1000_t *dw, uint64_t rx_time, size_t length)
{
    const uint64_t stamp = dw1000_rx_get_rearm_time(dw);

    if (stamp == DW1000_RX_REARM_NONE)
	return;

    const uint64_t mask = (UINT64_C(1) << DW1000_TIME_CLOCK_BITS) - 1;
    const uint64_t end  = rx_time + dw->config->rx_antenna_delay +
			  dw1000_tx_get_frame_airtime(dw, length) -
			  dw1000_tx_get_preamble_airtime(dw);
    const uint64_t ticks = (stamp - end) & mask;

    if (ticks > mask / 2) {
	rearm_other++;
	return;
    }
    const uint32_t us  = (uint32_t)((ticks * 1000000u) / DW1000_TIME_CLOCK_HZ);
    const uint32_t bin = us / REARM_BIN_US;

    if (rearm_n == 0 || us < rearm_min_us)
	rearm_min_us = us;
    if (us > rearm_max_us)
	rearm_max_us = us;
    rearm_n++;
    if (bin >= REARM_BINS)
	rearm_over++;
    else if (rearm_hist[bin] < UINT16_MAX)
	rearm_hist[bin]++;
}

void
_dw1000_probe_rearm_reset(void)
{
    memset(rearm_hist, 0, sizeof(rearm_hist));
    rearm_n = rearm_over = rearm_other = 0;
    rearm_min_us = rearm_max_us = 0;
}

/* The bin's top of the sample of rank @p rank (0-based), or the most when
 * it is past the histogram. */
static uint32_t
rearm_rank_us(uint32_t rank)
{
    uint32_t seen = 0;

    for (uint32_t b = 0; b < REARM_BINS; b++) {
	seen += rearm_hist[b];
	if (seen > rank)
	    return (b + 1) * REARM_BIN_US;
    }
    return rearm_max_us;
}

void
_dw1000_probe_rearm_get(struct dw1000_probe_rearm *out)
{
    out->n      = rearm_n;
    out->over   = rearm_over;
    out->other  = rearm_other;
    out->min_us = rearm_min_us;
    out->max_us = rearm_max_us;
    out->median_us = rearm_n ? rearm_rank_us(dw1000_probe_rank(rearm_n, 50) - 1)
			     : 0;
    out->p99_us    = rearm_n ? rearm_rank_us(dw1000_probe_rank(rearm_n, 99) - 1)
			     : 0;
}

/* seq's receiver: the raw carrier integrator in each slot, one
 * register read more per frame single buffered (capture.h). Defined
 * here, above its one reader. */
static bool capture_carrier_integrator;

void
_dw1000_probe_capture_carrier_integrator_set(bool on)
{
    capture_carrier_integrator = on;
}

/* The twr roles: the LDE threshold in each slot, likewise. */
static bool capture_max_noise;

void
_dw1000_probe_capture_max_noise_set(bool on)
{
    capture_max_noise = on;
}

/* Called from rx_ok, before the receiver is re-armed: single buffered,
 * a restart is free to disturb the frame data, its RMARKER time and its
 * power estimate, all three read here. */
static void
capture_rx_frame(dw1000_t *dw, size_t length)
{
    struct rx_capture *slot = &rx_ring[rx_frame_seq % RX_RING];
    size_t copy_len = length < sizeof(slot->data) ? length : sizeof(slot->data);

    slot->host_at   = dw1000_now();
    slot->unwatched = false;
    dw1000_rx_read_frame_data(dw, slot->data, copy_len, 0);
    slot->length  = length;
    slot->rx_time = dw1000_rx_get_rmarker_time(dw);
    capture_rearm(dw, slot->rx_time, length);
    dw1000_rx_get_power_estimate(dw, &slot->power_signal_dbm,
                                 &slot->power_firstpath_dbm);
    /* Both clock offset estimates here, inside rx_ok, for the reason the
     * driver gives: double buffered, the carrier integrator is not in
     * the swinging set, and only the driver's sample of it is this
     * frame's by the time a wait looks at the ring. */
    dw1000_rx_get_time_tracking(dw, &slot->ttck_offset, &slot->ttck_interval);
    slot->carrier_drift = dw1000_rx_get_carrier_drift(dw);
    if (capture_carrier_integrator)
        slot->carrier_integrator = dw1000_rx_get_carrier_integrator(dw);
    /* Here for the same reason: DRX_RXPACC_NOSAT is the driver's
     * sample of this frame only until rx_ok returns. */
    dw1000_rx_get_diagnostics(dw, &slot->diag);
    if (capture_max_noise)
        slot->max_noise = dw1000_rx_get_lde_threshold(dw);
    /* Published last: a consumer reads the entry only once the count
     * that indexes it has advanced past it. */
    rx_frame_seq++;
}

/* The minimal read-out: the frame and its RMARKER time, what a ranging
 * stack takes of a frame; the rest of the slot left as it was. */
static void
capture_rx_minimal(dw1000_t *dw, size_t length)
{
    struct rx_capture *slot = &rx_ring[rx_frame_seq % RX_RING];
    size_t copy_len = length < sizeof(slot->data) ? length : sizeof(slot->data);

    slot->host_at   = dw1000_now();
    slot->unwatched = false;
    dw1000_rx_read_frame_data(dw, slot->data, copy_len, 0);
    slot->length  = length;
    slot->rx_time = dw1000_rx_get_rmarker_time(dw);
    rx_frame_seq++;
}

#if DW1000_WITH_ACCUMULATOR
/*======================================================================*/
/* CIR mode: the accumulator, read in rx_ok                             */
/*======================================================================*/

_Static_assert(DW1000_PROBE_CIR_LEN == DW1000_LEN_ACC_MEM,
               "the CIR line's length is the driver's accumulator");

/* What is kept of an accepted frame; its CIR, when read, is in
 * cir_data at the same index. Plain statics for the capture's reason:
 * written in rx_ok, read by the role, one thread. */
struct cir_entry {
    uint32_t                 xseq;
    dw1000_probe_cir_frame_t kind;
    uint16_t                 fp_index;
    uint16_t                 rxpacc;
    bool                     read;
};

static cir_accept_fn    cir_accept;
static struct cir_entry cir_entry[CIR_KEPT];
static uint32_t         cir_count;      /* accepted since the clear      */
/* One octet more than the accumulator: the driver's read spends it on
 * the dummy octet the chip sends first. Two of them, 8 KiB. */
static uint8_t          cir_data[CIR_HELD][DW1000_LEN_ACC_MEM + 1];

/* The whole accumulator into @p buf, the receiver left as it was found.
 *
 * It reads as zeros while the receiver is on (DW1000.md, "The
 * accumulator reads as zeros while the receiver is on"). Single
 * buffered the chip is idle once its frame is in, and the read is all
 * there is. Double buffered the driver has the receiver up again
 * already: it is turned off for the read, keeping the events it has
 * raised, and put back up as the driver had it. Over a send on the air,
 * or the receiver a send's WAIT4RESP put up, stopping it would change
 * what the run does next, so the CIR is not read: false, a lost CIR. */
static bool
cir_read(dw1000_t *dw, uint8_t *buf, size_t size)
{
    if (_dw1000_tx_pending(dw) || _dw1000_w4r(dw))
        return false;

    const bool up = _dw1000_rx_up(dw);

    if (up)
        dw1000_txrx_idle(dw);
    const size_t n = dw1000_rx_read_accumulator(dw, 0, buf, size);
    if (up)
        (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    return n == DW1000_LEN_ACC_MEM;
}

/* In rx_ok, after the capture: the CIR of @p frame when the role wants
 * it, before anything re-arms the receiver. A frame the role does not
 * accept costs no read. */
static void
cir_capture(dw1000_t *dw, const struct rx_capture *frame)
{
    uint32_t                 xseq;
    dw1000_probe_cir_frame_t kind;

    if (cir_accept == NULL ||
        !cir_accept(frame->data, frame->length, &xseq, &kind))
        return;

    const uint32_t i = cir_count;

    if (cir_count < UINT32_MAX)
        cir_count++;
    if (i >= CIR_KEPT)
        return;

    struct cir_entry *e = &cir_entry[i];

    e->xseq     = xseq;
    e->kind     = kind;
    e->fp_index = frame->diag.fp_index;
    e->rxpacc   = frame->diag.rxpacc;
    e->read     = i < CIR_HELD &&
                  cir_read(dw, cir_data[i], sizeof(cir_data[i]));
}

void
_dw1000_probe_cir_set(cir_accept_fn accept)
{
    cir_accept = accept;
    cir_count  = 0;
}

uint32_t
_dw1000_probe_cir_count(void)
{
    return cir_count;
}

void
_dw1000_probe_cir_get(uint32_t i, struct dw1000_probe_cir *out)
{
    DW1000_ASSERT(i < CIR_KEPT && i < cir_count, "a CIR kept");

    const struct cir_entry *e = &cir_entry[i];

    *out = (struct dw1000_probe_cir){
        .known    = true,
        .xseq     = e->xseq,
        .frame    = e->kind,
        .fp_index = e->fp_index,
        .rxpacc   = e->rxpacc,
        .data     = e->read ? cir_data[i] : NULL,
        .len      = e->read ? DW1000_LEN_ACC_MEM : 0,
    };
}

void
_dw1000_probe_cir_clear(void)
{
    cir_count = 0;
}
#endif

/*======================================================================*/
/* Radio event callbacks                                                */
/*======================================================================*/

/* Capture (for the roles) then re-arm, never the other way round: a
 * restart is free to disturb the very registers the capture reads. They
 * run inside the role's own event pass, on its thread. */

/* dsend --io=rearm: the receiver re-armed from here, as the radio
 * stacks' own callbacks do, in place of the driver's keep-on. Set by
 * the dsend role for its run alone; every other run leaves it false. */
static bool rearm_after_send;
static bool rx_rearm_held;     /* _dw1000_probe_rx_rearm_hold()     */

/* spitime's pass operations: a hook around rx_ok, and the minimal
 * read-out (capture.h). */
static void (*rx_ok_hook)(bool begin);
static void (*tx_done_hook)(bool begin);
static bool capture_minimal;

void
_dw1000_probe_rx_ok_hook_set(void (*hook)(bool begin))
{
    rx_ok_hook = hook;
}

void
_dw1000_probe_tx_done_hook_set(void (*hook)(bool begin))
{
    tx_done_hook = hook;
}

void
_dw1000_probe_capture_minimal_set(bool minimal)
{
    capture_minimal = minimal;
}

void
_dw1000_probe_rearm_set(bool on)
{
    rearm_after_send = on;
}

void
_dw1000_probe_rx_rearm_hold(bool hold)
{
    rx_rearm_held = hold;
}

void
dw1000_probe_cb_tx_done(dw1000_t *dw, uint32_t status)
{
    if (tx_done_hook != NULL)
        tx_done_hook(true);
    tx_done_seq++;

    /* A completion that came with a frame is re-armed by rx_ok. */
    if (rearm_after_send && !(status & DW1000_FLG_SYS_STATUS_RXFCG))
        dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (tx_done_hook != NULL)
        tx_done_hook(false);
}

void
dw1000_probe_cb_rx_ok(dw1000_t *dw, uint32_t status, size_t length,
                      bool ranging)
{
    (void)status;
    (void)ranging;

    if (rx_ok_hook != NULL)
        rx_ok_hook(true);
    if (capture_minimal)
        capture_rx_minimal(dw, length);
    else
        capture_rx_frame(dw, length);
#if DW1000_WITH_ACCUMULATOR
    cir_capture(dw, &rx_ring[(rx_frame_seq - 1) % RX_RING]);
#endif

    /* Double buffered, the driver has the receiver up again already. */
    if (rearm_after_send && !dw->config->dblbuff)
        dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rx_ok_hook != NULL)
        rx_ok_hook(false);
}

void
dw1000_probe_cb_rx_timeout(dw1000_t *dw, uint32_t status)
{
    (void)status;

    rx_timeout_seq++;
    if (!rx_rearm_held)
        dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

dw1000_probe_reject_t
dw1000_probe_reject_reason(uint32_t status)
{
    static const struct {
        uint32_t              flag;
        dw1000_probe_reject_t reason;
    } order[] = {
        { DW1000_FLG_SYS_STATUS_RXSFDTO, DW1000_PROBE_REJECT_SFDTO    },
        { DW1000_FLG_SYS_STATUS_RXPHE,   DW1000_PROBE_REJECT_PHE      },
        { DW1000_FLG_SYS_STATUS_RXRFSL,  DW1000_PROBE_REJECT_RFSL     },
        { DW1000_FLG_SYS_STATUS_RXFCE,   DW1000_PROBE_REJECT_FCE      },
        { DW1000_FLG_SYS_STATUS_LDEERR,  DW1000_PROBE_REJECT_LDE      },
        { DW1000_FLG_SYS_STATUS_AFFREJ,  DW1000_PROBE_REJECT_FILTERED },
    };

    for (size_t i = 0; i < sizeof(order) / sizeof(order[0]); i++)
        if (status & order[i].flag)
            return order[i].reason;
    return DW1000_PROBE_REJECT_CUT;
}

void
dw1000_probe_cb_rx_error(dw1000_t *dw, uint32_t status)
{
    /* An overrun lost frames the chip had received well, while both
     * buffers were held: counted apart, or it would read as frames
     * rejected for a bad CRC, PHR or SFD. The rest is counted for the
     * rx role's account of what the chip rejected. */
    if (status & DW1000_FLG_SYS_STATUS_RXOVRR) {
        rx_ovrr_seq++;
    } else {
        rx_error_seq++;
        rx_reject_seq[dw1000_probe_reject_reason(status)]++;
    }
    if (!rx_rearm_held)
        dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

/* For probe/src/solo.c, whose roles count what the callbacks count; see
 * capture.h. Same rule as every reader in this file: the role's thread. */
uint32_t
_dw1000_probe_rx_count(void)
{
    return rx_frame_seq;
}

uint32_t
_dw1000_probe_tx_count(void)
{
    return tx_done_seq;
}

uint32_t
_dw1000_probe_rx_error_count(void)
{
    return rx_error_seq;
}

uint32_t
_dw1000_probe_rx_reject_count(dw1000_probe_reject_t reason)
{
    return reason < DW1000_PROBE_REJECT__COUNT ? rx_reject_seq[reason] : 0;
}

uint32_t
_dw1000_probe_rx_ovrr_count(void)
{
    return rx_ovrr_seq;
}

uint32_t
_dw1000_probe_rx_timeout_count(void)
{
    return rx_timeout_seq;
}

/* For frame_wait()'s walk of the ring; see capture.h. */
uint32_t
_dw1000_probe_rx_overrun(uint32_t upto)
{
    /* Compared as a difference, so the counters wrapping past
     * 2^32 does not read as a consumer ahead of the producer. */
    const uint32_t behind = rx_frame_seq - upto;

    return behind > RX_RING ? behind - RX_RING : 0;
}

void
_dw1000_probe_rx_frame_at(uint32_t seq, struct rx_capture *out)
{
    *out = rx_ring[seq % RX_RING];
}

void
_dw1000_probe_rx_mark_unwatched(uint32_t from, uint32_t to)
{
    /* Only what the ring still holds: no more than its depth back. */
    if (to - from > RX_RING)
        from = to - RX_RING;
    for (uint32_t seq = from; seq != to; seq++)
        rx_ring[seq % RX_RING].unwatched = true;
}
