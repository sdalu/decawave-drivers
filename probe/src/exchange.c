/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The two-node ranging exchange: the wire frame (build/parse), the
 * bounded waits, and the `twr_resp` / `twr_init` role bodies. Also the
 * capture every role reads, the ones in solo.c included (through
 * capture.h).
 *
 * FRAME MATCHING, in one predicate (frame_classify() below): a captured
 * frame is ours only if the "dwp" mark is there, the type is the one
 * being waited for, dst equals our own address, src is the node the
 * wait expects it from (the POLL's source for a FINAL, the peer for a
 * RESPONSE and a REPORT; only the wait for a POLL accepts any source,
 * since whose POLL it is is what that wait learns), and (except for a
 * POLL, whose seq is not yet known) the 32-bit seq matches the exchange
 * in progress. Every initiator numbers its exchanges from the same
 * start, so the seq alone cannot tell two initiators' frames apart at
 * one responder. Anything else is ignored and the wait continues.
 *
 * WHAT WAS IGNORED IS NOW COUNTED, which is the whole of the difference
 * between a predicate and a classifier here. "The receiver heard
 * nothing" and "the receiver heard frames and rejected every one of
 * them" are different defects with different fixes, and an instrument
 * that cannot tell them apart sends its operator to the wrong half of
 * the bench. The account is per run and is reported on the STATS line;
 * <dw1000/probe/record.h> states what it partitions. Two of its
 * categories are about this file rather than about the link: a frame
 * that arrived while no wait was running, and a frame overwritten in the
 * capture ring (RX_RING entries) before a wait could look at it.
 *
 * THE FRAMES, and which way each goes. Only REPORT carries a payload.
 *
 *     POLL      initiator -> responder    t_sp / t_rp
 *     RESPONSE  responder -> initiator    t_sr / t_rr
 *     FINAL     initiator -> responder    t_sf / t_rf      (four-frame only)
 *     REPORT    responder -> initiator    carries t_rp, t_sr, t_rf and the
 *                                         responder's die, powers and
 *                                         receive diagnostics
 *
 * The initiator is the end that computes and records: it holds its own
 * three instants (t_sp, t_rr, t_sf) and receives the responder's three in
 * REPORT. REPORT takes no timestamp of its own, so it is sent after a
 * fixed pause (PROBE_EXCHANGE_REPORT_DELAY_US) that leaves the initiator
 * all the time it needs to have its receiver up; nothing about it is
 * timed. The single-sided exchange is POLL, RESPONSE, REPORT: its
 * estimate needs t_sr, which no frame can carry when it is the frame's
 * own transmit time, so REPORT is the third frame either way.
 *
 * What a lost frame costs, which is the price of recording at the
 * initiator: every estimate needs t_sr, and t_sr arrives only in REPORT,
 * so an attempt whose REPORT is lost has no distance at all, where one
 * recorded at the responder would still have had the single-sided one.
 *
 * ONE THREAD OWNS THE CHIP: the one running the role. A wait in any role
 * is a wait on the interrupt latch (dw1000_wait()), and when it returns
 * the role runs the event pass itself (_dw1000_probe_events_wait()
 * below): woken or timed out, except where a send is due right after the
 * wait, which skips the pass on a timeout while one has run recently
 * (solo.c, sampler_wait_until()). So the application's callbacks,
 * and the capture hooks they call, run on the role's thread, inside
 * dw1000_process_events(), and the capture's counters are plain
 * variables: their writer and every reader are the same thread. There is
 * no lock and no message queue, because there is no second context that
 * reaches the chip: one role runs at a time, and the tx role's stress
 * thread never touches it.
 *
 * The rx capture lives here, as dw1000_probe_rx_capture() below, because
 * frame_wait() parses it. What stays in the application is the
 * *callback*, registered in dw1000_config_t.cb.rx_ok, because attaching a
 * callback into the driver's bring-up config is an application concern;
 * it does nothing but call dw1000_probe_rx_capture() (and, single
 * buffered, re-arm). The same split applies to tx completion,
 * dw1000_probe_tx_capture(), and to receive errors,
 * dw1000_probe_rx_error_capture(): every count a role reports is this
 * file's capture.
 *
 * The per-run line buffering that <dw1000/probe/osal.h> requires
 * (dw1000_emit() called "only between runs") stays a host
 * decision for the same memory-budget reason the rx capture size does
 * not: every role takes an @p emit_line callback rather than owning a
 * buffer of its own, so a RAM-constrained application hands them all
 * the one static buffer, instead of this library doubling that
 * footprint.
 */

#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/exchange.h>
#include <dw1000/probe/radio.h>

#include "capture.h"


/*======================================================================*/
/* Wire frame                                                           */
/*======================================================================*/

#define FRAME_TYPE_POLL     'P'
#define FRAME_TYPE_RESPONSE 'R'
#define FRAME_TYPE_FINAL    'F'
#define FRAME_TYPE_REPORT   'T'

#define FRAME_HDR_LEN  12
#define FRAME_WORD_LEN 5

/* REPORT's words, in order. The presence word says which of the optional
 * ones carry a value: t_rf is absent from a single-sided exchange, and
 * either power when the chip had no estimate for the POLL (see
 * dw1000_probe_pack_power()). A zero would not do as "absent": 0 is a
 * legal timestamp. Words 8 to 15 are the POLL's eight receive
 * diagnostics (dw1000_rx_get_diagnostics()), raw, in the order the
 * record prints them, under one presence bit. */
#define REPORT_T_RP       0
#define REPORT_T_SR       1
#define REPORT_T_RF       2
#define REPORT_TEMP       3
#define REPORT_VBAT       4
#define REPORT_RX         5
#define REPORT_FP         6
#define REPORT_PRESENT    7
#define REPORT_DIAG       8     /* the first of the eight */
#define REPORT_WORDS      16

#define REPORT_HAS_T_RF   (1u << 0)
#define REPORT_HAS_RX     (1u << 1)
#define REPORT_HAS_FP     (1u << 2)
#define REPORT_HAS_DIE    (1u << 3)
#define REPORT_HAS_DIAG   (1u << 4)

/* 12-byte header + 16*5 REPORT payload, the widest frame this instrument
 * sends, plus a little slack; the 2-byte CRC the chip appends lands past
 * whatever a parser reads. 94 octets on the air, under the 127 of a
 * standard frame. Both frame_send()'s copy and a capture slot are this
 * size, so a REPORT that outgrew it would overflow the one and be cut
 * short in the other: the build refuses it instead. */
#define FRAME_MAX 96

_Static_assert(FRAME_HDR_LEN + REPORT_WORDS * FRAME_WORD_LEN
                   + DW1000_CRC_LENGTH <= FRAME_MAX,
               "a REPORT and its CRC must fit FRAME_MAX");

/* Wildcard for frame_wait()'s expected_seq: legal only while waiting for
 * a POLL, the first frame of a new exchange, whose seq the responder
 * cannot know ahead of time: it is the initiator's to pick. Outside the
 * range of the 32-bit exchange number, so no exchange can be taken for
 * it. */
#define FRAME_SEQ_ANY (-1)

/* Wildcard for frame_wait()'s expected_src: legal only while waiting for
 * a POLL, whose sender is what the responder is there to find out.
 * Outside the range of a 16-bit address, so no node can be taken for
 * it. */
#define FRAME_SRC_ANY (-1)

static void
put_u40le(uint8_t *p, uint64_t v)
{
    int i;

    for (i = 0; i < FRAME_WORD_LEN; i++)
        p[i] = (uint8_t)(v >> (8 * i));
}

static uint64_t
get_u40le(const uint8_t *p)
{
    uint64_t v = 0;
    int i;

    for (i = 0; i < FRAME_WORD_LEN; i++)
        v |= (uint64_t)p[i] << (8 * i);
    return v;
}

static void
put_u16le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
}

static uint16_t
get_u16le(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

/* The header: the "dwp" mark, the type, the exchange number's low byte,
 * dst, src, then the exchange number's bits 8 to 31. The low byte stays
 * at byte 4, where the reference instrument's one-byte seq is. */
static size_t
frame_build_header(uint8_t *buf, char type, uint32_t xseq, uint16_t dst,
                   uint16_t src)
{
    buf[0] = 'd'; buf[1] = 'w'; buf[2] = 'p';
    buf[3] = (uint8_t)type;
    buf[4] = (uint8_t)xseq;
    put_u16le(&buf[5], dst);
    put_u16le(&buf[7], src);
    buf[9]  = (uint8_t)(xseq >>  8);
    buf[10] = (uint8_t)(xseq >> 16);
    buf[11] = (uint8_t)(xseq >> 24);
    return FRAME_HDR_LEN;
}

/* The exchange number a header carries, all 32 bits. */
static uint32_t
frame_xseq(const uint8_t *buf)
{
    return (uint32_t)buf[4]          | ((uint32_t)buf[9]  <<  8) |
           ((uint32_t)buf[10] << 16) | ((uint32_t)buf[11] << 24);
}

/* Why a captured frame was not the one being waited for. Every
 * condition has to hold for a frame to be ours, so which one gets the
 * blame cannot change whether a frame is accepted: the order below is a
 * reporting choice alone, each reason narrower than the one before it,
 * so that the first that fits is the informative one. */
enum frame_verdict {
    FRAME_MATCH = 0,
    FRAME_DROP_FOREIGN,     /* no "dwp" mark: somebody else's traffic    */
    FRAME_DROP_SHORT,       /* ours, too short for the awaited payload   */
    FRAME_DROP_TYPE,        /* ours, the wrong kind of frame             */
    FRAME_DROP_DST,         /* ours, addressed to another node           */
    FRAME_DROP_SRC,         /* ours, from another node                   */
    FRAME_DROP_SEQ,         /* ours, a different exchange                */
    FRAME_VERDICT__COUNT
};

/* See the frame-matching predicate in the file comment above.
 * @p min_words bounds how much payload must actually be present for the
 * type being waited for (0 for POLL, RESPONSE and FINAL, REPORT_WORDS
 * for REPORT), so a truncated or corrupt frame that happens to pass the
 * header checks is not read past what it actually carries.
 */
static enum frame_verdict
frame_classify(const uint8_t *buf, size_t len, char want_type,
              int64_t expected_seq, uint16_t own_addr,
              int32_t expected_src, size_t min_words)
{
    /* The mark is asked for before the length, so that a runt of
     * somebody else's traffic is reported as foreign rather than as a
     * short frame of ours. Its own guard is the three bytes it reads. */
    if (len < 3 || buf[0] != 'd' || buf[1] != 'w' || buf[2] != 'p')
        return FRAME_DROP_FOREIGN;
    /* The driver's length counts the CRC the chip appends, which is no
     * payload. */
    if (len < DW1000_CRC_LENGTH ||
        len - DW1000_CRC_LENGTH < FRAME_HDR_LEN + min_words * FRAME_WORD_LEN)
        return FRAME_DROP_SHORT;
    if ((char)buf[3] != want_type)
        return FRAME_DROP_TYPE;
    if (get_u16le(&buf[5]) != own_addr)
        return FRAME_DROP_DST;
    if (expected_src != FRAME_SRC_ANY &&
        get_u16le(&buf[7]) != (uint16_t)expected_src)
        return FRAME_DROP_SRC;
    if (expected_seq != FRAME_SEQ_ANY &&
        frame_xseq(buf) != (uint32_t)expected_seq)
        return FRAME_DROP_SEQ;
    return FRAME_MATCH;
}


/*======================================================================*/
/* Timing                                                                */
/*======================================================================*/

/* Default per-frame wait: ample at bench ranges (brief's own figure). A
 * constant, not a magic number, because it is a deliberate budget, not a
 * measured one. Passed straight to dw1000_rx_set_timeout(), whose unit
 * is "UWB microseconds" (~1.0256 standard us, per the DW1000 UM),
 * close enough to a plain microsecond at this magnitude that no
 * conversion is applied. */
#define PROBE_EXCHANGE_FRAME_TIMEOUT_US 20000U

/* Gap between exchanges: a short pause so the initiator does not hammer
 * the channel back to back. */
#define PROBE_EXCHANGE_GAP_US 20000U

/* How long a responder waits for the FIRST POLL of a run. Generous,
 * because the gap it has to cover is the harness's and not the radio's:
 * the responder is started first, and the initiator follows after a
 * fixed head start the harness states rather than detects (12 s on this
 * bench). It cannot detect it, because the READY line a poller would
 * look for does not reach the log until the session ends; see
 * dw1000_probe_ready_format() in <dw1000/probe/record.h>. Sixty seconds
 * covers that head start with room to spare, and still ends a run that
 * nobody ever answered. */
#if !defined(PROBE_EXCHANGE_FIRST_POLL_TIMEOUT_US)
#define PROBE_EXCHANGE_FIRST_POLL_TIMEOUT_US 60000000U
#endif

/* And for every POLL after the first, by which time the initiator is
 * known to be running: its own gap between exchanges is 20 ms plus at
 * most four frame budgets of its own, so two seconds is two orders of
 * margin. What it buys is that an initiator which stops mid-run leaves a
 * short tail of no-poll records and a STATS line, instead of a responder
 * that never returns.
 *
 * Both are overridable at compile time, and both defaults are a harness
 * property rather than a radio one: a bench with a different head
 * start wants a different first budget. tests/probe/exchange.c overrides
 * them to milliseconds, which is the only way a gate can prove a wait
 * ends without waiting out the wait. */
#if !defined(PROBE_EXCHANGE_POLL_TIMEOUT_US)
#define PROBE_EXCHANGE_POLL_TIMEOUT_US 2000000U
#endif

/* The responder's pause before REPORT. REPORT carries the responder's
 * instants and takes none, so its timing is free, and this pause is what
 * buys the initiator's receiver the time to come up: after FINAL the chip
 * has it up already (WAIT4RESP), after RESPONSE in a single-sided
 * exchange the initiator arms it by hand, which a board takes the better
 * part of a millisecond to do. Two milliseconds covers both with room,
 * and costs the exchange nothing it measures. */
#if !defined(PROBE_EXCHANGE_REPORT_DELAY_US)
#define PROBE_EXCHANGE_REPORT_DELAY_US 2000U
#endif

/* How long to wait for a transmit's completion to be reported before
 * giving up on reading its RMARKER time; a frame this short is on air
 * well under a millisecond, so this is generous slack for the host to
 * take the completion's interrupt, not a measured bound. */
#define PROBE_EXCHANGE_TX_SETTLE_TIMEOUT_US 50000U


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


/*======================================================================*/
/* Capture: filled by the application's radio event callbacks          */
/*======================================================================*/

/* The counters are plain, not atomic: the only writer is the
 * application's radio callback, called from inside
 * dw1000_process_events(), which only the role's own thread calls, and
 * every reader below is that thread. */

struct rx_capture {
    uint8_t  data[FRAME_MAX];
    size_t   length;             /* as reported by the driver, CRC included */
    uint64_t rx_time;            /* dw1000_rx_get_rmarker_time(), at capture */
    double   power_signal_dbm;   /* dw1000_rx_get_power_estimate() signal    */
    double   power_firstpath_dbm;/* ... and first-path, both at capture      */
    int32_t  ttck_offset;        /* dw1000_rx_get_time_tracking(), RXTOFS     */
    uint32_t ttck_interval;      /* ... and RXTTCKI, 0 when there is none     */
    double   carrier_drift;      /* dw1000_rx_get_carrier_drift()             */
    dw1000_rxdiag_t diag;        /* dw1000_rx_get_diagnostics(), raw          */
};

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

void
dw1000_probe_rx_capture(dw1000_t *dw, size_t length)
{
    struct rx_capture *slot = &rx_ring[rx_frame_seq % RX_RING];
    size_t copy_len = length < sizeof(slot->data) ? length : sizeof(slot->data);

    dw1000_rx_read_frame_data(dw, slot->data, copy_len, 0);
    slot->length  = length;
    slot->rx_time = dw1000_rx_get_rmarker_time(dw);
    dw1000_rx_get_power_estimate(dw, &slot->power_signal_dbm,
                                 &slot->power_firstpath_dbm);
    /* Both clock offset estimates here, inside rx_ok, for the reason the
     * driver gives: double buffered, the carrier integrator is not in
     * the swinging set, and only the driver's sample of it is this
     * frame's by the time a wait looks at the ring. */
    dw1000_rx_get_time_tracking(dw, &slot->ttck_offset, &slot->ttck_interval);
    slot->carrier_drift = dw1000_rx_get_carrier_drift(dw);
    /* Here for the same reason: DRX_RXPACC_NOSAT is the driver's
     * sample of this frame only until rx_ok returns. */
    dw1000_rx_get_diagnostics(dw, &slot->diag);
    /* Published last: a consumer reads the entry only once the count
     * that indexes it has advanced past it. */
    rx_frame_seq++;
}

void
dw1000_probe_tx_capture(void)
{
    tx_done_seq++;
}

void
dw1000_probe_rx_error_capture(void)
{
    rx_error_seq++;
}

/* For probe/src/solo.c, whose roles count what these three count; see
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


/*======================================================================*/
/* The reception account                                                */
/*======================================================================*/

/* What became of every frame the callback captured during a run, kept so
 * that a run which resolved nothing can still say why. Reported on the
 * STATS line; <dw1000/probe/record.h> states what partitions what.
 *
 * Plain statics, like the capture above: every write is on the role's
 * own thread, none is in a callback. They follow rx_frame_seq, which IS
 * written in a callback, and that callback runs on the same thread. */
static struct {
    uint16_t unwatched;
    uint16_t overrun;
    uint16_t drop[FRAME_VERDICT__COUNT];  /* indexed by enum frame_verdict */
} heard;

static uint32_t heard_start;    /* rx_frame_seq when the run began       */
static uint32_t heard_upto;     /* how far the account has followed it   */

/* rx_frame_seq when this file last put the receiver up (rx_arm(), a send
 * expecting a reply, frame_wait()'s own re-arm). A frame counted past it
 * is one the receiver took since, so single buffered the receiver is off
 * again; one counted before it is not, and restarting a receiver that is
 * already listening would cut short whatever it is in the middle of. */
static uint32_t rx_armed_seq;

/* Saturating, because a count that has wrapped is worse than useless and
 * 65535 frames rejected already says everything a larger number would. */
static void
heard_bump(uint16_t *counter, uint32_t by)
{
    uint32_t v = (uint32_t)*counter + by;

    *counter = v > 65535u ? 65535u : (uint16_t)v;
}

static void
heard_reset(void)
{
    memset(&heard, 0, sizeof(heard));

    heard_start = rx_frame_seq;
    heard_upto  = heard_start;
}


/*======================================================================*/
/* Send / wait                                                          */
/*======================================================================*/

/* Turn the receiver on (or off, for timeout_us == 0: dw1000_rx_set_timeout()
 * treats that as "disable", so the receiver listens with no chip-side
 * bound at all, used only for the responder's wait for the next POLL,
 * whose budget is seconds and does not fit the chip's 16-bit microsecond
 * field, which tops out at 65 ms. That wait is bounded, and bounded on
 * the host: frame_wait()'s deadline is what ends it. The comment that
 * used to stand here said the wait had no deadline because the bench
 * waits for READY before starting the initiator. The bench does not and
 * cannot (see dw1000_probe_ready_format() in <dw1000/probe/record.h>),
 * and the consequence of believing it was a responder that hung with
 * nothing printed rather than reporting what it had failed to hear.
 * See dw1000_probe_twr_resp_run() below).
 * Always starts from IDLE via dw1000_txrx_idle(), which
 * dw1000_rx_set_timeout() requires (see its own doc comment), so a
 * caller never has to reason about what a previous wait or transmit left
 * the chip in. It keeps the pending events, so a frame that finished
 * between the pass and the idle is still delivered by the next one. */
static void
rx_arm(dw1000_t *dw, uint32_t timeout_us)
{
    uint32_t bounded = timeout_us > 65535U ? 65535U : timeout_us;

    /* What the chip has raised is taken first, and the idle keeps what it
     * raises meanwhile: a frame received in between is not dropped. */
    _dw1000_probe_events_poll(dw);
    dw1000_txrx_idle(dw);
    dw1000_rx_set_timeout(dw, (uint16_t)bounded);
    rx_armed_seq = rx_frame_seq;
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

/* Send one frame and, on success, return its RMARKER transmit time.
 * Turns the receiver off first (a caller may have left it armed from a
 * previous wait) so the transmitter is never racing an active receiver.
 *
 * @return false if the transmit itself could not be started, or its
 *         completion was not reported within the settle window; the
 *         caller's NO_RESPONSE-shaped statuses all come from here.
 */
static bool
frame_send(dw1000_t *dw, const uint8_t *buf, size_t len, uint64_t *tx_time,
           bool expect_reply)
{
    uint8_t  txbuf[FRAME_MAX];
    uint32_t tx_done_before;
    bool     started;
    dw1000_time_t deadline;

    memcpy(txbuf, buf, len);

    /* Taken first, for the reason rx_arm() gives. */
    _dw1000_probe_events_poll(dw);
    tx_done_before = tx_done_seq;
    dw1000_txrx_off(dw);
    /* WAIT4RESP puts the receiver up with no call from here: a frame
     * counted from now on was taken by it. */
    rx_armed_seq = rx_frame_seq;
    dw1000_tx_write_frame_data(dw, txbuf, len, 0);
    /* When a reply is expected the CHIP arms the receiver at the end of
     * this transmission (WAIT4RESP), with the frame timeout set here,
     * before TXSTRT: nothing in software is in that path. It used to
     * be: wait for tx_done, then rx_arm(); and a
     * peer answering inside that turnaround was never heard. A Raspberry
     * Pi answers a POLL in 0.92 ms, the nRF52 boards in 1.49 ms, which is
     * why board-to-board worked and board-to-Pi did not. The driver, the
     * port, the wiring and the RF were each suspected before the harness
     * measuring them was. */
    int mode = DW1000_TX_IMMEDIATE | (expect_reply ? DW1000_TX_RESPONSE_EXPECTED : 0);
    if (expect_reply) {
        uint32_t t = PROBE_EXCHANGE_FRAME_TIMEOUT_US;
        dw1000_rx_set_timeout(dw, (uint16_t)(t > 65535U ? 65535U : t));
    }
    started = (dw1000_tx_fctrl(dw, len + 2, 0, mode) == 0) &&
              (dw1000_tx_start(dw, mode) == 0);

    if (!started)
        return false;

    /* The completion's interrupt ends the wait; its pass runs the
     * tx_done callback, here, on this thread. */
    deadline = dw1000_now() + PROBE_EXCHANGE_TX_SETTLE_TIMEOUT_US;
    while (tx_done_seq == tx_done_before) {
        if (dw1000_now() >= deadline)
            return false;
        _dw1000_probe_events_wait(dw, deadline);
    }

    *tx_time = dw1000_tx_get_rmarker_time(dw);
    return true;
}

/* Wait for one frame of type @p want_type, matching @p expected_seq (or
 * FRAME_SEQ_ANY) and addressed to @p own_addr, until @p deadline
 * (dw1000_now()-based, the host-side backstop). Anything
 * else captured meanwhile is not ours and the wait continues. The
 * application's rx_timeout and rx_error callbacks re-arm the receiver
 * after an on-chip timeout or a rejected frame; its rx_ok only captures.
 * Double buffered the driver keeps the receiver up after a frame; single
 * buffered nothing does, so a frame this wait drops would leave the
 * receiver off and the wait deaf to the frame it is waiting for: this
 * loop re-arms it then, itself, when that frame is the latest the
 * receiver took since it was last put up (see rx_armed_seq).
 */
static bool
frame_wait(dw1000_t *dw, char want_type, int64_t expected_seq, uint16_t own_addr,
          int32_t expected_src, size_t min_words, dw1000_time_t deadline, struct rx_capture *out)
{
    bool matched = false;

    /* Frames captured since the previous wait ended are examined below
     * like any other, the ring still holding them, and counted once, by
     * what the classifier makes of them. Counting them here as well
     * would make the account hear more frames than were delivered; only
     * those no wait ever examines are unwatched (stats_emit()). */

    /* The ring before the clock: a frame the last pass captured is
     * examined even when that pass ran at the deadline. */
    for (;;) {
        struct rx_capture snap;
        bool got = false;

        if (heard_upto != rx_frame_seq) {
            /* Anything the producer has already overwritten is gone for
             * good: the ring is RX_RING deep, so a consumer that fell
             * further behind than that has lost the oldest entries. This
             * is the only remaining way to lose a received frame. */
            /* Compared as a difference, so the counters wrapping past
             * 2^32 does not read as a consumer ahead of the producer. */
            const uint32_t behind = rx_frame_seq - heard_upto;
            if (behind > RX_RING) {
                heard_bump(&heard.overrun, behind - RX_RING);
                heard_upto += behind - RX_RING;
            }
            /* One frame per turn, oldest first, so a burst is examined in
             * arrival order instead of collapsing to its last member.
             * The producer (dw1000_probe_rx_capture(), called from the
             * application's rx_ok callback) runs only inside this
             * thread's own pass, so this copy cannot observe a torn
             * write. */
            snap = rx_ring[heard_upto % RX_RING];
            heard_upto++;
            got  = true;
        }

        if (got) {
            enum frame_verdict verdict =
                frame_classify(snap.data, snap.length, want_type,
                               expected_seq, own_addr, expected_src,
                               min_words);

            if (verdict == FRAME_MATCH) {
                *out    = snap;
                matched = true;
                break;
            }
            heard_bump(&heard.drop[verdict], 1);
            if (!dw->config->dblbuff && heard_upto == rx_frame_seq &&
                rx_frame_seq != rx_armed_seq) {
                rx_armed_seq = rx_frame_seq;
                (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
            }
            continue;
        }
        if (dw1000_now() >= deadline)
            break;
        _dw1000_probe_events_wait(dw, deadline);
    }

    /* heard_upto advanced as frames were consumed, so it already says
     * how far the account has followed. What is left unconsumed stays
     * for the next wait to examine, which is the whole point of the
     * ring, and why it must NOT be skipped forward here. */
    return matched;
}


/*======================================================================*/
/* The STATS line, either role                                          */
/*======================================================================*/

/* Stop listening, close the reception account, and hand the STATS line to
 * @p emit_line. What `completed=` and `of=` count is each role's own; see
 * <dw1000/probe/exchange.h>. */
static void
stats_emit(dw1000_t *dw, uint32_t attempted, uint32_t completed,
           const struct dw1000_probe_origin *origin,
           void (*emit_line)(const char *line))
{
    struct dw1000_probe_stats stats;
    char     line[DW1000_PROBE_RECORD_MAX];
    uint32_t txpower_reg;
    uint32_t captured;
    uint8_t  requested;

    /* Taken first, for the reason rx_arm() gives. */
    _dw1000_probe_events_poll(dw);
    dw1000_txrx_off(dw);
    /* The tail of the run: anything captured that no wait examined is
     * unwatched, and counting it here, once the role has ended, is what
     * makes the account add up to the frames delivered. */
    heard_bump(&heard.unwatched, rx_frame_seq - heard_upto);
    heard_upto  = rx_frame_seq;
    captured    = rx_frame_seq - heard_start;
    txpower_reg = dw1000_tx_get_power(dw);
    requested   = dw->radio.tx_power;

    memset(&stats, 0, sizeof(stats));
    {
        uint8_t half_db = dw1000_tx_power_to_05db(txpower_reg);
        stats.tx_power_db_x10 = half_db == UINT8_MAX
                              ? -1 : (int16_t)(half_db * 5u);
    }
    /* The request as the driver was given it: DW1000_TX_POWER_AUTO, or
     * DW1000_TX_POWER_05DB(n), n half-dB steps behind the 0x80 flag. */
    stats.tx_power_req_db_x10 = requested == DW1000_TX_POWER_AUTO
                              ? -1 : (int16_t)((requested & 0x7fu) * 5u);
    stats.driver_version      = DW1000_VERSION_FULL;
    stats.attempted           = attempted > 65535u ? 65535u : (uint16_t)attempted;
    stats.resolved            = completed > 65535u ? 65535u : (uint16_t)completed;

    stats.heard          = captured > 65535u ? 65535u : (uint16_t)captured;
    stats.drop_unwatched = heard.unwatched;
    stats.drop_overrun   = heard.overrun;
    stats.drop_foreign   = heard.drop[FRAME_DROP_FOREIGN];
    stats.drop_short     = heard.drop[FRAME_DROP_SHORT];
    stats.drop_type      = heard.drop[FRAME_DROP_TYPE];
    stats.drop_dst       = heard.drop[FRAME_DROP_DST];
    stats.drop_src       = heard.drop[FRAME_DROP_SRC];
    stats.drop_seq       = heard.drop[FRAME_DROP_SEQ];

    dw1000_probe_stats_format(line, sizeof(line), &stats, origin);
    emit_line(line);
}


/*======================================================================*/
/* twr_resp                                                             */
/*======================================================================*/

/* What became of one POLL the responder heard. */
enum resp_outcome {
    RESP_DROPPED,        /* no RESPONSE left, or no FINAL came: no REPORT  */
    RESP_ANSWERED,       /* the REPORT left                                */
    RESP_REPORT_FAILED,  /* the REPORT could not be sent                   */
};

/* Answer one POLL: the RESPONSE, then (four-frame) the FINAL, then the
 * REPORT. @p twrr arrives holding what the POLL alone says and leaves
 * holding what was heard and sent, for the line the caller emits once
 * this returns: nothing is written inside the exchange. */
static enum resp_outcome
resp_serve(dw1000_t *dw, bool ss, uint16_t own_addr,
           const struct rx_capture *poll, struct dw1000_probe_twrr *twrr)
{
    /* The die at the attempt, for REPORT. No send of this end is
     * pending here, the poll just received; should the read still be
     * refused, the frame carries zeros rather than stack contents and
     * REPORT_HAS_DIE stays clear. */
    int16_t  temp = 0;
    uint16_t vbat = 0;
    bool     have_die = dw1000_read_temp_vbat(dw, &temp, &vbat);

    uint32_t xseq = twrr->xseq;
    uint16_t poll_src = get_u16le(&poll->data[7]);

    /* RESPONSE, addressed back to whoever sent the POLL. Four-frame,
     * the chip puts the receiver up for FINAL itself (WAIT4RESP). */
    uint8_t resp_buf[FRAME_HDR_LEN];
    frame_build_header(resp_buf, FRAME_TYPE_RESPONSE, xseq,
                       poll_src, own_addr);

    uint64_t t_sr;
    if (!frame_send(dw, resp_buf, sizeof(resp_buf), &t_sr, !ss))
        return RESP_DROPPED;
    twrr->sent = DW1000_PROBE_TWRR_SENT_RESPONSE;

    uint32_t present = have_die ? REPORT_HAS_DIE : 0;
    uint64_t t_rf    = 0;

    if (!ss) {
        struct rx_capture final;
        dw1000_time_t final_deadline =
            dw1000_now() + PROBE_EXCHANGE_FRAME_TIMEOUT_US;

        /* No FINAL, no REPORT: the initiator then records no-report,
         * which is what it is. */
        if (!frame_wait(dw, FRAME_TYPE_FINAL, xseq, own_addr, poll_src, 0,
                        final_deadline, &final))
            return RESP_DROPPED;
        twrr->heard              = DW1000_PROBE_TWRR_HEARD_FINAL;
        twrr->final_rxpacc       = final.diag.rxpacc;
        twrr->final_rxpacc_nosat = final.diag.rxpacc_nosat;
        twrr->final_fp_index     = final.diag.fp_index;
        twrr->final_fp_ampl1     = final.diag.fp_ampl1;
        twrr->final_fp_ampl2     = final.diag.fp_ampl2;
        twrr->final_fp_ampl3     = final.diag.fp_ampl3;
        twrr->final_std_noise    = final.diag.std_noise;
        twrr->final_cir_pwr      = final.diag.cir_pwr;
        twrr->present            = DW1000_PROBE_TWRR_F_ALL;
        t_rf     = final.rx_time;
        present |= REPORT_HAS_T_RF;
    }

    uint16_t rx = 0, fp = 0;
    if (dw1000_probe_pack_power(poll->power_signal_dbm, &rx))
        present |= REPORT_HAS_RX;
    if (dw1000_probe_pack_power(poll->power_firstpath_dbm, &fp))
        present |= REPORT_HAS_FP;
    /* The POLL's diagnostics, taken with it: a void read, so always
     * there. */
    present |= REPORT_HAS_DIAG;

    uint8_t report_buf[FRAME_HDR_LEN + REPORT_WORDS * FRAME_WORD_LEN];
    uint8_t *w = &report_buf[FRAME_HDR_LEN];
    frame_build_header(report_buf, FRAME_TYPE_REPORT, xseq,
                       poll_src, own_addr);
    put_u40le(&w[REPORT_T_RP    * FRAME_WORD_LEN], poll->rx_time);
    put_u40le(&w[REPORT_T_SR    * FRAME_WORD_LEN], t_sr);
    put_u40le(&w[REPORT_T_RF    * FRAME_WORD_LEN], t_rf);
    put_u40le(&w[REPORT_TEMP    * FRAME_WORD_LEN], (uint64_t)(uint16_t)temp);
    put_u40le(&w[REPORT_VBAT    * FRAME_WORD_LEN], vbat);
    put_u40le(&w[REPORT_RX      * FRAME_WORD_LEN], rx);
    put_u40le(&w[REPORT_FP      * FRAME_WORD_LEN], fp);
    put_u40le(&w[REPORT_PRESENT * FRAME_WORD_LEN], present);
    put_u40le(&w[(REPORT_DIAG + 0) * FRAME_WORD_LEN], poll->diag.rxpacc);
    put_u40le(&w[(REPORT_DIAG + 1) * FRAME_WORD_LEN], poll->diag.rxpacc_nosat);
    put_u40le(&w[(REPORT_DIAG + 2) * FRAME_WORD_LEN], poll->diag.fp_index);
    put_u40le(&w[(REPORT_DIAG + 3) * FRAME_WORD_LEN], poll->diag.fp_ampl1);
    put_u40le(&w[(REPORT_DIAG + 4) * FRAME_WORD_LEN], poll->diag.fp_ampl2);
    put_u40le(&w[(REPORT_DIAG + 5) * FRAME_WORD_LEN], poll->diag.fp_ampl3);
    put_u40le(&w[(REPORT_DIAG + 6) * FRAME_WORD_LEN], poll->diag.std_noise);
    put_u40le(&w[(REPORT_DIAG + 7) * FRAME_WORD_LEN], poll->diag.cir_pwr);

    /* Not timed: see PROBE_EXCHANGE_REPORT_DELAY_US. */
    _dw1000_probe_events_sleep(dw, dw1000_now() +
                               PROBE_EXCHANGE_REPORT_DELAY_US);

    /* Tested, so that a REPORT that never left the chip is told
     * apart from one the initiator did not hear: the initiator's
     * record says no-report either way. */
    uint64_t unused_tx_time;
    if (!frame_send(dw, report_buf, sizeof(report_buf), &unused_tx_time,
                    false))
        return RESP_REPORT_FAILED;
    twrr->sent = DW1000_PROBE_TWRR_SENT_REPORT;
    return RESP_ANSWERED;
}


struct dw1000_probe_twr_resp_result
dw1000_probe_twr_resp_run(dw1000_t *dw, long count, bool ss,
                          uint16_t own_addr, uint16_t peer_addr,
                          const char *node_name,
                          void (*emit_line)(const char *line))
{
    (void)peer_addr; /* RESPONSE answers whoever sent the POLL */

    const struct dw1000_probe_origin origin = {
        .node = node_name,
        .role = DW1000_PROBE_ROLE_TWR_RESP,
        .run  = NULL,
    };
    struct dw1000_probe_twr_resp_result result = { 0, 0, 0 };
    char line[DW1000_PROBE_RECORD_MAX];
    char twrr_line[DW1000_PROBE_TWRR_MAX];
    long i;

    _dw1000_probe_events_start(dw);
    heard_reset();

    /* What radio this run has, then READY: both safe to emit directly,
     * no exchange being in flight yet. */
    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_TWR_RESP, node_name,
                            DW1000_PROBE_SEND_IMMEDIATE, false);
    dw1000_probe_ready_format(line, sizeof(line), &origin);
    dw1000_emit(line);

    for (i = 0; i < count; i++) {
        /* Wait for the next POLL, bounded. The long budget until a POLL
         * has been heard, which covers the harness's head start; the
         * short one after, by which time the initiator is known to be
         * running. A wait that ends with nothing ends the run: before
         * any POLL it means nobody came, after one that the initiator
         * has finished. @p count is a ceiling on the POLLs answered, and
         * the warm-up POLLs count against it: they look like any other
         * on the air, so a responder cannot tell them apart. A caller
         * adds the initiator's warm-up to its count, or gives a larger
         * one and lets the timeout end the run. */
        rx_arm(dw, 0);
        struct rx_capture poll;
        dw1000_time_t poll_deadline = dw1000_now() +
            (result.polled == 0 ? PROBE_EXCHANGE_FIRST_POLL_TIMEOUT_US
                                : PROBE_EXCHANGE_POLL_TIMEOUT_US);
        if (!frame_wait(dw, FRAME_TYPE_POLL, FRAME_SEQ_ANY, own_addr,
                        FRAME_SRC_ANY, 0,
                        poll_deadline, &poll))
            break;
        result.polled++;

        struct dw1000_probe_twrr twrr = {
            .xseq  = frame_xseq(poll.data),
            .heard = DW1000_PROBE_TWRR_HEARD_POLL,
            .sent  = DW1000_PROBE_TWRR_SENT_NONE,
        };

        switch (resp_serve(dw, ss, own_addr, &poll, &twrr)) {
        case RESP_ANSWERED:      result.answered++;      break;
        case RESP_REPORT_FAILED: result.report_failed++; break;
        case RESP_DROPPED:       break;
        }

        /* One line per POLL heard, once the exchange is over: through
         * the caller's buffer, like every line of a run. */
        dw1000_probe_twrr_format(twrr_line, sizeof(twrr_line), &twrr,
                                 &origin);
        emit_line(twrr_line);
    }

    stats_emit(dw, result.polled, result.answered, &origin, emit_line);
    return result;
}


/*======================================================================*/
/* twr_init                                                             */
/*======================================================================*/

struct dw1000_probe_twr_init_result
dw1000_probe_twr_init_run(dw1000_t *dw, long count, bool ss, long warmup,
                          uint16_t own_addr, uint16_t peer_addr,
                          const char *node_name,
                          void (*emit_line)(const char *line))
{
    const struct dw1000_probe_origin origin = {
        .node = node_name,
        .role = DW1000_PROBE_ROLE_TWR_INIT,
        .run  = NULL,
    };
    struct dw1000_probe_twr_init_result result = { 0, 0, false };
    char    line[DW1000_PROBE_RECORD_MAX];
    long    total;
    long    i;

    /* Refused before the SETUP line: a negative warm-up would overflow
     * the saturation below and run for ever. */
    if (warmup < 0) {
        result.failed = true;
        return result;
    }
    /* Saturated: a count near LONG_MAX would overflow the sum and run
     * nothing. */
    total = count > LONG_MAX - warmup ? LONG_MAX : warmup + count;

    _dw1000_probe_events_start(dw);
    heard_reset();
    dw1000_probe_radio_emit(dw, DW1000_PROBE_ROLE_TWR_INIT, node_name,
                            DW1000_PROBE_SEND_IMMEDIATE, false);

    for (i = 0; i < total; i++) {
        bool counted = (i >= warmup);
        struct dw1000_probe_record rec;
        /* The exchange number on the wire: every attempt's, the
         * warm-up's included, so 32 bits wrapping, as the header
         * carries it. */
        const uint32_t xseq = (uint32_t)i;

        memset(&rec, 0, sizeof(rec));
        rec.seq      = (uint32_t)(counted ? i - warmup : 0);
        rec.xseq     = xseq;
        rec.exchange = ss ? DW1000_PROBE_EXCHANGE_SS : DW1000_PROBE_EXCHANGE_DS;
        rec.status   = DW1000_PROBE_STATUS_NO_POLL;

        uint8_t poll_buf[FRAME_HDR_LEN];
        frame_build_header(poll_buf, FRAME_TYPE_POLL, xseq, peer_addr, own_addr);

        uint64_t t_sp;
        if (frame_send(dw, poll_buf, sizeof(poll_buf), &t_sp, true)) {
            rec.t_sp     = t_sp;
            rec.present |= DW1000_PROBE_F_T_SP;
            rec.status   = DW1000_PROBE_STATUS_NO_RESPONSE;

            struct rx_capture response;
            dw1000_time_t deadline =
                dw1000_now() + PROBE_EXCHANGE_FRAME_TIMEOUT_US;

            if (frame_wait(dw, FRAME_TYPE_RESPONSE, xseq, own_addr,
                           peer_addr, 0,
                           deadline, &response)) {
                rec.t_rr     = response.rx_time;
                rec.present |= DW1000_PROBE_F_T_RR;

                uint16_t packed;
                if (dw1000_probe_pack_power(response.power_signal_dbm, &packed)) {
                    rec.init_rx  = packed;
                    rec.present |= DW1000_PROBE_F_INIT_RX;
                }
                if (dw1000_probe_pack_power(response.power_firstpath_dbm, &packed)) {
                    rec.init_fp  = packed;
                    rec.present |= DW1000_PROBE_F_INIT_FP;
                }

                /* This receiver's diagnostics of the RESPONSE, raw. */
                rec.init_rxpacc       = response.diag.rxpacc;
                rec.init_rxpacc_nosat = response.diag.rxpacc_nosat;
                rec.init_fp_index     = response.diag.fp_index;
                rec.init_fp_ampl1     = response.diag.fp_ampl1;
                rec.init_fp_ampl2     = response.diag.fp_ampl2;
                rec.init_fp_ampl3     = response.diag.fp_ampl3;
                rec.init_std_noise    = response.diag.std_noise;
                rec.init_cir_pwr      = response.diag.cir_pwr;
                rec.present          |= DW1000_PROBE_F_INIT_DIAG;

                /* The responder's clock as this receiver tracked it on
                 * the RESPONSE, both ways, in parts per billion. */
                if (response.ttck_interval != 0) {
                    /* Negated: RXTOFS is positive when THIS clock runs
                     * fast, and the field is the responder's offset
                     * (dw1000_rx_get_time_tracking()). */
                    rec.init_ttck_ppb = (int32_t)llround(
                        -1e9 * (double)response.ttck_offset /
                        (double)response.ttck_interval);
                    rec.present |= DW1000_PROBE_F_INIT_TTCK;
                }
                /* NAN when the receiver runs with rxauto, the chip
                 * clearing the integrator first: absent, not 0. */
                if (!isnan(response.carrier_drift)) {
                    rec.init_carint_ppb = (int32_t)llround(1e9 * response.carrier_drift);
                    rec.present        |= DW1000_PROBE_F_INIT_CARINT;
                }

                /* The receiver up for REPORT. Four-frame, the chip does
                 * it at the end of FINAL (WAIT4RESP); single-sided there
                 * is no FINAL, so it is armed here, the responder's pause
                 * before REPORT covering the time that takes. */
                bool listening;
                if (ss) {
                    rx_arm(dw, PROBE_EXCHANGE_FRAME_TIMEOUT_US);
                    listening  = true;
                    rec.status = DW1000_PROBE_STATUS_NO_REPORT;
                } else {
                    uint8_t  final_buf[FRAME_HDR_LEN];
                    uint64_t t_sf;

                    frame_build_header(final_buf, FRAME_TYPE_FINAL, xseq,
                                       peer_addr, own_addr);
                    rec.status = DW1000_PROBE_STATUS_NO_FINAL;
                    listening  = frame_send(dw, final_buf, sizeof(final_buf),
                                            &t_sf, true);
                    if (listening) {
                        rec.t_sf     = t_sf;
                        rec.present |= DW1000_PROBE_F_T_SF;
                        rec.status   = DW1000_PROBE_STATUS_NO_REPORT;
                    }
                }

                struct rx_capture report;
                dw1000_time_t report_deadline = dw1000_now() +
                    PROBE_EXCHANGE_REPORT_DELAY_US + PROBE_EXCHANGE_FRAME_TIMEOUT_US;

                if (listening &&
                    frame_wait(dw, FRAME_TYPE_REPORT, xseq, own_addr,
                               peer_addr, REPORT_WORDS,
                               report_deadline, &report)) {
                    const uint8_t *w = &report.data[FRAME_HDR_LEN];
                    uint32_t present = (uint32_t)get_u40le(
                        &w[REPORT_PRESENT * FRAME_WORD_LEN]);

                    rec.t_rp      = get_u40le(&w[REPORT_T_RP * FRAME_WORD_LEN]);
                    rec.t_sr      = get_u40le(&w[REPORT_T_SR * FRAME_WORD_LEN]);
                    /* Travels as 16 bits unsigned; sign-extended here, so
                     * that a sub-zero die reads as one. */
                    rec.resp_temp = (int16_t)(uint16_t)get_u40le(
                        &w[REPORT_TEMP * FRAME_WORD_LEN]);
                    rec.resp_vbat = (uint16_t)get_u40le(&w[REPORT_VBAT * FRAME_WORD_LEN]);
                    rec.present  |= DW1000_PROBE_F_T_RP | DW1000_PROBE_F_T_SR;
                    if (present & REPORT_HAS_DIE)
                        rec.present |= DW1000_PROBE_F_RESP_TEMP |
                                       DW1000_PROBE_F_RESP_VBAT;
                    if (present & REPORT_HAS_T_RF) {
                        rec.t_rf     = get_u40le(&w[REPORT_T_RF * FRAME_WORD_LEN]);
                        rec.present |= DW1000_PROBE_F_T_RF;
                    }
                    if (present & REPORT_HAS_RX) {
                        rec.resp_rx  = (uint16_t)get_u40le(&w[REPORT_RX * FRAME_WORD_LEN]);
                        rec.present |= DW1000_PROBE_F_RESP_RX;
                    }
                    if (present & REPORT_HAS_FP) {
                        rec.resp_fp  = (uint16_t)get_u40le(&w[REPORT_FP * FRAME_WORD_LEN]);
                        rec.present |= DW1000_PROBE_F_RESP_FP;
                    }
                    if (present & REPORT_HAS_DIAG) {
                        const uint8_t *d = &w[REPORT_DIAG * FRAME_WORD_LEN];

                        rec.resp_rxpacc       = (uint16_t)get_u40le(&d[0 * FRAME_WORD_LEN]);
                        rec.resp_rxpacc_nosat = (uint16_t)get_u40le(&d[1 * FRAME_WORD_LEN]);
                        rec.resp_fp_index     = (uint16_t)get_u40le(&d[2 * FRAME_WORD_LEN]);
                        rec.resp_fp_ampl1     = (uint16_t)get_u40le(&d[3 * FRAME_WORD_LEN]);
                        rec.resp_fp_ampl2     = (uint16_t)get_u40le(&d[4 * FRAME_WORD_LEN]);
                        rec.resp_fp_ampl3     = (uint16_t)get_u40le(&d[5 * FRAME_WORD_LEN]);
                        rec.resp_std_noise    = (uint16_t)get_u40le(&d[6 * FRAME_WORD_LEN]);
                        rec.resp_cir_pwr      = (uint16_t)get_u40le(&d[7 * FRAME_WORD_LEN]);
                        rec.present          |= DW1000_PROBE_F_RESP_DIAG;
                    }

                    if (dw1000_probe_distances(&rec)) {
                        bool have_all = (rec.present & (ss ? DW1000_PROBE_F_SS
                                                           : DW1000_PROBE_F_SYM)) != 0;
                        if (have_all)
                            rec.status = DW1000_PROBE_STATUS_OK;
                        else if (!ss && !(present & REPORT_HAS_T_RF))
                            rec.status = DW1000_PROBE_STATUS_NO_T_RF;
                        else
                            rec.status = DW1000_PROBE_STATUS_BAD_DISTANCE;
                    }
                }
            }
        }

        /* This end's die, in every record, read once the exchange is
         * over rather than between its frames. */
        int16_t  temp;
        uint16_t vbat;
        bool     read;
        read = dw1000_read_temp_vbat(dw, &temp, &vbat);
        if (read) {
            rec.init_temp = temp;
            rec.init_vbat = vbat;
            rec.present  |= DW1000_PROBE_F_INIT_TEMP | DW1000_PROBE_F_INIT_VBAT;
        }

        if (counted) {
            result.attempted++;
            if (rec.status == DW1000_PROBE_STATUS_OK)
                result.resolved++;
            dw1000_probe_record_format(line, sizeof(line), &rec, &origin);
            emit_line(line);
        }

        if (i + 1 < total)
            _dw1000_probe_events_sleep(dw, dw1000_now() +
                                       PROBE_EXCHANGE_GAP_US);
    }

    stats_emit(dw, result.attempted, result.resolved, &origin, emit_line);
    return result;
}
