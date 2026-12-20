/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The two-node ranging exchange: the wire frame (build/parse), the
 * bounded waits, and the `twr resp` / `twr init` role bodies. The
 * capture every role reads, the ones in solo.c included, is capture.c's
 * (through capture.h).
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
 * RESPONSE is timed as the responder's dw1000_probe_twr_params::reply
 * says: at once, as a delayed send at POLL's RX timestamp plus the reply
 * time, or at once after a host wait of the reply time; REPORT carries
 * which, so that the initiator's record says it.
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
 * fixed pause (dw1000_probe_twr_params::report_delay_us) that leaves the initiator
 * all the time it needs to have its receiver up; nothing about it is
 * timed. The single-sided exchange is POLL, RESPONSE, REPORT: its
 * estimate needs t_sr, which no frame can carry when it is the frame's
 * own transmit time, so REPORT is the third frame either way.
 *
 * PADDING (dw1000_probe_twr_params::len): a frame an end sends goes
 * out zero-padded to the PSDU length it was given when it is shorter
 * than that, the pad after the frame's own fields; a frame already at
 * least that long goes out as it is (REPORT, 62 octets, is never cut).
 * So the length the receiver demodulates is the run's setting for every
 * frame the setting reaches. Each end pads what it sends, by its own
 * setting. A receiver asks a frame only for a minimum length
 * (frame_classify()), so a padded frame is taken like any other and its
 * pad is never read.
 *
 * LISTEN (dw1000_probe_twr_params::listen): the radio's history before
 * one frame an end sends, the receiver on, then down and the radio
 * idle, then the frame (listen_before()). Only a frame whose time the
 * exchange leaves free takes one: REPORT, sent after a fixed pause, and
 * POLL, sent at the end of the gap. RESPONSE and FINAL answer the frame
 * the receiver just took, after the reply time the exchange measures,
 * so a listen before them would change it.
 *
 * What a lost frame costs, which is the price of recording at the
 * initiator: every estimate needs t_sr, and t_sr arrives only in REPORT,
 * so an attempt whose REPORT is lost has no distance at all, where one
 * recorded at the responder would still have had the single-sided one.
 *
 * ONE THREAD OWNS THE CHIP: the one running the role. A wait in any role
 * is a wait on the interrupt latch (dw1000_wait()), and when it returns
 * the role runs the event pass itself (_dw1000_probe_events_wait()
 * in capture.c): woken or timed out, except where a send is due right
 * after the wait, which skips the pass on a timeout while one has run
 * recently (solo.c, sampler_wait_until()). So the probe's radio
 * callbacks run on the role's thread, inside
 * dw1000_process_events(), and the capture's counters are plain
 * variables: their writer and every reader are the same thread. There is
 * no lock and no message queue, because there is no second context that
 * reaches the chip: one role runs at a time, and the dsend role's stress
 * thread never touches it.
 *
 * The four radio callbacks live in capture.c, with the rx capture
 * frame_wait() parses and every count a role reports
 * (<dw1000/probe/callbacks.h>). What stays in the application is
 * registering them in dw1000_config_t.cb, because attaching callbacks
 * into the driver's bring-up config is an application concern.
 *
 * The per-run line buffering that <dw1000/probe/osal.h> requires
 * (dw1000_emit() never called inside an exchange) stays a host
 * decision for the same memory-budget reason the rx capture size does
 * not: every role takes an @p emit_line callback rather than owning a
 * buffer of its own, so a RAM-constrained application hands them all
 * the one static buffer, instead of this library doubling that
 * footprint.
 *
 * CIR MODE (dw1000_probe_twr_params::cir) is the one exception: the
 * capture reads the accumulator in rx_ok for each frame cir_accept()
 * takes, and the roles write a CIR line per such frame between
 * exchanges, straight to dw1000_emit(), each line some 5.4 KB that no
 * per-run buffer should hold.
 */

#include <inttypes.h>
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
#include "run_impl.h"


/*======================================================================*/
/* Wire frame                                                           */
/*======================================================================*/

#define FRAME_TYPE_POLL     'P'
#define FRAME_TYPE_RESPONSE 'R'
#define FRAME_TYPE_FINAL    'F'
#define FRAME_TYPE_REPORT   'T'

#define FRAME_HDR_LEN  12
#define FRAME_INSTANT_LEN 5     /* a 40-bit time */

/* REPORT's payload, little-endian, packed by width: the three
 * instants t_rp, t_sr and t_rf take 5 bytes (a 40-bit time), every
 * other field 2 (temperature as the int16 reinterpreted unsigned,
 * voltage, receive power, first-path power, the presence word, then the
 * POLL's eight receive diagnostics, dw1000_rx_get_diagnostics(), raw,
 * in the order the record prints them, under one presence bit), then
 * how the responder timed its RESPONSE, one octet (the
 * dw1000_probe_reply_t), its reply time in microseconds, 4, and the
 * POLL's LDE threshold, 2 (dw1000_rx_get_lde_threshold(), raw, under
 * its own presence bit). The presence word's bits 8 to 12 carry the
 * responder's PMSC_STATE at its die read, under REPORT_HAS_DIE_PMSC;
 * a REPORT without that bit says nothing of it. The
 * presence word says which of the optional fields carry a value: t_rf
 * is absent from a single-sided exchange, and either power when the
 * chip had no estimate for the POLL (see dw1000_probe_pack_power()). A
 * zero would not do as "absent": 0 is a legal timestamp. Offsets count
 * from the end of the header. */
#define REPORT_OFF_T_RP     0
#define REPORT_OFF_T_SR     5
#define REPORT_OFF_T_RF     10
#define REPORT_OFF_TEMP     15
#define REPORT_OFF_VBAT     17
#define REPORT_OFF_RX       19
#define REPORT_OFF_FP       21
#define REPORT_OFF_PRESENT  23
#define REPORT_OFF_DIAG     25  /* the first of the eight, 2 bytes each */
#define REPORT_OFF_REPLY    41
#define REPORT_OFF_REPLY_US 42
#define REPORT_OFF_MAX_NOISE 46
#define REPORT_LEN          48

#define REPORT_HAS_T_RF   (1u << 0)
#define REPORT_HAS_RX     (1u << 1)
#define REPORT_HAS_FP     (1u << 2)
#define REPORT_HAS_DIE    (1u << 3)
#define REPORT_HAS_DIAG   (1u << 4)
#define REPORT_HAS_MAX_NOISE (1u << 5)
#define REPORT_HAS_DIE_PMSC  (1u << 6)
#define REPORT_PMSC_SHIFT    8
#define REPORT_PMSC_MASK     0x1Fu

_Static_assert(FRAME_HDR_LEN + REPORT_LEN + DW1000_CRC_LENGTH <= FRAME_MAX,
               "a REPORT and its CRC must fit FRAME_MAX");
/* The shortest padded length is the shortest frame sent: POLL, RESPONSE
 * and FINAL carry the header alone. REPORT is longer and is padded only
 * by a setting above its own length, so the setting's whole range must
 * lie past the shortest frame and reach REPORT. */
_Static_assert(FRAME_HDR_LEN + DW1000_CRC_LENGTH == DW1000_PROBE_LEN_MIN,
               "DW1000_PROBE_LEN_MIN is a header-only frame's length");
_Static_assert(FRAME_HDR_LEN + REPORT_LEN + DW1000_CRC_LENGTH <=
                   DW1000_PROBE_LEN_MAX,
               "a REPORT must be a length the setting can ask for");
_Static_assert(DW1000_PROBE_LEN_MAX <= DW1000_FRAME_MAXSIZE,
               "a padded frame must be one the driver sends");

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

    for (i = 0; i < FRAME_INSTANT_LEN; i++)
        p[i] = (uint8_t)(v >> (8 * i));
}

static uint64_t
get_u40le(const uint8_t *p)
{
    uint64_t v = 0;
    int i;

    for (i = 0; i < FRAME_INSTANT_LEN; i++)
        v |= (uint64_t)p[i] << (8 * i);
    return v;
}

static void
put_u16le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
}

static void
put_u32le(uint8_t *p, uint32_t v)
{
    put_u16le(&p[0], (uint16_t)v);
    put_u16le(&p[2], (uint16_t)(v >> 16));
}

static uint16_t
get_u16le(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t
get_u32le(const uint8_t *p)
{
    return (uint32_t)get_u16le(&p[0]) | ((uint32_t)get_u16le(&p[2]) << 16);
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

/* A POLL's flags: the octet after its header, sent only when a flag is
 * set, so that a counted POLL is the header alone, and a POLL padded by
 * --len, its pad zeros, reads as no flag. Bit 0: the initiator does not
 * count the exchange (its settle phase, its warm-up), and neither end
 * writes a line for it. Bits 1 to 7 are reserved: sent 0, ignored. */
#define POLL_OFF_FLAGS       FRAME_HDR_LEN
#define POLL_FLAG_UNCOUNTED  0x01u

/* The flags of a POLL @p len long, the CRC included. */
static uint8_t
frame_poll_flags(const uint8_t *buf, size_t len)
{
    if (len < DW1000_CRC_LENGTH ||
        len - DW1000_CRC_LENGTH <= POLL_OFF_FLAGS)
        return 0;
    return buf[POLL_OFF_FLAGS];
}

/* Why a captured frame was not the one being waited for. Every
 * condition has to hold for a frame to be ours, so which one gets the
 * blame cannot change whether a frame is accepted: the order below, the
 * order frame_classify() asks in, is a reporting choice alone, so that a
 * frame is blamed on the narrowest reason that fits. A frame too short
 * for a header is short at once, nothing else in it being readable; one
 * with a header is asked its type, destination, source and exchange
 * first, and its payload's length last, so that a header-only frame of
 * another pair, or of ours from another exchange, is blamed on what
 * makes it someone else's rather than on the payload it does not need
 * to carry. */
enum frame_verdict {
    FRAME_MATCH = 0,
    FRAME_DROP_FOREIGN,     /* no "dwp" mark: somebody else's traffic    */
    FRAME_DROP_TYPE,        /* ours, the wrong kind of frame             */
    FRAME_DROP_DST,         /* ours, addressed to another node           */
    FRAME_DROP_SRC,         /* ours, from another node                   */
    FRAME_DROP_SEQ,         /* ours, a different exchange                */
    FRAME_DROP_SHORT,       /* ours, too short for a header, or for the
                               awaited payload                           */
    FRAME_VERDICT__COUNT
};

/* See the frame-matching predicate in the file comment above.
 * @p min_len bounds, in bytes, how much payload must actually be present for the
 * type being waited for (0 for POLL, RESPONSE and FINAL, REPORT_LEN
 * for REPORT), so a truncated or corrupt frame that happens to pass the
 * header checks is not read past what it actually carries.
 */
static enum frame_verdict
frame_classify(const uint8_t *buf, size_t len, char want_type,
              int64_t expected_seq, uint16_t own_addr,
              int32_t expected_src, size_t min_len)
{
    /* The mark is asked for before the length, so that a runt of
     * somebody else's traffic is reported as foreign rather than as a
     * short frame of ours. Its own guard is the three bytes it reads. */
    if (len < 3 || buf[0] != 'd' || buf[1] != 'w' || buf[2] != 'p')
        return FRAME_DROP_FOREIGN;
    /* The driver's length counts the CRC the chip appends, which is no
     * payload. The header is what the next four checks read. */
    if (len < DW1000_CRC_LENGTH || len - DW1000_CRC_LENGTH < FRAME_HDR_LEN)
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
    if (len - DW1000_CRC_LENGTH < FRAME_HDR_LEN + min_len)
        return FRAME_DROP_SHORT;
    return FRAME_MATCH;
}


/*======================================================================*/
/* Timing                                                                */
/*======================================================================*/

/* The run's own timings are dw1000_probe_twr_params. */

/* How long to wait for a transmit's completion to be reported before
 * giving up on reading its RMARKER time; a frame this short is on air
 * well under a millisecond, so this is generous slack for the host to
 * take the completion's interrupt, not a measured bound. */
#define PROBE_EXCHANGE_TX_SETTLE_TIMEOUT_US 50000U

const char *const
dw1000_probe_twr_frame_names[DW1000_PROBE_TWR_FRAME__COUNT + 1] = {
    [DW1000_PROBE_TWR_FRAME_NONE]     = "-",
    [DW1000_PROBE_TWR_FRAME_POLL]     = "poll",
    [DW1000_PROBE_TWR_FRAME_RESPONSE] = "response",
    [DW1000_PROBE_TWR_FRAME_FINAL]    = "final",
    [DW1000_PROBE_TWR_FRAME_REPORT]   = "report",
    [DW1000_PROBE_TWR_FRAME__COUNT]   = NULL,
};

/* The pause before REPORT this run takes, the same at both ends: the
 * longer one when single-sided in CIR mode, where the initiator reads
 * the RESPONSE's CIR before it arms for REPORT
 * (dw1000_probe_twr_params::report_delay_cir_us). */
static uint32_t
report_delay_of(const struct dw1000_probe_twr_params *params)
{
    return params->ss && params->cir ? params->report_delay_cir_us
                                     : params->report_delay_us;
}


/*======================================================================*/
/* The reception account                                                */
/*======================================================================*/

/* What became of every frame the callback captured during a run, kept so
 * that a run which resolved nothing can still say why. Reported on the
 * STATS line; <dw1000/probe/record.h> states what partitions what.
 *
 * Plain statics, like the capture (capture.c): every write is on the role's
 * own thread, none is in a callback. They follow rx_frame_seq, which IS
 * written in a callback, and that callback runs on the same thread. */
static struct {
    uint32_t unwatched;
    uint32_t overrun;
    uint32_t drop[FRAME_VERDICT__COUNT];  /* indexed by enum frame_verdict */
} heard;

static uint32_t heard_start;    /* rx_frame_seq when the run began       */
static uint32_t rejected_start; /* the chip's rejections then            */
static uint32_t rejected_by_start[DW1000_PROBE_REJECT__COUNT];
                                /* ... by first reason                   */
static uint32_t heard_upto;     /* how far the account has followed it   */

/* rx_frame_seq when this file last put the receiver up (rx_arm(), a send
 * expecting a reply, frame_wait()'s own re-arm). A frame counted past it
 * is one the receiver took since, so single buffered the receiver is off
 * again; one counted before it is not, and restarting a receiver that is
 * already listening would cut short whatever it is in the middle of. */
static uint32_t rx_armed_seq;

/* Saturating at UINT32_MAX, because a count that has wrapped is worse than
 * useless. */
static void
heard_bump(uint32_t *counter, uint32_t by)
{
    *counter = by > UINT32_MAX - *counter ? UINT32_MAX : *counter + by;
}

static void
heard_reset(void)
{
    memset(&heard, 0, sizeof(heard));

    heard_start    = _dw1000_probe_rx_count();
    heard_upto     = heard_start;
    rejected_start = _dw1000_probe_rx_error_count();
    for (int r = 0; r < DW1000_PROBE_REJECT__COUNT; r++)
        rejected_by_start[r] =
            _dw1000_probe_rx_reject_count((dw1000_probe_reject_t)r);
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
    rx_armed_seq = _dw1000_probe_rx_count();
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

/* What became of a send. */
enum send_rc {
    SEND_OK = 0,
    SEND_FAILED,        /* not started, or its completion not reported  */
    SEND_LATE,          /* a delayed start the chip found already past
                           (DW1000_TX_ERR_TOO_LATE)                     */
};

/* Send one frame and, on success, return its RMARKER transmit time.
 * Turns the receiver off first (a caller may have left it armed from a
 * previous wait) so the transmitter is never racing an active receiver.
 * With dw1000_probe_twr_params::len set, a frame shorter than that
 * PSDU length goes out padded with zeros to it; a frame as long, or
 * longer, goes out as built.
 *
 * With @p dx not NULL, a delayed send: its RMARKER at *@p dx on the
 * chip's 512-tick grid (dw1000_txrx_set_time()), @p dx_wait_us at most
 * ahead, which the wait for its completion adds to its settle window.
 * Nothing is embedded in the frame: no frame of the exchange carries
 * its own transmit time.
 *
 * @return SEND_FAILED if the transmit itself could not be started, or
 *         its completion was not reported within the settle window; the
 *         caller's NO_RESPONSE-shaped statuses all come from here.
 *         SEND_LATE for a delayed start the chip refused as too late.
 */
static enum send_rc
frame_send_at(dw1000_t *dw, const struct dw1000_probe_twr_params *params,
              const uint8_t *buf, size_t len, uint64_t *tx_time,
              bool expect_reply, const uint64_t *dx, uint32_t dx_wait_us)
{
    uint8_t  txbuf[DW1000_PROBE_LEN_MAX - DW1000_CRC_LENGTH];
    const size_t padded = params->len != 0
                        ? (size_t)params->len - DW1000_CRC_LENGTH : 0;
    size_t   txlen = padded > len ? padded : len;
    uint32_t tx_done_before;
    int      rc;
    dw1000_time_t deadline;

    memcpy(txbuf, buf, len);
    memset(&txbuf[len], 0, txlen - len);

    /* Taken first, and whether or not a wake is latched:
     * dw1000_txrx_off() drops every event the chip has raised, reported
     * or not, so a frame whose interrupt has not reached the latch yet
     * would be in no count. A frame completing between this pass and the
     * off is still dropped; the pass narrows that window to a few SPI
     * transactions. */
    _dw1000_probe_events_pass(dw);
    tx_done_before = _dw1000_probe_tx_count();
    dw1000_txrx_off(dw);
    /* WAIT4RESP puts the receiver up with no call from here: a frame
     * counted from now on was taken by it. */
    rx_armed_seq = _dw1000_probe_rx_count();
    dw1000_tx_write_frame_data(dw, txbuf, txlen, 0);
    /* When a reply is expected the CHIP arms the receiver at the end of
     * this transmission (WAIT4RESP), with the frame timeout set here,
     * before TXSTRT: nothing in software is in that path. It used to
     * be: wait for tx_done, then rx_arm(); and a
     * peer answering inside that turnaround was never heard. A Raspberry
     * Pi answers a POLL in 0.92 ms, the nRF52 boards in 1.49 ms, which is
     * why board-to-board worked and board-to-Pi did not. The driver, the
     * port, the wiring and the RF were each suspected before the harness
     * measuring them was. */
    int mode = (dx != NULL ? DW1000_TX_DELAYED_START : DW1000_TX_IMMEDIATE) |
               (expect_reply ? DW1000_TX_RESPONSE_EXPECTED : 0);
    if (expect_reply) {
        /* Valid parameters bound it to the chip's 16-bit field. */
        dw1000_rx_set_timeout(dw, (uint16_t)params->frame_timeout_us);
    }
    if (dw1000_tx_fctrl(dw, txlen + 2, 0, mode) != 0)
        return SEND_FAILED;
    if (dx != NULL)
        dw1000_txrx_set_time(dw, *dx);
    rc = dw1000_tx_start(dw, mode);
    if (rc == DW1000_TX_ERR_TOO_LATE && dx != NULL)
        return SEND_LATE;
    if (rc != 0)
        return SEND_FAILED;

    /* The completion's interrupt ends the wait; its pass runs the
     * tx_done callback, here, on this thread. */
    deadline = dw1000_now() + PROBE_EXCHANGE_TX_SETTLE_TIMEOUT_US +
               (dx != NULL ? dx_wait_us : 0);
    while (_dw1000_probe_tx_count() == tx_done_before) {
        if (dw1000_now() >= deadline)
            return SEND_FAILED;
        _dw1000_probe_events_wait(dw, deadline);
    }

    *tx_time = dw1000_tx_get_rmarker_time(dw);
    return SEND_OK;
}

/* frame_send_at(), at once. */
static bool
frame_send(dw1000_t *dw, const struct dw1000_probe_twr_params *params,
           const uint8_t *buf, size_t len, uint64_t *tx_time,
           bool expect_reply)
{
    return frame_send_at(dw, params, buf, len, tx_time, expect_reply,
                         NULL, 0) == SEND_OK;
}

/* Wait for one frame of type @p want_type, matching @p expected_seq (or
 * FRAME_SEQ_ANY) and addressed to @p own_addr, until @p deadline
 * (dw1000_now()-based, the host-side backstop). Anything
 * else captured meanwhile is not ours and the wait continues. The
 * probe's rx_timeout and rx_error callbacks re-arm the receiver after
 * an on-chip timeout or a rejected frame; its rx_ok only captures, the
 * dsend role's io=rearm being the one run where it re-arms.
 * Double buffered the driver keeps the receiver up after a frame; single
 * buffered nothing does, so a frame this wait drops would leave the
 * receiver off and the wait deaf to the frame it is waiting for: this
 * loop re-arms it then, itself, when that frame is the latest the
 * receiver took since it was last put up (see rx_armed_seq).
 */
static bool
frame_wait(dw1000_t *dw, char want_type, int64_t expected_seq, uint16_t own_addr,
          int32_t expected_src, size_t min_len, dw1000_time_t deadline, struct rx_capture *out)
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

        if (heard_upto != _dw1000_probe_rx_count()) {
            /* Anything the producer has already overwritten is gone for
             * good: the ring is RX_RING deep, so a consumer that fell
             * further behind than that has lost the oldest entries. This
             * is the only remaining way to lose a received frame. */
            const uint32_t lost = _dw1000_probe_rx_overrun(heard_upto);
            if (lost > 0) {
                heard_bump(&heard.overrun, lost);
                heard_upto += lost;
            }
            /* One frame per turn, oldest first, so a burst is examined in
             * arrival order instead of collapsing to its last member.
             * The producer (capture.c, in the probe's rx_ok callback)
             * runs only inside this thread's own pass, so this copy
             * cannot observe a torn write. */
            _dw1000_probe_rx_frame_at(heard_upto, &snap);
            heard_upto++;
            got  = true;
        }

        if (got) {
            /* A frame a listen took is no wait's (listen_before()). */
            if (snap.unwatched) {
                heard_bump(&heard.unwatched, 1);
            } else {
                enum frame_verdict verdict =
                    frame_classify(snap.data, snap.length, want_type,
                                   expected_seq, own_addr, expected_src,
                                   min_len);

                if (verdict == FRAME_MATCH) {
                    *out    = snap;
                    matched = true;
                    break;
                }
                heard_bump(&heard.drop[verdict], 1);
            }
            if (!dw->config->dblbuff && heard_upto == _dw1000_probe_rx_count() &&
                _dw1000_probe_rx_count() != rx_armed_seq) {
                rx_armed_seq = _dw1000_probe_rx_count();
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
 * @p emit_line. What `ok=` and `of=` count is each role's own; see
 * <dw1000/probe/exchange.h>. @p ivl is the initiator's POLL-to-POLL
 * sums, NULL from the responder, which holds only its own stamps. */
static void
stats_emit(dw1000_t *dw, uint32_t attempted, uint32_t ok,
           const struct dw1000_probe_poll_ivl *ivl,
           const struct dw1000_probe_origin *origin,
           void (*emit_line)(const char *line))
{
    struct dw1000_probe_stats stats;
    char     line[DW1000_PROBE_RECORD_MAX];
    uint32_t txpower_reg;
    uint32_t captured;
    uint8_t  requested;

    /* Taken first, whether or not a wake is latched, for the reason
     * frame_send() gives: dw1000_txrx_off() drops the pending events. */
    _dw1000_probe_events_pass(dw);
    dw1000_txrx_off(dw);
    /* The tail of the run: anything captured that no wait examined is
     * unwatched, and counting it here, once the role has ended, is what
     * makes the account add up to the frames delivered. */
    heard_bump(&heard.unwatched, _dw1000_probe_rx_count() - heard_upto);
    heard_upto  = _dw1000_probe_rx_count();
    captured    = _dw1000_probe_rx_count() - heard_start;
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
    stats.attempted           = attempted;
    stats.ok                  = ok;
    if (ivl != NULL) {
        stats.init_poll_pairs     = ivl->pairs;
        stats.init_poll_ivl_known =
            dw1000_probe_poll_ivl_ppb(ivl, &stats.init_poll_ivl_ppb);
    }

    stats.rx_frames      = captured;
    stats.drop_unwatched = heard.unwatched;
    stats.drop_overrun   = heard.overrun;
    stats.drop_foreign   = heard.drop[FRAME_DROP_FOREIGN];
    stats.drop_short     = heard.drop[FRAME_DROP_SHORT];
    stats.drop_type      = heard.drop[FRAME_DROP_TYPE];
    stats.drop_dst       = heard.drop[FRAME_DROP_DST];
    stats.drop_src       = heard.drop[FRAME_DROP_SRC];
    stats.drop_seq       = heard.drop[FRAME_DROP_SEQ];
    stats.rx_rejected    = _dw1000_probe_rx_error_count() - rejected_start;
    for (int r = 0; r < DW1000_PROBE_REJECT__COUNT; r++)
        stats.rx_rejected_by[r] =
            _dw1000_probe_rx_reject_count((dw1000_probe_reject_t)r) -
            rejected_by_start[r];

    dw1000_probe_stats_format(line, sizeof(line), &stats, origin);
    emit_line(line);
}


/*======================================================================*/
/* REPORT payload                                                       */
/*======================================================================*/

/* What the responder adds to the POLL's own capture in a REPORT. */
struct report_fields {
    uint64_t t_sr;
    uint64_t t_rf;       /* 0 when REPORT_HAS_T_RF is clear                */
    int16_t  temp;
    uint16_t vbat;
    uint16_t rx;
    uint16_t fp;
    uint32_t present;    /* the REPORT_HAS_* bits                          */
    uint8_t  die_pmsc;   /* PMSC_STATE at the die read, under
                            REPORT_HAS_DIE_PMSC                            */
    dw1000_probe_reply_t reply;  /* how RESPONSE was timed               */
    uint32_t reply_us;           /* ... its reply time; 0 for immediate  */
};

/* Build a whole REPORT frame (header and REPORT_LEN payload bytes) into
 * @p buf, which holds FRAME_HDR_LEN + REPORT_LEN bytes: the
 * POLL's reception time and diagnostics from @p poll, the rest from
 * @p f. The layout is REPORT_*'s; report_decode() reads it back. */
static void
report_encode(uint8_t *buf, uint32_t xseq, uint16_t dst, uint16_t src,
              const struct rx_capture *poll, const struct report_fields *f)
{
    uint8_t *w = &buf[FRAME_HDR_LEN];
    frame_build_header(buf, FRAME_TYPE_REPORT, xseq, dst, src);
    put_u40le(&w[REPORT_OFF_T_RP], poll->rx_time);
    put_u40le(&w[REPORT_OFF_T_SR], f->t_sr);
    put_u40le(&w[REPORT_OFF_T_RF], f->t_rf);
    put_u16le(&w[REPORT_OFF_TEMP], (uint16_t)f->temp);
    put_u16le(&w[REPORT_OFF_VBAT], f->vbat);
    put_u16le(&w[REPORT_OFF_RX], f->rx);
    put_u16le(&w[REPORT_OFF_FP], f->fp);
    put_u16le(&w[REPORT_OFF_PRESENT],
              (uint16_t)(f->present |
                         ((f->die_pmsc & REPORT_PMSC_MASK) << REPORT_PMSC_SHIFT)));
    put_u16le(&w[REPORT_OFF_DIAG + 0 * 2], poll->diag.rxpacc);
    put_u16le(&w[REPORT_OFF_DIAG + 1 * 2], poll->diag.rxpacc_nosat);
    put_u16le(&w[REPORT_OFF_DIAG + 2 * 2], poll->diag.fp_index);
    put_u16le(&w[REPORT_OFF_DIAG + 3 * 2], poll->diag.fp_ampl1);
    put_u16le(&w[REPORT_OFF_DIAG + 4 * 2], poll->diag.fp_ampl2);
    put_u16le(&w[REPORT_OFF_DIAG + 5 * 2], poll->diag.fp_ampl3);
    put_u16le(&w[REPORT_OFF_DIAG + 6 * 2], poll->diag.std_noise);
    put_u16le(&w[REPORT_OFF_DIAG + 7 * 2], poll->diag.cir_pwr);
    w[REPORT_OFF_REPLY] = (uint8_t)f->reply;
    put_u32le(&w[REPORT_OFF_REPLY_US], f->reply_us);
    put_u16le(&w[REPORT_OFF_MAX_NOISE], poll->max_noise);
}

/* Read the payload of a REPORT capture into @p rec and set the
 * presence bits, DW1000_PROBE_F_T_RF only when the REPORT carried t_rf.
 * Relies on frame_wait() having checked the frame holds REPORT_LEN
 * payload bytes. */
static void
report_decode(struct dw1000_probe_record *rec,
              const struct rx_capture *report)
{
    const uint8_t *w = &report->data[FRAME_HDR_LEN];
    uint32_t present = get_u16le(&w[REPORT_OFF_PRESENT]);

    rec->t_rp      = get_u40le(&w[REPORT_OFF_T_RP]);
    rec->t_sr      = get_u40le(&w[REPORT_OFF_T_SR]);
    /* Travels as 16 bits unsigned; sign-extended here, so
     * that a sub-zero die reads as one. */
    rec->resp_temp = (int16_t)get_u16le(&w[REPORT_OFF_TEMP]);
    rec->resp_vbat = get_u16le(&w[REPORT_OFF_VBAT]);
    rec->present  |= DW1000_PROBE_F_T_RP | DW1000_PROBE_F_T_SR;
    if (present & REPORT_HAS_DIE)
        rec->present |= DW1000_PROBE_F_RESP_TEMP |
                        DW1000_PROBE_F_RESP_VBAT;
    if (present & REPORT_HAS_DIE_PMSC) {
        rec->resp_die_pmsc = (uint8_t)((present >> REPORT_PMSC_SHIFT) &
                                       REPORT_PMSC_MASK);
        rec->present      |= DW1000_PROBE_F_RESP_DIE_PMSC;
    }
    if (present & REPORT_HAS_T_RF) {
        rec->t_rf     = get_u40le(&w[REPORT_OFF_T_RF]);
        rec->present |= DW1000_PROBE_F_T_RF;
    }
    if (present & REPORT_HAS_RX) {
        rec->resp_rx  = get_u16le(&w[REPORT_OFF_RX]);
        rec->present |= DW1000_PROBE_F_RESP_RX;
    }
    if (present & REPORT_HAS_FP) {
        rec->resp_fp  = get_u16le(&w[REPORT_OFF_FP]);
        rec->present |= DW1000_PROBE_F_RESP_FP;
    }
    if (present & REPORT_HAS_DIAG) {
        const uint8_t *d = &w[REPORT_OFF_DIAG];

        rec->resp_rxpacc       = get_u16le(&d[0 * 2]);
        rec->resp_rxpacc_nosat = get_u16le(&d[1 * 2]);
        rec->resp_fp_index     = get_u16le(&d[2 * 2]);
        rec->resp_fp_ampl1     = get_u16le(&d[3 * 2]);
        rec->resp_fp_ampl2     = get_u16le(&d[4 * 2]);
        rec->resp_fp_ampl3     = get_u16le(&d[5 * 2]);
        rec->resp_std_noise    = get_u16le(&d[6 * 2]);
        rec->resp_cir_pwr      = get_u16le(&d[7 * 2]);
        rec->present          |= DW1000_PROBE_F_RESP_DIAG;
    }
    if (present & REPORT_HAS_MAX_NOISE) {
        rec->resp_max_noise = get_u16le(&w[REPORT_OFF_MAX_NOISE]);
        rec->present       |= DW1000_PROBE_F_RESP_MAX_NOISE;
    }
    /* A mode this end does not know is no mode: absent, not invalid. */
    if (w[REPORT_OFF_REPLY] < DW1000_PROBE_REPLY__COUNT) {
        rec->reply    = (dw1000_probe_reply_t)w[REPORT_OFF_REPLY];
        rec->reply_us = get_u32le(&w[REPORT_OFF_REPLY_US]);
        rec->present |= DW1000_PROBE_F_REPLY;
    }
}


/*======================================================================*/
/* CIR mode                                                             */
/*======================================================================*/

#if DW1000_WITH_ACCUMULATOR
/* The frames whose CIR a run wants: its own address, and the two types
 * its role waits for. Set when the run starts, read in rx_ok, on the
 * role's thread like everything the capture holds. */
static struct {
    uint16_t own_addr;
    char     type[2];
} cir_want;

static bool
cir_frame_kind(char type, dw1000_probe_cir_frame_t *kind)
{
    switch (type) {
    case FRAME_TYPE_POLL:     *kind = DW1000_PROBE_CIR_FRAME_POLL;     break;
    case FRAME_TYPE_RESPONSE: *kind = DW1000_PROBE_CIR_FRAME_RESPONSE; break;
    case FRAME_TYPE_FINAL:    *kind = DW1000_PROBE_CIR_FRAME_FINAL;    break;
    case FRAME_TYPE_REPORT:   *kind = DW1000_PROBE_CIR_FRAME_REPORT;   break;
    default:                  return false;
    }
    return true;
}

/* A frame the probe accepts as part of an exchange: its mark, a header
 * whole, its destination this node, a type the role waits for. Source
 * and exchange number are left to the wait, which knows them; rx_ok,
 * where this runs, does not. */
static bool
cir_accept(const uint8_t *frame, size_t length, uint32_t *xseq,
           dw1000_probe_cir_frame_t *kind)
{
    if (length < DW1000_CRC_LENGTH ||
        length - DW1000_CRC_LENGTH < FRAME_HDR_LEN ||
        frame[0] != 'd' || frame[1] != 'w' || frame[2] != 'p' ||
        get_u16le(&frame[5]) != cir_want.own_addr)
        return false;
    if ((char)frame[3] != cir_want.type[0] &&
        (char)frame[3] != cir_want.type[1])
        return false;
    *xseq = frame_xseq(frame);
    return cir_frame_kind((char)frame[3], kind);
}

/* The CIR lines of the frames accepted since the last flush, written
 * now: between two exchanges, never inside one, straight to
 * dw1000_emit() (<dw1000/probe/osal.h>), the run's own buffer being no
 * place for 5.4 KB a line. The run's gap is what pays for the write. A
 * frame past what is kept is printed all the same, as a lost CIR. */
static void
cir_flush(const struct dw1000_probe_origin *origin)
{
    static char line[DW1000_PROBE_CIR_MAX];
    const uint32_t count = _dw1000_probe_cir_count();

    for (uint32_t i = 0; i < count; i++) {
        struct dw1000_probe_cir cir = { .known = false };

        if (i < CIR_KEPT)
            _dw1000_probe_cir_get(i, &cir);
        dw1000_probe_cir_format(line, sizeof(line), &cir, origin);
        dw1000_emit(line);
    }
    _dw1000_probe_cir_clear();
}
#endif

/* CIR mode on for a run that asked for it: the two frame types its role
 * waits for, addressed to it. */
static void
cir_start(const struct dw1000_probe_twr_params *params, char a, char b)
{
#if DW1000_WITH_ACCUMULATOR
    cir_want.own_addr = params->own_addr;
    cir_want.type[0]  = a;
    cir_want.type[1]  = b;
    _dw1000_probe_cir_set(params->cir ? cir_accept : NULL);
#else
    (void)params; (void)a; (void)b;
#endif
}

/* Between two exchanges: the CIR lines of the one just over. */
static void
cir_between(const struct dw1000_probe_origin *origin)
{
#if DW1000_WITH_ACCUMULATOR
    cir_flush(origin);
#else
    (void)origin;
#endif
}

/* Between two exchanges whose lines are not written (an uncounted
 * one's): what was read, dropped. It is still read, in rx_ok, so that
 * the exchange keeps the timing of a counted one. */
static void
cir_skip(void)
{
#if DW1000_WITH_ACCUMULATOR
    _dw1000_probe_cir_clear();
#endif
}

/* The run over, the receiver off: the last lines, and CIR mode off. */
static void
cir_end(const struct dw1000_probe_origin *origin)
{
#if DW1000_WITH_ACCUMULATOR
    cir_flush(origin);
    _dw1000_probe_cir_set(NULL);
#else
    (void)origin;
#endif
}


/*======================================================================*/
/* twr resp                                                             */
/*======================================================================*/

/* What became of one POLL the responder heard. */
enum resp_outcome {
    RESP_SEND_FAILED,    /* the RESPONSE did not leave: no REPORT          */
    RESP_NO_FINAL,       /* the RESPONSE left, no FINAL came: no REPORT    */
    RESP_LATE,           /* the RESPONSE a `lead` start the chip refused
                            as too late: no REPORT                        */
    RESP_ANSWERED,       /* the REPORT left                                */
    RESP_REPORT_FAILED,  /* the REPORT could not be sent                   */
};

/* The FINAL's eight receive diagnostics and LDE threshold into the TWRR
 * line, which then says the POLL and the FINAL were heard. */
static void
twrr_from_final(struct dw1000_probe_twrr *twrr,
                const struct rx_capture *final)
{
    twrr->heard              = DW1000_PROBE_TWRR_HEARD_FINAL;
    twrr->final_rxpacc       = final->diag.rxpacc;
    twrr->final_rxpacc_nosat = final->diag.rxpacc_nosat;
    twrr->final_fp_index     = final->diag.fp_index;
    twrr->final_fp_ampl1     = final->diag.fp_ampl1;
    twrr->final_fp_ampl2     = final->diag.fp_ampl2;
    twrr->final_fp_ampl3     = final->diag.fp_ampl3;
    twrr->final_std_noise    = final->diag.std_noise;
    twrr->final_cir_pwr      = final->diag.cir_pwr;
    twrr->final_max_noise    = final->max_noise;
    twrr->present            = DW1000_PROBE_TWRR_F_ALL;
}

/* The POLL's two powers, packed for REPORT into @p rx and @p fp; returns
 * the presence bits they and the POLL's diagnostics earn. */
static uint32_t
report_poll_fields(const struct rx_capture *poll, uint16_t *rx,
                   uint16_t *fp)
{
    uint32_t present = 0;

    if (dw1000_probe_pack_power(poll->power_signal_dbm, rx))
        present |= REPORT_HAS_RX;
    if (dw1000_probe_pack_power(poll->power_firstpath_dbm, fp))
        present |= REPORT_HAS_FP;
    /* The POLL's diagnostics and LDE threshold, taken with it: void
     * reads, so always there. */
    present |= REPORT_HAS_DIAG | REPORT_HAS_MAX_NOISE;
    return present;
}

/* Send RESPONSE as the run's reply mode says: at once; as a delayed send
 * whose DX_TIME is POLL's RX timestamp plus the reply time (`lead`); or
 * at once after the host has waited the reply time from the rx_ok that
 * took POLL (`wait`), by its host time, which takes no SPI read: the
 * chip's SYS_TIME would, inside the reply being measured. */
static enum send_rc
response_send(dw1000_t *dw, const struct dw1000_probe_twr_params *p,
              const struct rx_capture *poll, const uint8_t *buf, size_t len,
              uint64_t *t_sr)
{
    const bool expect_reply = !p->ss;

    switch (p->reply) {
    case DW1000_PROBE_REPLY_LEAD: {
        const uint64_t dx = (poll->rx_time +
                             DW1000_USEC_TO_CLOCK((uint64_t)p->reply_us)) &
                            ((UINT64_C(1) << DW1000_TIME_CLOCK_BITS) - 1);

        return frame_send_at(dw, p, buf, len, t_sr, expect_reply, &dx,
                             p->reply_us);
    }
    case DW1000_PROBE_REPLY_WAIT:
        _dw1000_probe_events_sleep(dw, poll->host_at + p->reply_us);
        break;
    case DW1000_PROBE_REPLY_IMMEDIATE:
    case DW1000_PROBE_REPLY__COUNT:
        break;
    }
    return frame_send_at(dw, p, buf, len, t_sr, expect_reply, NULL, 0);
}

/* The receiver listens for @p l->listen_us, ending @p l->idle_us before
 * @p at, the frame's send. With no idle the send's own idle takes it
 * down before the frame is written; with one it is taken down here, by
 * one idle (the events it holds are kept), and the radio idles until
 * @p at, the send's own idle then writing one more TRXOFF, to a radio
 * already down. A frame the receiver took is dropped and counted
 * unwatched: none is expected, and none is the frame's to wait for. */
static void
listen_before(dw1000_t *dw, dw1000_time_t at,
              const struct dw1000_probe_listen *l)
{
    const uint32_t      rx_before = _dw1000_probe_rx_count();
    const dw1000_time_t down_at   = at - l->idle_us;

    _dw1000_probe_events_sleep(dw, down_at - l->listen_us);
    rx_arm(dw, 0);
    _dw1000_probe_events_sleep(dw, down_at);
    if (l->idle_us != 0) {
        /* The idle keeps what the chip raised before it: an error or a
         * timeout reported from here to the send leaves the radio down. */
        _dw1000_probe_rx_rearm_hold(true);
        dw1000_txrx_idle(dw);
        _dw1000_probe_events_sleep(dw, at);
    }
    _dw1000_probe_events_pass(dw);
    _dw1000_probe_rx_rearm_hold(false);

    const uint32_t rx_after = _dw1000_probe_rx_count();

    if (heard_upto == rx_before) {
        heard_bump(&heard.unwatched, rx_after - rx_before);
        heard_upto = rx_after;
    } else {
        /* Frames from before the listen still wait to be examined: the
         * listen's own are marked, and a wait counts them unwatched. */
        _dw1000_probe_rx_mark_unwatched(rx_before, rx_after);
    }
}

/* Answer one POLL: the RESPONSE, then (four-frame) the FINAL, then the
 * REPORT. @p twrr arrives holding what the POLL alone says and leaves
 * holding what was heard and sent, for the line the caller emits once
 * this returns: nothing is written inside the exchange. REPORT carries
 * @p die, the reading taken after the previous exchange's REPORT (the
 * caller's): none read, the frame carries zeros rather than stack
 * contents and REPORT_HAS_DIE stays clear. */
static enum resp_outcome
resp_serve(dw1000_t *dw, const struct dw1000_probe_twr_params *p,
           const struct rx_capture *poll, const struct dw1000_probe_die *die,
           struct dw1000_probe_twrr *twrr)
{
    const bool     ss       = p->ss;
    const uint16_t own_addr = p->own_addr;

    uint32_t xseq = twrr->xseq;
    uint16_t poll_src = get_u16le(&poll->data[7]);

    /* RESPONSE, addressed back to whoever sent the POLL. Four-frame,
     * the chip puts the receiver up for FINAL itself (WAIT4RESP). */
    uint8_t resp_buf[FRAME_HDR_LEN];
    frame_build_header(resp_buf, FRAME_TYPE_RESPONSE, xseq,
                       poll_src, own_addr);

    uint64_t t_sr;
    switch (response_send(dw, p, poll, resp_buf, sizeof(resp_buf), &t_sr)) {
    case SEND_OK:     break;
    case SEND_LATE:   return RESP_LATE;
    case SEND_FAILED: return RESP_SEND_FAILED;
    }
    twrr->sent = DW1000_PROBE_TWRR_SENT_RESPONSE;

    uint32_t present = die->read ? (REPORT_HAS_DIE | REPORT_HAS_DIE_PMSC) : 0;
    uint64_t t_rf    = 0;

    if (!ss) {
        struct rx_capture final;
        dw1000_time_t final_deadline =
            dw1000_now() + p->frame_timeout_us;

        /* No FINAL, no REPORT: the initiator then records no-report,
         * which is what it is. */
        if (!frame_wait(dw, FRAME_TYPE_FINAL, xseq, own_addr, poll_src, 0,
                        final_deadline, &final))
            return RESP_NO_FINAL;
        twrr_from_final(twrr, &final);
        t_rf     = final.rx_time;
        present |= REPORT_HAS_T_RF;
    }

    uint16_t rx = 0, fp = 0;
    present |= report_poll_fields(poll, &rx, &fp);

    uint8_t report_buf[FRAME_HDR_LEN + REPORT_LEN];
    const struct report_fields fields = {
        .t_sr = t_sr, .t_rf = t_rf,
        .temp = die->read ? die->temp : 0, .vbat = die->read ? die->vbat : 0,
        .rx = rx, .fp = fp, .present = present,
        .die_pmsc = die->read ? die->pmsc : 0,
        .reply = p->reply, .reply_us = p->reply_us,
    };
    report_encode(report_buf, xseq, poll_src, own_addr, poll, &fields);

    /* Not timed: see dw1000_probe_twr_params::report_delay_us. */
    const dw1000_time_t report_at = dw1000_now() + report_delay_of(p);

    if (p->listen_frame == DW1000_PROBE_TWR_FRAME_REPORT)
        listen_before(dw, report_at, &p->listen);
    else
        _dw1000_probe_events_sleep(dw, report_at);

    /* Tested, so that a REPORT that never left the chip is told
     * apart from one the initiator did not hear: the initiator's
     * record says no-report either way. */
    uint64_t unused_tx_time;
    if (!frame_send(dw, p, report_buf, sizeof(report_buf), &unused_tx_time,
                    false))
        return RESP_REPORT_FAILED;
    twrr->sent = DW1000_PROBE_TWRR_SENT_REPORT;
    return RESP_ANSWERED;
}


/* The longest an initiator's attempt can take, POLL send to the end of
 * the REPORT wait: two sends settled (POLL, FINAL), two frame waits
 * (RESPONSE, REPORT) and the pause before REPORT. In 64 bits, where no
 * sum of these fields can overflow. */
static uint64_t
attempt_max_us(const struct dw1000_probe_twr_params *params)
{
    return 2u * (uint64_t)PROBE_EXCHANGE_TX_SETTLE_TIMEOUT_US +
           2u * (uint64_t)params->frame_timeout_us +
           report_delay_of(params);
}

uint32_t
dw1000_probe_twr_gap_max_us(const struct dw1000_probe_twr_params *params)
{
    const uint64_t attempt = attempt_max_us(params);

    /* The POLL the responder hears after N lost comes at most N + 1
     * gaps and attempts after the last one it heard: below its wait. */
    const uint64_t period = params->poll_timeout_us == 0 ? 0 :
        (params->poll_timeout_us - 1u) /
        (DW1000_PROBE_TWR_POLLS_LOST_MAX + 1u);

    return period > attempt ? (uint32_t)(period - attempt) : 0;
}

void
dw1000_probe_twr_reply_limits(const struct dw1000_probe_twr_params *params,
                              uint32_t *floor_us, uint32_t *ceiling_us)
{
    if (floor_us != NULL)
        *floor_us = DW1000_PROBE_TWR_REPLY_SETUP_US;
    if (ceiling_us != NULL)
        *ceiling_us = params->frame_timeout_us >
                      DW1000_PROBE_TWR_REPLY_SETUP_US
                      ? params->frame_timeout_us -
                        DW1000_PROBE_TWR_REPLY_SETUP_US : 0;
}

/* The reply time against its range with no airtime, the part that needs
 * no radio: 0 for `immediate`, otherwise the host's setup on both sides
 * of it, inside the frame timeout. */
static bool
reply_valid(const struct dw1000_probe_twr_params *params)
{
    uint32_t lo, hi;

    switch (params->reply) {
    case DW1000_PROBE_REPLY_IMMEDIATE:
        return params->reply_us == 0;
    case DW1000_PROBE_REPLY_LEAD:
    case DW1000_PROBE_REPLY_WAIT:
        dw1000_probe_twr_reply_limits(params, &lo, &hi);
        return params->reply_us >= lo && params->reply_us <= hi;
    case DW1000_PROBE_REPLY__COUNT:
        break;
    }
    return false;
}

bool
dw1000_probe_twr_reply_range(dw1000_t *dw,
                             const struct dw1000_probe_twr_params *params,
                             uint32_t *floor_us, uint32_t *ceiling_us)
{
    const size_t   len   = params->len != 0
                         ? params->len
                         : FRAME_HDR_LEN + DW1000_CRC_LENGTH;
    const uint64_t ticks = dw1000_tx_get_frame_airtime(dw, len);
    const uint64_t air   = (ticks * 1000000u + DW1000_TIME_CLOCK_HZ - 1) /
                           DW1000_TIME_CLOCK_HZ;
    const uint64_t lo    = air + DW1000_PROBE_TWR_REPLY_SETUP_US;
    const uint64_t hi    = params->frame_timeout_us > lo
                         ? params->frame_timeout_us - lo : 0;

    if (floor_us != NULL)
        *floor_us = lo > UINT32_MAX ? UINT32_MAX : (uint32_t)lo;
    if (ceiling_us != NULL)
        *ceiling_us = (uint32_t)hi;
    return params->reply == DW1000_PROBE_REPLY_IMMEDIATE ||
           (params->reply_us >= lo && params->reply_us <= hi);
}

/* The listen before a frame: none with no frame; otherwise a frame that
 * takes one, POLL or REPORT, a listen of 1 us at least, and the two
 * inside the time before the frame, the gap (POLL) or the pause
 * (REPORT), less the margin. */
static bool
listen_valid(const struct dw1000_probe_twr_params *params)
{
    const struct dw1000_probe_listen *l = &params->listen;
    const uint64_t used = (uint64_t)l->listen_us + l->idle_us +
                          DW1000_PROBE_TWR_LISTEN_MARGIN_US;

    switch ((dw1000_probe_twr_frame_t)params->listen_frame) {
    case DW1000_PROBE_TWR_FRAME_NONE:
        return l->listen_us == 0 && l->idle_us == 0;
    case DW1000_PROBE_TWR_FRAME_POLL:
        return l->listen_us != 0 && used <= params->gap_us;
    case DW1000_PROBE_TWR_FRAME_REPORT:
        return l->listen_us != 0 && used <= report_delay_of(params);
    case DW1000_PROBE_TWR_FRAME_RESPONSE:
    case DW1000_PROBE_TWR_FRAME_FINAL:
    case DW1000_PROBE_TWR_FRAME__COUNT:
        break;
    }
    return false;
}

bool
dw1000_probe_twr_params_valid(const struct dw1000_probe_twr_params *params)
{
    return params->count >= 1 && params->warmup >= 0 &&
           params->frame_timeout_us != 0 &&
           params->frame_timeout_us <= 65535U &&
           params->gap_us != 0 && params->first_poll_timeout_us != 0 &&
           params->poll_timeout_us != 0 && params->report_delay_us != 0 &&
           params->report_delay_cir_us != 0 &&
           /* The responder's wait for the next POLL covers the gap and
            * the attempt before it, DW1000_PROBE_TWR_POLLS_LOST_MAX times
            * over and once more. */
           params->gap_us <= dw1000_probe_twr_gap_max_us(params) &&
           (!params->cir || DW1000_WITH_ACCUMULATOR) &&
           (params->len == 0 ||
            (params->len >= DW1000_PROBE_LEN_MIN &&
             params->len <= DW1000_PROBE_LEN_MAX)) &&
           listen_valid(params) &&
           reply_valid(params) &&
           (!params->settle ||
            dw1000_probe_settle_params_valid(&params->settle_params));
}


struct dw1000_probe_twr_resp_result
dw1000_probe_twr_resp_run(dw1000_t *dw,
                          const struct dw1000_probe_twr_params *params,
                          const char *node_name,
                          void (*emit_line)(const char *line))
{
    const struct dw1000_probe_origin origin = {
        .node = node_name,
        .role = DW1000_PROBE_ROLE_TWR_RESP,
        .run  = _dw1000_probe_run_id(),
    };
    struct dw1000_probe_twr_resp_result result = { .failed = false };
    struct dw1000_probe_die die = { .read = false };
    struct dw1000_probe_params ran;
    char line[DW1000_PROBE_RECORD_MAX];
    char twrr_line[DW1000_PROBE_TWRR_MAX];
    long i;

    if (!dw1000_probe_twr_params_valid(params) ||
        !dw1000_probe_twr_reply_range(dw, params, NULL, NULL)) {
        result.failed = true;
        return result;
    }

    _dw1000_probe_events_start(dw);
    heard_reset();
    cir_start(params, FRAME_TYPE_POLL, FRAME_TYPE_FINAL);
    _dw1000_probe_capture_max_noise_set(true);

    /* What radio this run has and what it was given, then READY: all
     * safe to emit directly, no exchange being in flight yet. */
    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_TWR_RESP);
    ran.twr = *params;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            DW1000_PROBE_SEND_IMMEDIATE, params->cir,
                            params->len);
    dw1000_probe_ready_reply_format(line, sizeof(line), &origin,
                                    params->reply, params->reply_us);
    dw1000_emit(line);

    for (i = 0; i < params->count; i++) {
        /* Wait for the next POLL, bounded. The long budget until a POLL
         * has been heard, which covers the harness's head start; the
         * short one after, by which time the initiator is known to be
         * running. A wait that ends with nothing ends the run: before
         * any POLL it means nobody came, after one that the initiator
         * has finished. @p count is a ceiling on the POLLs heard, and
         * the warm-up POLLs count against it: they look like any other
         * on the air, so a responder cannot tell them apart. A caller
         * adds the initiator's warm-up to its count, or gives a larger
         * one and lets the timeout end the run. */
        rx_arm(dw, 0);
        struct rx_capture poll;
        dw1000_time_t poll_deadline = dw1000_now() +
            (result.polled == 0 ? params->first_poll_timeout_us
                                : params->poll_timeout_us);
        if (!frame_wait(dw, FRAME_TYPE_POLL, FRAME_SEQ_ANY, params->own_addr,
                        FRAME_SRC_ANY, 0,
                        poll_deadline, &poll))
            break;
        result.polled++;

        const bool counted = (frame_poll_flags(poll.data, poll.length) &
                              POLL_FLAG_UNCOUNTED) == 0;

        struct dw1000_probe_twrr twrr = {
            .xseq  = frame_xseq(poll.data),
            .heard = DW1000_PROBE_TWRR_HEARD_POLL,
            .sent  = DW1000_PROBE_TWRR_SENT_NONE,
            .reply    = params->reply,
            .reply_us = params->reply_us,
        };

        /* One outcome per POLL, each counted: the five add up to
         * polled. */
        switch (resp_serve(dw, params, &poll, &die, &twrr)) {
        case RESP_ANSWERED:
            result.answered++;
            if (!counted)
                result.uncounted_answered++;
            break;
        case RESP_REPORT_FAILED: result.report_failed++;   break;
        case RESP_LATE:          result.reply_late++;      break;
        case RESP_SEND_FAILED:   result.response_failed++; break;
        case RESP_NO_FINAL:      result.no_final++;        break;
        }

        /* The die for the next exchange's REPORT, read once this one
         * is over, the receiver down a millisecond: a reading inside
         * the exchange would hold up the reply, or be taken with the
         * receiver just stopped. So REPORT carries a value one exchange
         * old, and the first REPORT of a run none. */
        (void)_dw1000_probe_die_read(dw, DW1000_PROBE_DIE_DOWN_UNKNOWN,
                                     false, &die);

        /* One line per POLL heard, once the exchange is over: through
         * the caller's buffer, like every line of a run. The CIR lines
         * are written now, before the receiver goes back up. An
         * uncounted exchange (the POLL says so) has neither: its lines
         * would crowd the counted ones out of a buffer the size of a
         * board's, and nothing joins them. */
        if (!counted) {
            result.uncounted++;
            cir_skip();
            continue;
        }
        dw1000_probe_twrr_format(twrr_line, sizeof(twrr_line), &twrr,
                                 &origin);
        emit_line(twrr_line);
        cir_between(&origin);
    }

    stats_emit(dw, result.polled, result.answered, NULL, &origin,
               emit_line);
    _dw1000_probe_end_emit(emit_line, &origin,
                           "polled=%" PRIu32 " answered=%" PRIu32
                           " report_failed=%" PRIu32 " reply_late=%" PRIu32
                           " uncounted=%" PRIu32 " response_failed=%" PRIu32
                           " no_final=%" PRIu32 " uncounted_answered=%" PRIu32,
                           result.polled, result.answered,
                           result.report_failed, result.reply_late,
                           result.uncounted, result.response_failed,
                           result.no_final, result.uncounted_answered);
    cir_end(&origin);
    _dw1000_probe_capture_max_noise_set(false);
    return result;
}


/*======================================================================*/
/* twr init                                                             */
/*======================================================================*/

/* Fill @p rec from the RESPONSE capture: its reception time, both power
 * estimates, this receiver's diagnostics, and the responder's clock
 * offset two ways. Sets only the presence bits of what the capture
 * holds. */
static void
record_from_response(struct dw1000_probe_record *rec,
                     const struct rx_capture *response)
{
    rec->t_rr     = response->rx_time;
    rec->present |= DW1000_PROBE_F_T_RR;

    uint16_t packed;
    if (dw1000_probe_pack_power(response->power_signal_dbm, &packed)) {
        rec->init_rx  = packed;
        rec->present |= DW1000_PROBE_F_INIT_RX;
    }
    if (dw1000_probe_pack_power(response->power_firstpath_dbm, &packed)) {
        rec->init_fp  = packed;
        rec->present |= DW1000_PROBE_F_INIT_FP;
    }

    /* This receiver's diagnostics of the RESPONSE, raw. */
    rec->init_rxpacc       = response->diag.rxpacc;
    rec->init_rxpacc_nosat = response->diag.rxpacc_nosat;
    rec->init_fp_index     = response->diag.fp_index;
    rec->init_fp_ampl1     = response->diag.fp_ampl1;
    rec->init_fp_ampl2     = response->diag.fp_ampl2;
    rec->init_fp_ampl3     = response->diag.fp_ampl3;
    rec->init_std_noise    = response->diag.std_noise;
    rec->init_cir_pwr      = response->diag.cir_pwr;
    rec->present          |= DW1000_PROBE_F_INIT_DIAG;
    rec->init_max_noise    = response->max_noise;
    rec->present          |= DW1000_PROBE_F_INIT_MAX_NOISE;

    /* The two registers the timing tracking offset below is computed
     * from, raw: RXTOFS sign-extended by the driver, RXTTCKI as read, 0
     * included, which is when that offset is absent. */
    rec->init_rxtofs  = response->ttck_offset;
    rec->init_rxttcki = response->ttck_interval;
    rec->present     |= DW1000_PROBE_F_INIT_RXTOFS |
                        DW1000_PROBE_F_INIT_RXTTCKI;

    /* The responder's clock as this receiver tracked it on
     * the RESPONSE, both ways, in parts per billion. */
    if (response->ttck_interval != 0) {
        /* Negated: RXTOFS is positive when THIS clock runs
         * fast, and the field is the responder's offset
         * (dw1000_rx_get_time_tracking()). */
        rec->init_ttck_ppb = (int32_t)llround(
            -1e9 * (double)response->ttck_offset /
            (double)response->ttck_interval);
        rec->present |= DW1000_PROBE_F_INIT_TTCK;
    }
    /* NAN when the receiver runs with rxauto, the chip
     * clearing the integrator first: absent, not 0. */
    if (!isnan(response->carrier_drift)) {
        rec->init_carint_ppb = (int32_t)llround(1e9 * response->carrier_drift);
        rec->present        |= DW1000_PROBE_F_INIT_CARINT;
    }
}

/* The exchange after a RESPONSE was heard: FINAL (four-frame), the wait
 * for REPORT, its decoding and the record's status. Relies on @p rec
 * holding the POLL's and the RESPONSE's fields (status NO_RESPONSE);
 * leaves the status at the first link that failed, NO_FINAL or
 * NO_REPORT, or, once a REPORT arrived, at what
 * dw1000_probe_report_status() makes of it: NO_T_RF, BAD_DISTANCE or
 * OK. */
static void
exchange_finish(dw1000_t *dw, const struct dw1000_probe_twr_params *params,
                uint32_t xseq, struct dw1000_probe_record *rec)
{
    const bool     ss        = params->ss;
    const uint16_t own_addr  = params->own_addr;
    const uint16_t peer_addr = params->peer_addr;

    /* The receiver up for REPORT. Four-frame, the chip does
     * it at the end of FINAL (WAIT4RESP); single-sided there
     * is no FINAL, so it is armed here, the responder's pause
     * before REPORT covering the time that takes. */
    bool listening;
    if (ss) {
        rx_arm(dw, params->frame_timeout_us);
        listening   = true;
        rec->status = DW1000_PROBE_STATUS_NO_REPORT;
    } else {
        uint8_t  final_buf[FRAME_HDR_LEN];
        uint64_t t_sf;

        frame_build_header(final_buf, FRAME_TYPE_FINAL, xseq,
                           peer_addr, own_addr);
        rec->status = DW1000_PROBE_STATUS_NO_FINAL;
        listening   = frame_send(dw, params, final_buf, sizeof(final_buf),
                                 &t_sf, true);
        if (listening) {
            rec->t_sf     = t_sf;
            rec->present |= DW1000_PROBE_F_T_SF;
            rec->status   = DW1000_PROBE_STATUS_NO_REPORT;
        }
    }

    struct rx_capture report;
    dw1000_time_t report_deadline = dw1000_now() +
        report_delay_of(params) + params->frame_timeout_us;

    if (listening &&
        frame_wait(dw, FRAME_TYPE_REPORT, xseq, own_addr,
                   peer_addr, REPORT_LEN,
                   report_deadline, &report)) {
        report_decode(rec, &report);
        dw1000_probe_interval_offset(rec);

        if (dw1000_probe_distances(rec))
            rec->status = dw1000_probe_report_status(rec);
    }
}

/* Run the initiator's exchange @p xseq, the number on the wire: POLL,
 * RESPONSE, FINAL, REPORT, and this end's die, into @p rec (cleared
 * first, its seq @p seq, 0 for an uncounted one), and the host time the
 * POLL had left by into @p poll_at (untouched when it did not leave),
 * and the host time the exchange was over by, before the die read, into
 * @p ended. The POLL of an exchange not @p counted says so. */
static void
attempt(dw1000_t *dw, const struct dw1000_probe_twr_params *params,
        uint32_t xseq, uint32_t seq, bool counted,
        struct dw1000_probe_record *rec, dw1000_time_t *poll_at,
        dw1000_time_t *ended)
{
    const bool     ss        = params->ss;
    const uint16_t own_addr  = params->own_addr;
    const uint16_t peer_addr = params->peer_addr;

    memset(rec, 0, sizeof(*rec));
    rec->seq      = seq;
    rec->xseq     = xseq;
    rec->exchange = ss ? DW1000_PROBE_EXCHANGE_SS : DW1000_PROBE_EXCHANGE_DS;
    rec->status   = DW1000_PROBE_STATUS_NO_POLL;

    uint8_t poll_buf[FRAME_HDR_LEN + 1];
    size_t  poll_len = frame_build_header(poll_buf, FRAME_TYPE_POLL, xseq,
                                          peer_addr, own_addr);
    if (!counted)
        poll_buf[poll_len++] = POLL_FLAG_UNCOUNTED;

    uint64_t t_sp;
    if (frame_send(dw, params, poll_buf, poll_len, &t_sp, true)) {
        *poll_at      = dw1000_now();
        rec->t_sp     = t_sp;
        rec->present |= DW1000_PROBE_F_T_SP;
        rec->status   = DW1000_PROBE_STATUS_NO_RESPONSE;

        struct rx_capture response;
        dw1000_time_t deadline =
            dw1000_now() + params->frame_timeout_us;

        if (frame_wait(dw, FRAME_TYPE_RESPONSE, xseq, own_addr,
                       peer_addr, 0,
                       deadline, &response)) {
            record_from_response(rec, &response);
            exchange_finish(dw, params, xseq, rec);
        }
    }

    /* This end's die, in every record, read once the exchange is
     * over rather than between its frames, with the chip's state
     * just before it, a millisecond after the receiver stopped: a wait
     * that timed out leaves it listening (WAIT4RESP, then the
     * rx_timeout callback's re-arm), and so does double buffering. The
     * millisecond comes out of the gap, which follows. The next send
     * would take the receiver down anyway (frame_send_at()). */
    struct dw1000_probe_die die;

    *ended = dw1000_now();
    if (_dw1000_probe_die_read(dw, DW1000_PROBE_DIE_DOWN_UNKNOWN, false,
                               &die)) {
        rec->init_die_pmsc = die.pmsc;
        rec->present      |= DW1000_PROBE_F_INIT_DIE_PMSC;
        rec->init_temp = die.temp;
        rec->init_vbat = die.vbat;
        rec->present  |= DW1000_PROBE_F_INIT_TEMP | DW1000_PROBE_F_INIT_VBAT;
    }
}

/* Before an attempt: under a listen before the POLL, the listen, inside
 * the gap, the POLL at its end; the first POLL, and one whose gap the
 * CIR lines' write left too short for the two, after them. */
static void
before_attempt(dw1000_t *dw, const struct dw1000_probe_twr_params *params,
               dw1000_time_t gap_end)
{
    if (params->listen_frame != DW1000_PROBE_TWR_FRAME_POLL)
        return;

    const dw1000_time_t earliest = dw1000_now() + params->listen.listen_us +
                                   params->listen.idle_us;

    listen_before(dw, gap_end > earliest ? gap_end : earliest,
                  &params->listen);
}

/* After an attempt and what the caller made of it: the gap, from the end
 * of the exchange (@p ended, before the die read, whose millisecond the
 * gap holds), the CIR lines written inside it (none for an exchange not
 * @p counted), unless @p last; under a listen before the POLL, its end
 * is the listen's to wait for. Returns the gap's end. */
static dw1000_time_t
after_attempt(dw1000_t *dw, const struct dw1000_probe_twr_params *params,
              dw1000_time_t ended, bool last, bool counted,
              const struct dw1000_probe_origin *origin)
{
    const dw1000_time_t gap_end = ended + params->gap_us;

    if (!last) {
        if (counted)
            cir_between(origin);
        else
            cir_skip();
        if (params->listen_frame != DW1000_PROBE_TWR_FRAME_POLL)
            _dw1000_probe_events_sleep(dw, gap_end);
    }
    return gap_end;
}

/* An uncounted exchange's record, into END's account of them: the
 * initiator writes no line for it, so these counts are all the log keeps
 * of the settle phase's and the warm-up's losses. */
static void
uncounted_tally(struct dw1000_probe_twr_init_result *result,
                const struct dw1000_probe_record *rec)
{
    result->uncounted++;
    if (rec->status == DW1000_PROBE_STATUS_OK)
        result->uncounted_ok++;
    else if (rec->status == DW1000_PROBE_STATUS_NO_RESPONSE)
        result->uncounted_no_response++;
}

/* The settle phase: uncounted exchanges until both dies are done with
 * the rule (exchange.h), a SETTLE line per die each time its verdict
 * changes. Returns the exchanges it ran, numbered from 0 on the wire;
 * @p gap_end is the last one's gap's end. */
static uint32_t
settle_phase(dw1000_t *dw, const struct dw1000_probe_twr_params *params,
             const struct dw1000_probe_origin *origin,
             void (*emit_line)(const char *line),
             struct dw1000_probe_twr_init_result *result,
             dw1000_time_t *gap_end)
{
    struct dw1000_probe_settle_pair pair;
    const dw1000_time_t start = dw1000_now();
    uint32_t n = 0;

    dw1000_probe_settle_pair_start(&pair, &params->settle_params);
    while (!dw1000_probe_settle_pair_done(&pair)) {
        struct dw1000_probe_record rec;
        dw1000_time_t poll_at = 0, ended;
        char line[DW1000_PROBE_RECORD_MAX];

        before_attempt(dw, params, *gap_end);
        attempt(dw, params, n, 0, false, &rec, &poll_at, &ended);
        n++;
        uncounted_tally(result, &rec);

        const bool have[DW1000_PROBE_SETTLE_DIE__COUNT] = {
            [DW1000_PROBE_SETTLE_DIE_INIT] =
                (rec.present & DW1000_PROBE_F_INIT_TEMP) != 0,
            [DW1000_PROBE_SETTLE_DIE_RESP] =
                (rec.present & DW1000_PROBE_F_RESP_TEMP) != 0,
        };
        const int16_t temp[DW1000_PROBE_SETTLE_DIE__COUNT] = {
            [DW1000_PROBE_SETTLE_DIE_INIT] = rec.init_temp,
            [DW1000_PROBE_SETTLE_DIE_RESP] = rec.resp_temp,
        };
        const dw1000_time_t now = dw1000_now();
        const unsigned changed =
            dw1000_probe_settle_pair_feed(&pair, now - start, have, temp);

        for (int d = 0; d < DW1000_PROBE_SETTLE_DIE__COUNT; d++) {
            if ((changed & (1u << d)) == 0)
                continue;
            dw1000_probe_settle_die_format(line, sizeof(line),
                &pair.rule[d], (uint32_t)((now - start) / 100000u),
                (dw1000_probe_settle_die_t)d, origin);
            emit_line(line);
        }

        /* Never the last exchange: the warm-up or the counted ones
         * follow. */
        *gap_end = after_attempt(dw, params, ended, false, false, origin);
    }
    result->settle_init = pair.rule[DW1000_PROBE_SETTLE_DIE_INIT].state;
    result->settle_resp = pair.rule[DW1000_PROBE_SETTLE_DIE_RESP].state;
    result->settled_after = n;
    return n;
}

struct dw1000_probe_twr_init_result
dw1000_probe_twr_init_run(dw1000_t *dw,
                          const struct dw1000_probe_twr_params *params,
                          const char *node_name,
                          void (*emit_line)(const char *line))
{
    const long     count     = params->count;
    const long     warmup    = params->warmup;

    const struct dw1000_probe_origin origin = {
        .node = node_name,
        .role = DW1000_PROBE_ROLE_TWR_INIT,
        .run  = _dw1000_probe_run_id(),
    };
    struct dw1000_probe_twr_init_result result = {
        .settle_init = DW1000_PROBE_SETTLE_SAMPLING,
        .settle_resp = DW1000_PROBE_SETTLE_SAMPLING,
    };
    struct dw1000_probe_params ran;
    char    line[DW1000_PROBE_RECORD_MAX];
    long    total;
    long    i;

    /* Refused before the SETUP line: a negative warm-up would overflow
     * the saturation below and run for ever, and an initiator whose
     * peer is itself has nobody to range. */
    if (!dw1000_probe_twr_params_valid(params) ||
        params->own_addr == params->peer_addr) {
        result.failed = true;
        return result;
    }
    /* Saturated: a count near LONG_MAX would overflow the sum and run
     * nothing. */
    total = count > LONG_MAX - warmup ? LONG_MAX : warmup + count;

    _dw1000_probe_events_start(dw);
    heard_reset();
    cir_start(params, FRAME_TYPE_RESPONSE, FRAME_TYPE_REPORT);
    _dw1000_probe_capture_max_noise_set(true);
    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_TWR_INIT);
    ran.twr = *params;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            DW1000_PROBE_SEND_IMMEDIATE, params->cir,
                            params->len);

    /* The cross-exchange offset, from consecutive counted POLLs: the
     * previous record and when its POLL left, by host time, which does
     * not wrap where the 40-bit counter does. */
    struct dw1000_probe_poll_ivl ivl = { 0, 0, 0 };
    struct dw1000_probe_record   prev = { 0 };
    dw1000_time_t                prev_at = 0;
    bool                         have_prev = false;
    dw1000_time_t                gap_end = dw1000_now();
    uint32_t                     settled = 0;

    /* The settle phase, then a fresh frame account: STATS covers the
     * warm-up and the counted exchanges, as without the phase. */
    if (params->settle) {
        settled = settle_phase(dw, params, &origin, emit_line, &result,
                               &gap_end);
        heard_reset();
    }

    for (i = 0; i < total; i++) {
        struct dw1000_probe_record rec;
        dw1000_time_t poll_at = 0, ended;
        const bool    counted = (i >= warmup);

        before_attempt(dw, params, gap_end);
        /* The exchange number on the wire: every attempt's, the settle
         * phase's and the warm-up's included, so 32 bits wrapping, as
         * the header carries it. */
        attempt(dw, params, settled + (uint32_t)i,
                (uint32_t)(counted ? i - warmup : 0), counted, &rec,
                &poll_at, &ended);

        if (counted) {
            if (have_prev && poll_at - prev_at < DW1000_PROBE_POLL_IVL_MAX_US)
                (void)dw1000_probe_poll_ivl_add(&ivl, &prev, &rec);
            prev      = rec;
            prev_at   = poll_at;
            have_prev = (rec.present & DW1000_PROBE_F_T_SP) != 0;
            result.attempted++;
            if (rec.status == DW1000_PROBE_STATUS_OK)
                result.ok++;
            dw1000_probe_record_format(line, sizeof(line), &rec, &origin);
            emit_line(line);
        } else {
            uncounted_tally(&result, &rec);
        }

        gap_end = after_attempt(dw, params, ended, i + 1 >= total,
                                counted, &origin);
    }

    stats_emit(dw, result.attempted, result.ok, &ivl, &origin, emit_line);
    if (params->settle)
        _dw1000_probe_end_emit(emit_line, &origin,
                               "attempted=%" PRIu32 " ok=%" PRIu32
                               " settle_init=%s settle_resp=%s"
                               " settle_exchanges=%" PRIu32
                               " uncounted=%" PRIu32 " uncounted_ok=%" PRIu32
                               " uncounted_no_response=%" PRIu32,
                               result.attempted, result.ok,
                               dw1000_probe_settle_state_name(
                                   result.settle_init),
                               dw1000_probe_settle_state_name(
                                   result.settle_resp),
                               result.settled_after, result.uncounted,
                               result.uncounted_ok,
                               result.uncounted_no_response);
    else
        _dw1000_probe_end_emit(emit_line, &origin,
                               "attempted=%" PRIu32 " ok=%" PRIu32
                               " settle_init=- settle_resp=-"
                               " settle_exchanges=-"
                               " uncounted=%" PRIu32 " uncounted_ok=%" PRIu32
                               " uncounted_no_response=%" PRIu32,
                               result.attempted, result.ok,
                               result.uncounted, result.uncounted_ok,
                               result.uncounted_no_response);
    cir_end(&origin);
    _dw1000_probe_capture_max_noise_set(false);
    return result;
}
