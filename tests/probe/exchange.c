/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The two-node exchange, driven through port/emulation so that none of it
 * needs a chip.
 *
 * The responder's two promises about a link that is not working:
 *
 *  - IT ENDS. A twr resp run whose POLL never arrives returns, with its
 *    STATS line. Silence is the one report an instrument must never
 *    produce, because it is indistinguishable from a crash.
 *
 *  - IT SAYS WHAT IT HEARD. "The receiver heard nothing" and "the
 *    receiver heard frames and rejected every one of them" are different
 *    defects with different fixes, and the STATS line separates them:
 *    `rx_frames=` against the eight `drop_` counts.
 *
 * And the initiator, the end that records, against a stub that answers as
 * a responder would: a four-frame exchange resolves and its record
 * carries the responder's instants and readings as REPORT brought them, a
 * sub-zero temperature and an absent power included; a single-sided
 * exchange (three frames) resolves with the instants it has; a lost REPORT is a
 * `no-report` record with no distance; and an unanswered POLL is a
 * `no-response` one.
 *
 * And the roles a node runs alone (<dw1000/probe/solo.h>), against the
 * same medium: that tx sends what it was asked and is told of every
 * completion, and that its jitter moves each frame within its slot and
 * refuses a jitter not below the gap; that dsend sends each frame
 * delayed, counts the late ones and runs under its io and cpu loads,
 * its END line carrying the driver's delayed-send figures; that rx
 * counts what arrives and, separately, what the chip
 * rejected; that rx under the settle rule ends on the rule's verdict; and
 * that temperature takes one reading when given no duration and a
 * reading per interval when given one. The medium's die never moves, so
 * the settle step settles on the second window it can compare, which is
 * the rule's own minimum.
 *
 * And the run's radio (<dw1000/probe/radio.h>): that the shared option
 * spelling takes what the driver takes and refuses, with a reason, what
 * it refuses, the combination included; that the SETUP line reads back
 * the radio the chip holds; and that reconfiguring moves it, the PRF and
 * the RXPACC adjustment the power estimate rests on included.
 *
 * Both POLL budgets are set to milliseconds in twr_params() below. A gate
 * cannot prove that a wait ends by waiting out a sixty-second wait, and
 * the defaults are a property of the bench's harness rather than of this
 * code; they are fields of dw1000_probe_twr_params for that reason.
 *
 * And the exchange number, 32 bits on the wire: a responder sends back
 * all of a POLL's, and drops as `drop_seq` a FINAL whose low byte is the
 * exchange's and whose upper bits are not. The stub delivers that FINAL
 * when the node's RESPONSE goes out, the hook the stand-in responder
 * uses for its own replies.
 *
 * And the responder's reply timing (dw1000_probe_twr_params::reply),
 * against a stub that stamps on the model's own clock: in each of the
 * three modes, single and double sided, the exchange completes, the
 * TWRR line and REPORT carry the mode and the reply time; a `lead`
 * RESPONSE's TX timestamp is the POLL's RX timestamp plus the lead on
 * the 512-tick grid plus the antenna delay, and a `wait` one is at least
 * the reply time after it; a `lead` start already past is refused, and
 * counted; and a reply time outside the range is refused, before
 * anything is emitted. The initiator prints the mode REPORT brought, in
 * each of the three.
 *
 * And padding (dw1000_probe_twr_params::len), each end on its own:
 * the initiator's POLL and FINAL, the responder's RESPONSE and REPORT,
 * every one at the padded length on the medium and at its own length
 * without the option; padded frames from the far end taken, their pad
 * ignored; and the initiator's records, single and double sided, the
 * same as unpadded ones but for what the stub's clock moves, the raw
 * time tracking registers there and init_ttck_ppm computed from them.
 *
 * And CIR mode, in the build with DW1000_WITH_ACCUMULATOR and the
 * model's test hooks (tests/tests-probe.sh): each end's CIR lines, the
 * initiator's RESPONSE and REPORT, the responder's POLL and FINAL, the
 * content the model's receive plan gave, written between exchanges, single
 * and double buffered, and a third frame in one exchange printed as a
 * lost CIR. The default build checks that the mode is refused there.
 *
 * And every step that runs a twr role twice: single buffered, then
 * double buffered, as the Unix probe runs by default, its lines named
 * " (double buffered)". Double buffered the driver keeps the receiver up
 * after a frame and no RX_CONFIG asks for the next, so the stub then
 * delivers each queued frame after the first by time (stub::timed).
 *
 * And, in that build, that a frame completed after the role's last wait,
 * its interrupt edge held back by the model, is counted in the STATS
 * line rather than dropped by the receiver's turn-off: an initiator
 * nobody answers, whose record line places the frame.
 *
 * WHAT THIS DOES NOT COVER. The exchange's `drop_unwatched` and
 * `drop_overrun` are not forced as races: both are races by
 * construction, and a test that produced one on demand would be pinning
 * its own scheduler; the held-edge step above places its frame instead.
 * The same frame before frame_send()'s turn-off is not placed: no line
 * of the role's falls between that send's last wait and its pass.
 * The receiver's own overrun is: the rx role's `overruns`, double
 * buffered, with rx_ok held while a burst fills both buffers, counted
 * apart from what the chip rejected.
 *
 * The medium is a thread and the rule it must keep is smoke.c's, for
 * the reason given at the top of that file: every request is answered.
 * The line callback runs on the model's own IRQ thread, once per edge,
 * with no lock held (port/emulation/README.md, Threads), so it may call
 * the driver; here it only signals, because the probe's roles take the
 * events themselves, on their own thread (osal.h).
 *
 * The whole run is under alarm(60).
 */

#if defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE     /* cpu_set_t and the _np affinity calls */
#endif

#include <errno.h>
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#if defined(__FreeBSD__)
#include <sys/param.h>
#include <sys/cpuset.h>
#include <pthread_np.h>
typedef cpuset_t cpus_t;
#define HAVE_AFFINITY
#elif defined(__linux__)
typedef cpu_set_t cpus_t;
#define HAVE_AFFINITY
#endif

/* First of the project's headers, so that it is compiled alone: a
 * declaration it guards on an option another header defines would be
 * dropped here, and the delayed tx steps below would not build. */
#include "dw1000/probe/solo.h"

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"
#include "dw1000/emulation.h"
#include "dw1000/osal.h"
#include "dw1000/probe/callbacks.h"
#include "dw1000/probe/exchange.h"
#include "dw1000/probe/osal.h"
#include "dw1000/probe/record.h"
#include "dw1000/probe/role.h"
#include "dw1000/probe/radio.h"
#include "dw1000/probe/run.h"
#include "dw1000/probe/settle.h"
#include "rsvc.h"

#define CHECK_REASON_MAX 512
#include "../common/check.h"
#include "repro.h"
#include "dieread.h"
#include "../emulation/stub.h"

/* A step's verdict, and if it passed, the die reads it took: at least
 * @p min, each with the receiver down a millisecond (dieread.h). */
static const char *
watched(const char *why, unsigned min)
{
    if (why != NULL)
	return why;
    return die_watch_verdict(&die_watch, min, reason, sizeof(reason));
}

#define WATCHED(min, call) (die_watch_reset(), watched((call), (min)))


/*----------------------------------------------------------------------*/
/* Frame check sequence                                                 */
/*----------------------------------------------------------------------*/

/*----------------------------------------------------------------------*/
/* Reporting                                                            */
/*----------------------------------------------------------------------*/

/*----------------------------------------------------------------------*/
/* The stub medium                                                      */
/*----------------------------------------------------------------------*/

/* Same fake clock as smoke.c: nothing here measures a duration, the
 * stamps only have to move and stay ordered. */
#define STUB_CLOCK_START  0x0000010000000ull
#define STUB_CLOCK_STEP   63897600ull
#define STUB_CLOCK_MASK   ((1ull << DW1000_TIME_CLOCK_BITS) - 1)

/* Between one queued frame and the next. The model is single buffered,
 * so frames arriving faster than the role takes them would be lost or
 * counted as overruns rather than as the reasons this test is asserting.
 * Ten milliseconds is margin enough to make the attribution
 * deterministic without making the test slow. */
#define STUB_DELIVER_GAP_US 10000

/* The model, for the steps that give it a carrier integrator or the
 * receive diagnostics, the stub's hook included. */
static struct dw1000_emulation *g_emulation;

#define QUEUE_MAX  8
#define TX_AT_MAX  16
#define FRAME_MAX  127          /* a standard frame: a padded one fits */

struct queued {
    uint8_t data[FRAME_MAX];
    size_t  len;                /* without the CRC the model appends */
};

struct stub {
    int      fd;
    char     path[sizeof(((struct sockaddr_un *)0)->sun_path)];

    pthread_mutex_t lock;
    uint64_t clock;

    /* Frames to hand the node, one per RX_CONFIG, oldest first. Refilled
     * by the main thread between steps, while no role is running. */
    struct queued queue[QUEUE_MAX];
    unsigned      queued;
    unsigned      sent;

    /* Standing in for a responder, for the initiator's steps: answer each
     * POLL with a RESPONSE and, unless told not to, each FINAL (or, single
     * sided, the re-arm after RESPONSE) with a REPORT. */
    int           peer;          /* PEER_OFF, PEER_ANSWERS, PEER_NO_REPORT */
    bool          peer_ss;
    bool          report_no_die; /* REPORT: the die read was refused    */
    bool          report_no_pmsc;/* REPORT: an older responder's, the die
                                    and no PMSC_STATE beside it          */
    bool          report_no_rf;  /* REPORT: no t_rf, as a single-sided
                                  * responder's has                     */
    bool          report_far_sr; /* one-shot: the next REPORT's t_sr is
                                  * PEER_FAR_SR early                   */
    bool          report_stray;  /* one-shot: in the next REPORT's place,
                                  * a header-only 'T' for another node  */
    bool          report_echo;   /* REPORT: t_rp and t_rf are the node's
                                  * own POLL and FINAL stamps plus
                                  * PEER_ECHO_TOF, a responder whose
                                  * clock runs at the node's rate      */
    uint64_t      poll_stamp;    /* the TX stamp of the node's last POLL */
    uint64_t      final_stamp;   /* ... and of its last FINAL          */
    bool          report_pending;/* single-sided: on the next RX_CONFIG  */
    uint32_t      pending_seq;

    /* One-shot: the next POLL's completion is followed by a foreign
     * frame, both delivered before the TX request is answered, so the
     * node takes the frame in its send's own pass, outside any wait. */
    bool          gap_foreign;

    /* While set, a TX request is answered and its completion never
     * sent: the frame stays on the air until the node turns the
     * transmitter off. */
    bool          hold_tx_done;

    /* While set, a TX request's completion is sent before the request is
     * answered: it stands on the chip, its edge latched, by the time the
     * send returns, so that the role's next slot finds it raised however
     * the host schedules the medium's thread. */
    bool          done_first;

    /* When each TX request arrived, on the host's clock, in us: the
     * schedule a tx run kept. Reset by the step that reads it. */
    uint64_t      tx_at[TX_AT_MAX];
    unsigned      ntx;

    /* For the same requests: the device clock when each arrived, and the
     * 40-bit timestamp a delayed send carries in the frame's first five
     * bytes, little-endian. The timestamp is what the frame says it
     * leaves at; the clock is the latest the read that dated it can
     * have been. */
    uint64_t      tx_clk[TX_AT_MAX];
    uint64_t      tx_stamp[TX_AT_MAX];

    /* And each request's first twelve bytes: a probe frame's header; and
     * the frame's length on the medium, the PSDU, CRC included. */
    uint8_t       tx_hdr[TX_AT_MAX][12];
    size_t        tx_len[TX_AT_MAX];
    uint8_t       tx_flags[TX_AT_MAX]; /* a POLL's octet after its header,
                                          0 when it has none            */

    /* Every POLL the node sent since they were zeroed, past TX_AT_MAX
     * too: those whose flags octet says uncounted, and the rest. */
    unsigned      polls_uncounted;
    unsigned      polls_counted;

    /* The PSDU length, CRC included, the stand-in pads every frame it
     * sends to (its RESPONSE, REPORT and FINAL); 0 sends each at its own
     * length. Zeros after the frame's fields, as a padded probe sends. */
    size_t        peer_pad;

    /* One-shot: the node's next RESPONSE is followed by a FINAL carrying
     * this exchange number, delivered as the stand-in initiator answers
     * a RESPONSE: on the receiver WAIT4RESP put up. */
    bool          final_after;
    uint32_t      final_xseq;

    /* The reply mode and time the stand-in's REPORT carries. */
    uint8_t       report_reply;
    uint32_t      report_reply_us;

    /* While set, the stamps are the model's clock rather than the stub's
     * own: a queued frame's RX stamp is dw1000_emulation_clock() as it is
     * delivered, less rx_back_us; an immediate send's TX stamp is that
     * clock as the request arrives, on the grid, plus the antenna delay
     * (a delayed one's the model sets itself). What a reply time is
     * measured on. */
    bool          real_clock;
    uint32_t      rx_back_us;

    /* The last REPORT the node sent, as on the medium, CRC included. */
    uint8_t       report_frame[FRAME_MAX];
    size_t        report_len;

    /* The presence octets (payload 23 and 24) of the REPORTs the node
     * sent since nreports was cleared, in order: the first REPORTS_MAX. */
#define REPORTS_MAX 4
    uint16_t      report_presence[REPORTS_MAX];
    unsigned      nreports;

    /* The source address the stand-in puts in that FINAL, and in the
     * RESPONSE it answers a POLL with: 0 is its own, PEER_ADDR. */
    uint16_t      final_src;
    uint16_t      resp_src;

    /* With final_after: the diagnostics the model gives the frames it
     * receives from the FINAL on, set as the FINAL is delivered, so that
     * they differ from the POLL's. NULL leaves the POLL's in place. */
    const struct dw1000_emulation_rx_diagnostics *final_diag;

    /* Who the last RX_CONFIG came from: where a frame the stub sends
     * of its own accord, outside any request, goes (burst_entry()). */
    struct sockaddr_un rx_peer;
    socklen_t          rx_peerlen;

    /* Delivery by time, for a double buffered node: its driver keeps
     * the receiver up after a frame, so no RX_CONFIG asks for the next
     * one. While set, the first queued frame goes on an RX_CONFIG, as
     * otherwise, and each later one STUB_DELIVER_GAP_US after the last
     * frame or completion the stub handed the node (last_us, the host's
     * clock), to rx_peer; an RX_CONFIG then delivers nothing. */
    bool          timed;
    uint64_t      last_us;

    /* With timed: the time from last_us to the next frame; 0 for
     * STUB_DELIVER_GAP_US. */
    uint64_t      timed_gap_us;
};

#define PEER_OFF        0
#define PEER_ANSWERS    1
#define PEER_NO_REPORT  2

/* What the stub's REPORT says, and so what the initiator's record must
 * show. The instants are 40-bit values with every byte different, so a
 * word read from the wrong offset cannot pass for the right one. Each
 * follows the one before by about a stub clock step, as the initiator's
 * own intervals do, so that every estimate fits its field: a distance
 * past int32_t tenths of a millimetre is left absent. */
#define PEER_T_RP   0x0102030405ull
#define PEER_T_SR   0x0105D31415ull
#define PEER_T_RF   0x0109A32425ull
/* How much earlier than PEER_T_SR a far REPORT puts t_sr: reply1 then
 * comes out some 2e8 ticks below zero, so that ss, (round1 - reply1) / 2,
 * is past int32_t tenths of a millimetre whatever round1 the stub's clock
 * gives, while every instant is still there. */
#define PEER_FAR_SR (1ull << 28)
/* With report_echo, what the stand-in adds to the node's POLL and FINAL
 * stamps to make its t_rp and t_rf: a time of flight, about 1 m. */
#define PEER_ECHO_TOF 213ull
#define PEER_TEMP   (-150)          /* -1.50 degrees: sign extension */
#define PEER_VBAT   3296
#define PEER_RX     8125            /* -81.25 dBm                    */
#define PEER_MAX_NOISE 3201         /* REPORT's LDE_THRESH            */
#define PEER_DIE_PMSC  3            /* PMSC_STATE at the die read: RX WAIT,
                                       not a state the model's own read
                                       returns at the initiator's        */

/* The responder's eight receive diagnostics, as REPORT's payload octets
 * 25 to 40 carry them, and the initiator's own, the model's for every frame it
 * receives. Every one different, so that a word read from the wrong
 * offset, or a side swapped for the other, cannot pass. */
static const uint16_t peer_diag[8] = {
    1021, 1022, 48000, 12001, 12002, 12003, 61, 23001,
};
/* The model's values for the FINAL, every one different from
 * init_diag's, so a line that carried the POLL's cannot pass. */
static const struct dw1000_emulation_rx_diagnostics final_diag = {
    .rxpacc   = 881,   .rxpacc_nosat = 882,
    .fp_index = 46100, .fp_ampl1 = 10001, .fp_ampl2 = 10002,
    .fp_ampl3 = 10003, .std_noise = 71,   .cir_pwr = 21001,
    .lde_thresh = 3301,
};
static const struct dw1000_emulation_rx_diagnostics init_diag = {
    .rxpacc   = 993,   .rxpacc_nosat = 994,
    .fp_index = 47900, .fp_ampl1 = 11001, .fp_ampl2 = 11002,
    .fp_ampl3 = 11003, .std_noise = 59,   .cir_pwr = 22001,
    .lde_thresh = 3401,
};

/* The accumulator content the CIR steps give every frame, NULL for
 * zeros. Written by the main thread outside a run; the stub reads it
 * under its lock, while a run it set up is going. */
static const uint8_t *model_cir;

/* The model's default receive plan: @p diag (NULL for zeros), the
 * integrator @p car_int and, in the CIR build, @p cir as the accumulator
 * content (NULL for zeros). */
static void
model_rx(const struct dw1000_emulation_rx_diagnostics *diag,
	 int32_t car_int, const uint8_t *cir)
{
    struct dw1000_emulation_rx_plan p = { .carrier_integrator = car_int };

    if (diag != NULL)
	p.diag = *diag;
#if DW1000_WITH_ACCUMULATOR
    p.accumulator     = cir;
    p.accumulator_len = DW1000_LEN_ACC_MEM;
#else
    (void)cir;
#endif
    dw1000_emulation_rx_default(g_emulation, &p);
}

/* The host's monotonic clock in us, as the stub dates a TX request. */
static uint64_t
host_us(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

/* The stub has just handed the node a frame or a completion: where a
 * timed delivery counts its gap from. */
static void
stub_mark(struct stub *s)
{
    uint64_t now = host_us();

    pthread_mutex_lock(&s->lock);
    s->last_us = now;
    pthread_mutex_unlock(&s->lock);
}

static uint64_t
stub_stamp(struct stub *s)
{
    uint64_t now = s->clock;

    s->clock = (s->clock + STUB_CLOCK_STEP) & STUB_CLOCK_MASK;
    return now;
}

static void
put_u16le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
}

static void
put_u40le(uint8_t *p, uint64_t v)
{
    int i;

    for (i = 0; i < 5; i++)
	p[i] = (uint8_t)(v >> (8 * i));
}

/* Hand the node one frame, as the medium hands any: an RX packet raising
 * the interrupt line. @p len excludes the FCS, which is appended here. */
static void
stub_deliver(struct stub *s, const struct sockaddr_un *peer,
	     socklen_t peerlen, const uint8_t *frame, size_t len)
{
    struct dw1000_driver_iopkt out;
    uint64_t stamp;
    uint16_t fcs = crc16_ccitt(frame, len);

    pthread_mutex_lock(&s->lock);
    stamp = stub_stamp(s);
    pthread_mutex_unlock(&s->lock);

    memset(&out, 0, sizeof(out));
    out.drvid        = 0;
    out.type         = DW1000_RSVC_RX;
    out.rx.timestamp = stamp;
    memcpy(out.rx.frame, frame, len);
    out.rx.frame[len]     = (uint8_t)(fcs & 0xff);
    out.rx.frame[len + 1] = (uint8_t)(fcs >> 8);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0, RSVC_HDR_FLG_INTERRUPT,
	      &out, offsetof(struct dw1000_driver_iopkt, rx.frame) + len + 2);
    stub_mark(s);
}

/* The probe's 12-byte header, built here rather than shared with
 * exchange.c on purpose: a test that built its frames with the code
 * under test would agree with it however wrong both were. */
static size_t
peer_header(uint8_t *f, char type, uint32_t seq)
{
    memset(f, 0, 12);
    f[0] = 'd'; f[1] = 'w'; f[2] = 'p';
    f[3] = (uint8_t)type;
    f[4] = (uint8_t)seq;            /* the exchange number, bits 0-7  */
    f[5] = 0x39; f[6] = 0xc9;       /* dst: the initiator, OWN_ADDR  */
    f[7] = 0x0b; f[8] = 0x00;       /* src: this stand-in, PEER_ADDR */
    f[9]  = (uint8_t)(seq >>  8);   /* ... and bits 8-31             */
    f[10] = (uint8_t)(seq >> 16);
    f[11] = (uint8_t)(seq >> 24);
    return 12;
}

/* The exchange number a frame of the node's carries, all 32 bits. */
static uint32_t
frame_xseq(const uint8_t *f)
{
    return (uint32_t)f[4]         | ((uint32_t)f[9]  <<  8) |
	   ((uint32_t)f[10] << 16) | ((uint32_t)f[11] << 24);
}

/* REPORT, little-endian, packed by width after the 12-byte header: t_rp
 * at 0, t_sr at 5, t_rf at 10 (5 bytes each), then 2 bytes each:
 * temperature at 15, voltage 17, receive power 19, first-path power 21,
 * presence 23 (bit 0 t_rf, bit 1 rx, bit 2 fp, bit 3 die, bit 4
 * diagnostics, bit 5 LDE threshold), then the eight receive diagnostics
 * from 25, the reply mode at 41 (1 byte), the reply time at 42 (4 bytes)
 * and the LDE threshold at 46 (2 bytes). 48 bytes.
 * The first-path power is left absent, to see it printed `-`. */
/* The length, without the FCS, the stand-in sends a frame of @p len
 * octets at: padded to peer_pad when that is set. Its frame buffers are
 * FRAME_MAX octets of zeros, so the pad is zeros. */
static size_t
peer_len(struct stub *s, size_t len)
{
    size_t pad;

    pthread_mutex_lock(&s->lock);
    pad = s->peer_pad;
    pthread_mutex_unlock(&s->lock);
    return pad != 0 ? pad - DW1000_CRC_LENGTH : len;
}

static void
peer_report(struct stub *s, const struct sockaddr_un *peer,
	    socklen_t peerlen, uint32_t seq, bool with_rf, bool with_die)
{
    uint8_t f[FRAME_MAX] = { 0 };
    size_t  n = peer_header(f, 'T', seq);
    uint64_t t_sr = PEER_T_SR;
    uint64_t t_rp = PEER_T_RP;
    uint64_t t_rf = PEER_T_RF;
    unsigned i;

    pthread_mutex_lock(&s->lock);
    if (s->report_far_sr)
	t_sr -= PEER_FAR_SR;
    s->report_far_sr = false;
    if (s->report_echo) {
	t_rp = (s->poll_stamp  + PEER_ECHO_TOF) & STUB_CLOCK_MASK;
	t_rf = (s->final_stamp + PEER_ECHO_TOF) & STUB_CLOCK_MASK;
    }
    pthread_mutex_unlock(&s->lock);

    put_u40le(&f[n + 0], t_rp);
    put_u40le(&f[n + 5], t_sr);
    put_u40le(&f[n + 10], with_rf ? t_rf : 0);
    put_u16le(&f[n + 15], with_die ? (uint16_t)(int16_t)PEER_TEMP : 0);
    put_u16le(&f[n + 17], with_die ? PEER_VBAT : 0);
    put_u16le(&f[n + 19], PEER_RX);
    put_u16le(&f[n + 21], 0);
    pthread_mutex_lock(&s->lock);
    bool with_pmsc = with_die && !s->report_no_pmsc;
    pthread_mutex_unlock(&s->lock);
    put_u16le(&f[n + 23],
	      (with_rf ? 1u : 0u) | 2u | (with_die ? 8u : 0u) | 16u | 32u |
	      (with_pmsc ? (64u | (PEER_DIE_PMSC << 8)) : 0u));
    for (i = 0; i < 8; i++)
	put_u16le(&f[n + 25 + i * 2], peer_diag[i]);
    pthread_mutex_lock(&s->lock);
    f[n + 41] = s->report_reply;
    put_u16le(&f[n + 42], (uint16_t)s->report_reply_us);
    put_u16le(&f[n + 44], (uint16_t)(s->report_reply_us >> 16));
    pthread_mutex_unlock(&s->lock);
    put_u16le(&f[n + 46], PEER_MAX_NOISE);
    stub_deliver(s, peer, peerlen, f, peer_len(s, 12 + 48));
}

/* A host that does not drain its receive buffers: armed by a step, the
 * next rx_ok blocks once the probe's own callback has read its frame
 * out, before the driver releases the buffer, until burst_entry() has
 * sent its burst and releases it. Each side waits for the other at most
 * RX_HOLD_US, so that a hold nobody releases, or a burst nobody holds
 * for, fails its step instead of hanging the run. Guarded by its lock:
 * the hold is on the role's thread, the release on the burst's. Not on
 * the stub's: the driver asks the stub for the receiver (RX_CONFIG)
 * before rx_ok, and a stub waiting for that hold would never answer. */
#define RX_HOLD_US 500000u

/* Between two frames of a burst, and after the last one before the
 * release: the model takes each on its own thread, and has to have
 * taken them all, the overrun included, before the node looks. */
#define STUB_BURST_GAP_US    1000u
#define STUB_BURST_SETTLE_US 50000u

static struct {
    pthread_mutex_t lock;
    pthread_cond_t  cond;
    bool     armed;     /* the next rx_ok holds                       */
    bool     holding;   /* an rx_ok is held                           */
    bool     released;  /* the burst has released it                 */
    bool     timed_out; /* a side gave up waiting for the other       */
    unsigned after;     /* rx_ok callbacks after the release          */
} rx_hold = { .lock = PTHREAD_MUTEX_INITIALIZER,
	      .cond = PTHREAD_COND_INITIALIZER };

/* With rx_hold.lock held: wait until @p flag, a member of rx_hold, is
 * set, for at most RX_HOLD_US. Returns whether it was. */
static bool
rx_hold_wait(const bool *flag)
{
    struct timespec until;

    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_sec  += RX_HOLD_US / 1000000u;
    until.tv_nsec += (long)(RX_HOLD_US % 1000000u) * 1000;
    if (until.tv_nsec >= 1000000000) {
	until.tv_sec++;
	until.tv_nsec -= 1000000000;
    }
    while (!*flag)
	if (pthread_cond_timedwait(&rx_hold.cond, &rx_hold.lock,
				   &until) == ETIMEDOUT)
	    return *flag;
    return true;
}

/* Hand the node queued frame @p q, its RX stamp @p stamp, or with
 * @p real the model's clock now less @p back_us. */
static void
queued_send(struct stub *s, const struct sockaddr_un *peer,
	    socklen_t peerlen, const struct queued *q, uint64_t stamp,
	    bool real, uint32_t back_us)
{
    struct dw1000_driver_iopkt out;

    if (real)
	stamp = (dw1000_emulation_clock() -
		 DW1000_USEC_TO_CLOCK((uint64_t)back_us)) & STUB_CLOCK_MASK;

    memset(&out, 0, sizeof(out));
    out.drvid        = 0;
    out.type         = DW1000_RSVC_RX;
    out.rx.flags     = 0;
    out.rx.timestamp = stamp;
    memcpy(out.rx.frame, q->data, q->len);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &out,
	      offsetof(struct dw1000_driver_iopkt, rx.frame) + q->len);
    stub_mark(s);
}

/* With delivery by time: the next queued frame, if it is due, sent to
 * where the last RX_CONFIG came from. Returns the milliseconds until
 * the one after is due, or -1 when none is waiting. */
static int
stub_timed(struct stub *s)
{
    struct sockaddr_un peer;
    socklen_t          peerlen;
    struct queued      q;
    uint64_t now = host_us(), due, stamp;
    uint32_t back_us;
    bool     real;

    pthread_mutex_lock(&s->lock);
    if (!s->timed || s->sent == 0 || s->sent >= s->queued ||
	s->rx_peerlen == 0) {
	pthread_mutex_unlock(&s->lock);
	return -1;
    }
    due = s->last_us + (s->timed_gap_us != 0 ? s->timed_gap_us
					       : STUB_DELIVER_GAP_US);
    if (now < due) {
	pthread_mutex_unlock(&s->lock);
	return (int)((due - now + 999u) / 1000u);
    }
    q       = s->queue[s->sent++];
    stamp   = stub_stamp(s);
    real    = s->real_clock;
    back_us = s->rx_back_us;
    peer    = s->rx_peer;
    peerlen = s->rx_peerlen;
    pthread_mutex_unlock(&s->lock);

    queued_send(s, &peer, peerlen, &q, stamp, real, back_us);
    return 0;
}

static void
stub_uwb_io(struct stub *s, const struct sockaddr_un *peer, socklen_t peerlen,
	    uint64_t id, const uint8_t *payload, size_t paylen)
{
    struct dw1000_driver_iopkt in, out;

    memset(&in, 0, sizeof(in));
    memcpy(&in, payload, paylen < sizeof(in) ? paylen : sizeof(in));

    switch (in.type) {
    case DW1000_RSVC_TX: {
	uint64_t        stamp, frame_stamp = 0;
	uint64_t        clk = dw1000_emulation_clock();
	struct timespec ts;
	unsigned        b;
	bool            gap, hold, first, fin;
	uint32_t        fin_xseq;
	uint16_t        fin_src;
	const struct dw1000_emulation_rx_diagnostics *fin_diag;
	const uint8_t  *fin_cir;

	for (b = 0; b < 5; b++)
	    frame_stamp |= (uint64_t)in.tx.frame[b] << (8 * b);
	clock_gettime(CLOCK_MONOTONIC, &ts);
	pthread_mutex_lock(&s->lock);
	if (s->ntx < TX_AT_MAX) {
	    s->tx_clk[s->ntx]   = clk;
	    s->tx_stamp[s->ntx] = frame_stamp;
	    memcpy(s->tx_hdr[s->ntx], in.tx.frame, sizeof(s->tx_hdr[0]));
	    /* The port sends the frame at its true length, the rest of the
	     * packet before it being fixed. */
	    s->tx_len[s->ntx]   = paylen - (DW1000_DRIVER_PKTMAXLEN_TX -
					    DW1000_FRAME_MAXSIZE);
	    s->tx_flags[s->ntx] = s->tx_len[s->ntx] > 12 + DW1000_CRC_LENGTH
				  ? in.tx.frame[12] : 0;
	    s->tx_at[s->ntx++]  =(uint64_t)ts.tv_sec * 1000000u +
				  (uint64_t)ts.tv_nsec / 1000u;
	}
	fin = s->final_after && memcmp(in.tx.frame, "dwp", 3) == 0 &&
	      in.tx.frame[3] == 'R';
	if (fin)
	    s->final_after = false;
	fin_xseq = s->final_xseq;
	fin_src  = s->final_src;
	fin_diag = fin ? s->final_diag : NULL;
	fin_cir  = model_cir;
	stamp = (DW1000_CLOCK_ROUNDUP(s->real_clock ? clk : stub_stamp(s)) +
		 in.tx.antenna_delay) & STUB_CLOCK_MASK;
	if (memcmp(in.tx.frame, "dwp", 3) == 0 && in.tx.frame[3] == 'T') {
	    size_t len = paylen - (DW1000_DRIVER_PKTMAXLEN_TX -
				   DW1000_FRAME_MAXSIZE);

	    s->report_len = len < FRAME_MAX ? len : FRAME_MAX;
	    memcpy(s->report_frame, in.tx.frame, s->report_len);
	    if (s->nreports < REPORTS_MAX && len >= 12 + 25)
		s->report_presence[s->nreports] =
		    (uint16_t)(in.tx.frame[12 + 23] |
			       (in.tx.frame[12 + 24] << 8));
	    s->nreports++;
	}
	if (memcmp(in.tx.frame, "dwp", 3) == 0 && in.tx.frame[3] == 'P') {
	    const size_t len = paylen - (DW1000_DRIVER_PKTMAXLEN_TX -
					 DW1000_FRAME_MAXSIZE);

	    s->poll_stamp = stamp;
	    if (len > 12 + DW1000_CRC_LENGTH && (in.tx.frame[12] & 0x01))
		s->polls_uncounted++;
	    else
		s->polls_counted++;
	}
	if (memcmp(in.tx.frame, "dwp", 3) == 0 && in.tx.frame[3] == 'F')
	    s->final_stamp = stamp;
	gap = s->gap_foreign && memcmp(in.tx.frame, "dwp", 3) == 0 &&
	      in.tx.frame[3] == 'P';
	if (gap)
	    s->gap_foreign = false;
	hold = s->hold_tx_done;
	/* A held completion is never sent, so it cannot go first. */
	first = s->done_first && !hold && !gap;
	pthread_mutex_unlock(&s->lock);

	if (!gap && !first)
	    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);
	if (hold)
	    break;

	/* Completed and dropped on the floor: this medium carries nothing
	 * anywhere, and a responder with no peer is the whole subject. */
	memset(&out, 0, sizeof(out));
	out.drvid             = in.drvid;
	out.type              = DW1000_RSVC_TX_DONE;
	out.tx_done.timestamp = stamp;
	out.tx_done.seq       = in.tx.seq;
	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		  RSVC_HDR_FLG_INTERRUPT, &out,
		  offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
		  sizeof(out.tx_done.seq));
	stub_mark(s);
	if (first)
	    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

	/* The completion turned the receiver on (WAIT4RESP) and the node
	 * is still waiting for the request's answer: the foreign frame is
	 * on the chip before the send can return, so its pass takes it
	 * with the completion, ahead of any wait. */
	if (gap) {
	    uint8_t f[12];

	    peer_header(f, 'P', 0);
	    memcpy(f, "xyz", 3);
	    stub_deliver(s, peer, peerlen, f, sizeof(f));
	    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);
	}

	/* The stand-in initiator's FINAL, after the pause an initiator
	 * takes, on the receiver WAIT4RESP put up. */
	if (fin) {
	    uint8_t f[FRAME_MAX] = { 0 };

	    dw1000_sleep(1000);
	    /* Before the FINAL is delivered: the receiver reads the model's
	     * values as the frame arrives, after the POLL's were read. */
	    if (fin_diag != NULL)
		model_rx(fin_diag, 0, fin_cir);
	    peer_header(f, 'F', fin_xseq);
	    if (fin_src != 0) {
		f[7] = (uint8_t)(fin_src & 0xff);
		f[8] = (uint8_t)(fin_src >> 8);
	    }
	    stub_deliver(s, peer, peerlen, f, peer_len(s, 12));
	}

	/* The stand-in responder. Only probe frames for it get an answer,
	 * and each after a pause of the kind a real one takes, so that the
	 * node's receiver (put up by WAIT4RESP) is listening for it. */
	if (s->peer != PEER_OFF && memcmp(in.tx.frame, "dwp", 3) == 0) {
	    uint8_t type = in.tx.frame[3];
	    uint32_t seq = frame_xseq(in.tx.frame);

	    if (type == 'P') {
		uint8_t  f[FRAME_MAX] = { 0 };
		uint16_t src;

		pthread_mutex_lock(&s->lock);
		src = s->resp_src;
		pthread_mutex_unlock(&s->lock);
		dw1000_sleep(1000);
		peer_header(f, 'R', seq);
		if (src != 0) {
		    f[7] = (uint8_t)(src & 0xff);
		    f[8] = (uint8_t)(src >> 8);
		}
		stub_deliver(s, peer, peerlen, f, peer_len(s, 12));
		if (s->peer_ss && s->peer == PEER_ANSWERS) {
		    /* The initiator re-arms its receiver for REPORT: the
		     * RX_CONFIG that follows delivers it. */
		    pthread_mutex_lock(&s->lock);
		    s->report_pending = true;
		    s->pending_seq    = seq;
		    pthread_mutex_unlock(&s->lock);
		}
	    } else if (type == 'F' && s->peer == PEER_ANSWERS) {
		bool stray;

		pthread_mutex_lock(&s->lock);
		stray = s->report_stray;
		s->report_stray = false;
		pthread_mutex_unlock(&s->lock);
		dw1000_sleep(2000);
		if (stray) {
		    uint8_t f[12];

		    peer_header(f, 'T', seq);
		    f[5] = 0xff; f[6] = 0x00;	/* dst: nobody here */
		    stub_deliver(s, peer, peerlen, f, sizeof(f));
		} else {
		    peer_report(s, peer, peerlen, seq, !s->report_no_rf,
				!s->report_no_die);
		}
	    }
	}
	break;
    }

    case DW1000_RSVC_RX_CONFIG: {
	struct queued q;
	bool     deliver;
	bool     report;
	uint32_t report_seq;
	uint64_t stamp = 0;

	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

	pthread_mutex_lock(&s->lock);
	memcpy(&s->rx_peer, peer, peerlen);
	s->rx_peerlen     = peerlen;
	report            = s->report_pending;
	report_seq        = s->pending_seq;
	s->report_pending = false;
	pthread_mutex_unlock(&s->lock);
	if (report) {
	    dw1000_sleep(2000);
	    peer_report(s, peer, peerlen, report_seq, false, !s->report_no_die);
	    break;
	}

	bool     real;
	uint32_t back_us;

	pthread_mutex_lock(&s->lock);
	deliver = s->sent < s->queued && (!s->timed || s->sent == 0);
	if (deliver) {
	    q     = s->queue[s->sent++];
	    stamp = stub_stamp(s);
	}
	real    = s->real_clock;
	back_us = s->rx_back_us;
	pthread_mutex_unlock(&s->lock);

	if (!deliver)
	    break;

	/* Paced, for the reason STUB_DELIVER_GAP_US gives. This runs on
	 * the reader thread, which is allowed to sleep: what it may not
	 * do is call the driver. */
	dw1000_sleep(STUB_DELIVER_GAP_US);
	queued_send(s, peer, peerlen, &q, stamp, real, back_us);
	break;
    }

    default:
	fprintf(stderr, "stub: unknown UWB packet type 0x%02x\n", in.type);
	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, -1, 0, NULL, 0);
	break;
    }
}

static void *
stub_medium(void *args)
{
    struct stub *s = args;
    bool running = true;

    while (running) {
	uint8_t buf[sizeof(struct rsvc_inhdr) + RSVC_DATA_MAXLEN];
	struct sockaddr_un peer;
	socklen_t peerlen = sizeof(peer);
	struct rsvc_inhdr hdr;
	ssize_t  n;
	int      wait_ms;

	/* A request first, else a timed delivery once it is due. */
	while ((wait_ms = stub_timed(s)) >= 0) {
	    struct pollfd pfd = { .fd = s->fd, .events = POLLIN };

	    if (wait_ms > 0 && poll(&pfd, 1, wait_ms) != 0)
		break;
	}

	n = recvfrom(s->fd, buf, sizeof(buf), 0,
		     (struct sockaddr *)&peer, &peerlen);
	if (n < (ssize_t)sizeof(hdr))
	    break;

	memcpy(&hdr, buf, sizeof(hdr));

	switch (hdr.type) {
	case RSVC_UWB_IO:
	    stub_uwb_io(s, &peer, peerlen, hdr.id,
			buf + sizeof(hdr), (size_t)n - sizeof(hdr));
	    break;

	case RSVC_CLOSE:
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    running = false;
	    break;

	default:
	    /* Every request is answered, including one whose type this
	     * stub does not model: silence is a five-second stall. */
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    break;
	}
    }
    return NULL;
}

/*----------------------------------------------------------------------*/
/* The node                                                             */
/*----------------------------------------------------------------------*/

static dw1000_t dw;

/* The configuration dw was initialised with, for the steps that switch a
 * policy for their own runs (rx_keep_on): set by main(), restored by
 * each such step before it returns. */
static dw1000_config_t *cfgp;


/* When set by a step, every edge of the interrupt line is lost before
 * the latch, as an edge the host's GPIO missed is: the role sees an
 * event only by a pass of its own. Atomic, the step's thread setting
 * what the model's IRQ thread reads. */
static atomic_bool edges_lost;

/* On the model's IRQ thread, once per edge, in order, with no lock
 * held: it could call the driver, and here only says that something
 * happened, which is the probe OSAL's latch. The role waiting on it
 * takes the events itself, on its own thread. */
static void
line_cb(int line, void *args)
{
    (void)args;

    if (line != DW1000_IOLINE_IRQ)
	return;
    if (atomic_load(&edges_lost))
	return;

    dw1000_wake();
}

/* A stall of the host, on the role's own thread: armed by a step, it
 * holds the tx_done callback that follows @p skip earlier ones for
 * @p hold_us, as a host stalled between a frame's wake and its send
 * would. Counted in completions, so that it falls on one send whatever
 * the host is doing. */
static struct {
    bool     armed;
    unsigned skip;
    uint32_t hold_us;
    uint64_t began_us;  /* host_us() when the hold began */
    uint64_t ended_us;  /* host_us() when the hold ended */
} stall;

/* Returns at once: what is checked is that the thread can be had. */
static void
thread_nothing(void *arg)
{
    (void)arg;
}

/* When set, every tx_done callback asks the OSAL for its one thread: it
 * is refused while the stress worker holds it, which is how a step sees
 * the stress running beside a send. @p stress_seen counts the refusals. */
static bool     stress_watch;
static unsigned stress_seen;

/* The probe's tx_done (<dw1000/probe/callbacks.h>), then the two hooks
 * above: a test wrapper, registered in its place only because a step
 * needs a stall or the stress watch at a completion. */
static void
cb_tx_done(dw1000_t *d, uint32_t status)
{
    dw1000_probe_cb_tx_done(d, status);
    if (stress_watch) {
	dw1000_thread_t *t = dw1000_thread_start(thread_nothing, NULL, 0);

	if (t == NULL)
	    stress_seen++;
	else
	    dw1000_thread_join(t);
    }
    if (stall.armed) {
	if (stall.skip > 0) {
	    stall.skip--;
	} else {
	    stall.armed    = false;
	    stall.began_us = host_us();
	    usleep(stall.hold_us);
	    stall.ended_us = host_us();
	}
    }
}

/* For the re-arm run: the probe's rx_ok, which that run has re-arm,
 * then a count of what it heard. A test wrapper, registered in its
 * place for that run only. */
static unsigned rearm_heard;

static void
cb_rx_ok_rearm(dw1000_t *d, uint32_t status, size_t length, bool ranging)
{
    dw1000_probe_cb_rx_ok(d, status, length, ranging);
    rearm_heard++;
}

/* For the overrun run: the probe's rx_ok, then rx_hold's hold when it
 * is armed, and a count of the frames heard after its release. A test
 * wrapper, registered in its place for that run only. */
static void
cb_rx_ok_hold(dw1000_t *d, uint32_t status, size_t length, bool ranging)
{
    dw1000_probe_cb_rx_ok(d, status, length, ranging);

    pthread_mutex_lock(&rx_hold.lock);
    if (rx_hold.released)
	rx_hold.after++;
    if (rx_hold.armed) {
	rx_hold.armed   = false;
	rx_hold.holding = true;
	pthread_cond_broadcast(&rx_hold.cond);
	if (!rx_hold_wait(&rx_hold.released))
	    rx_hold.timed_out = true;
	rx_hold.holding = false;
    }
    pthread_mutex_unlock(&rx_hold.lock);
}

/*----------------------------------------------------------------------*/
/* Capturing what the role emitted                                      */
/*----------------------------------------------------------------------*/

#define LINES_MAX 16

static char     lines[LINES_MAX][DW1000_PROBE_RECORD_MAX];
static unsigned nlines;

/* A role's END line, its last, kept apart so that the steps count the
 * lines of the measurement; the reproducibility steps read it. */
static char     end_line[DW1000_PROBE_RECORD_MAX];
static unsigned end_lines;

static void
collect(const char *line)
{
    if (strncmp(line, "END ", 4) == 0) {
	snprintf(end_line, sizeof(end_line), "%s", line);
	end_lines++;
	return;
    }
    if (nlines < LINES_MAX)
	snprintf(lines[nlines], sizeof(lines[0]), "%s", line);
    nlines++;
}

/* The value of `key=` in a STATS line, or -1 if it is not there. The
 * search includes the leading space so that `drop_seq=` cannot match
 * inside another key. */
static long
field(const char *line, const char *key)
{
    char pattern[64];
    const char *at;

    snprintf(pattern, sizeof(pattern), " %s=", key);
    if ((at = strstr(line, pattern)) == NULL)
	return -1;
    return strtol(at + strlen(pattern), NULL, 10);
}

/* Every END line a role writes: _dw1000_probe_end_emit() taken by the
 * linker (-Wl,--wrap=_dw1000_probe_end_emit, tests/tests-probe.sh),
 * whatever the step and whatever it collects. On a responder's END the
 * five outcomes add up to polled=, and uncounted_answered= is within
 * both answered= and uncounted=; on an initiator's, uncounted_ok= and
 * uncounted_no_response= together are within uncounted=. Counted per
 * buffering, the node's at the time; main()'s last step reads it. */
static struct {
    unsigned resp[2];   /* responder ENDs checked, single, double    */
    unsigned init[2];   /* initiator ENDs checked                    */
    unsigned bad;       /* ENDs that broke the account               */
    char     why[DW1000_PROBE_RECORD_MAX + 64];
} end_watch;

static void
end_watch_bad(const char *what, const char *body)
{
    if (end_watch.bad++ == 0)
	snprintf(end_watch.why, sizeof(end_watch.why), "%s: END %s", what,
		 body);
}

static void
end_watch_check(const char *body)
{
    char b[DW1000_PROBE_RECORD_MAX + 1];
    const unsigned dbl = cfgp != NULL && cfgp->dblbuff ? 1 : 0;

    snprintf(b, sizeof(b), " %s", body);
    if (strncmp(body, "polled=", 7) == 0) {
	static const char *const out[] = {
	    "answered", "report_failed", "reply_late", "response_failed",
	    "no_final",
	};
	const long polled = field(b, "polled");
	const long unc    = field(b, "uncounted");
	const long ua     = field(b, "uncounted_answered");
	long sum = 0;

	end_watch.resp[dbl]++;
	for (size_t i = 0; i < sizeof(out) / sizeof(out[0]); i++) {
	    const long v = field(b, out[i]);

	    if (v < 0) {
		end_watch_bad(out[i], body);
		return;
	    }
	    sum += v;
	}
	if (polled < 0 || unc < 0 || ua < 0)
	    end_watch_bad("a key missing", body);
	else if (sum != polled)
	    end_watch_bad("the outcomes do not add up to polled", body);
	else if (ua > field(b, "answered") || ua > unc)
	    end_watch_bad("uncounted_answered past answered or uncounted",
			  body);
    } else if (strstr(b, " settle_exchanges=") != NULL) {
	const long unc = field(b, "uncounted");
	const long ok  = field(b, "uncounted_ok");
	const long nr  = field(b, "uncounted_no_response");
	const long se  = field(b, "settle_exchanges");

	end_watch.init[dbl]++;
	if (unc < 0 || ok < 0 || nr < 0)
	    end_watch_bad("a key missing", body);
	else if (ok + nr > unc)
	    end_watch_bad("uncounted_ok and uncounted_no_response past"
			  " uncounted", body);
	else if (se > unc)
	    end_watch_bad("settle_exchanges past uncounted", body);
    }
}

struct dw1000_probe_origin;
void __real__dw1000_probe_end_emit(void (*emit_line)(const char *line),
				   const struct dw1000_probe_origin *origin,
				   const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));
void __wrap__dw1000_probe_end_emit(void (*emit_line)(const char *line),
				   const struct dw1000_probe_origin *origin,
				   const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

void
__wrap__dw1000_probe_end_emit(void (*emit_line)(const char *line),
			      const struct dw1000_probe_origin *origin,
			      const char *fmt, ...)
{
    char    body[DW1000_PROBE_RECORD_MAX];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    end_watch_check(body);
    __real__dw1000_probe_end_emit(emit_line, origin, "%s", body);
}

/* The watch's verdict: at least one END of each end under each
 * buffering, and none that broke the account. */
static const char *
end_watch_verdict(void)
{
    if (end_watch.bad != 0)
	return REASON("%u END lines, the first %s", end_watch.bad,
		      end_watch.why);
    if (end_watch.resp[0] == 0 || end_watch.resp[1] == 0 ||
	end_watch.init[0] == 0 || end_watch.init[1] == 0)
	return REASON("ENDs checked: responder %u single, %u double;"
		      " initiator %u single, %u double; want each",
		      end_watch.resp[0], end_watch.resp[1],
		      end_watch.init[0], end_watch.init[1]);
    return NULL;
}

/* The lines a role writes straight to dw1000_emit(): its SETUP and
 * PARAMS lines and, in CIR mode, the CIR lines. Taken from the probe
 * OSAL by the linker (-Wl,--wrap=dw1000_emit, which every build of this
 * file gets, tests/tests-probe.sh): the last SETUP kept, the PARAMS
 * lines joined until a step clears them, the
 * CIR lines taken, every other line passed on. Each CIR line notes how
 * many sends the medium had been asked for when it was written, which
 * places it between two exchanges or inside one. */
void __real_dw1000_emit(const char *line);
void __wrap_dw1000_emit(const char *line);

static char setup_line[DW1000_PROBE_RECORD_MAX];
static char params_line[REPRO_PARAMS_MAX];

#if DW1000_WITH_ACCUMULATOR
#define CIR_LINES_MAX 8

static char         cir_lines[CIR_LINES_MAX][DW1000_PROBE_CIR_MAX];
static unsigned     cir_ntx[CIR_LINES_MAX];
static unsigned     cir_nlines;
static char         cir_setup[DW1000_PROBE_RECORD_MAX];
static struct stub *cir_stub;
#endif

/* The console: dw1000_console() taken by the linker (-Wl,--wrap=
 * dw1000_console, tests/tests-probe.sh), what it was handed kept while
 * console_watch is set, each line, its trailer and a newline, and every
 * line passed on. With emit_cir, the CIR lines go on to the console too
 * rather than stopping at __wrap_dw1000_emit(). */
#define CONSOLE_MAX (128 * 1024)
static bool   console_watch;
static bool   emit_cir;
static char   console_text[CONSOLE_MAX];
static size_t console_n;

void __real_dw1000_console(const char *line, const char *trailer);
void __wrap_dw1000_console(const char *line, const char *trailer);

void
__wrap_dw1000_console(const char *line, const char *trailer)
{
    if (console_watch) {
	const size_t a = strlen(line), b = strlen(trailer);

	if (console_n + a + b + 1 < sizeof(console_text)) {
	    memcpy(console_text + console_n, line, a);
	    memcpy(console_text + console_n + a, trailer, b);
	    console_text[console_n + a + b] = '\n';
	    console_n += a + b + 1;
	}
    }
    __real_dw1000_console(line, trailer);
}

void
__wrap_dw1000_emit(const char *line)
{
    if (strncmp(line, "SETUP ", 6) == 0)
	snprintf(setup_line, sizeof(setup_line), "%s", line);
    if (strncmp(line, "PARAMS ", 7) == 0)
	repro_params_append(params_line, sizeof(params_line), line);
#if DW1000_WITH_ACCUMULATOR
    if (strncmp(line, "SETUP ", 6) == 0)
	snprintf(cir_setup, sizeof(cir_setup), "%s", line);
    if (strncmp(line, "CIR ", 4) != 0 || emit_cir) {
	__real_dw1000_emit(line);
	if (strncmp(line, "CIR ", 4) != 0)
	    return;
    }
    if (cir_nlines < CIR_LINES_MAX) {
	snprintf(cir_lines[cir_nlines], sizeof(cir_lines[0]), "%s", line);
	if (cir_stub != NULL) {
	    pthread_mutex_lock(&cir_stub->lock);
	    cir_ntx[cir_nlines] = cir_stub->ntx;
	    pthread_mutex_unlock(&cir_stub->lock);
	}
    }
    cir_nlines++;
#else
    __real_dw1000_emit(line);
#endif
}

#if defined(DW1000_PROBE_TEST_SPI_LOG)
/* The host's SPI writes, in order, for the step that checks the
 * responder's receiver window before REPORT. Taken from the port by
 * the linker (-Wl,--wrap=_dw1000_spi_send, which only the plain build of
 * this file gets, tests/tests-probe.sh); every write is passed on. The
 * first four octets of each are kept: the register's low word, which is
 * all of SYS_CTRL's control byte.
 *
 * The role's sleeps go in the same log, in their place among the
 * writes (-Wl,--wrap=_dw1000_probe_events_sleep): the instant each was
 * to end, which the role computes and no load moves, and the instant it
 * did, which any load delays. */
void __real__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __real__dw1000_probe_events_sleep(dw1000_t *dw, dw1000_time_t until);
void __wrap__dw1000_probe_events_sleep(dw1000_t *dw, dw1000_time_t until);

#define SPI_LOG_MAX   4096
#define SPI_LOG_SLEEP 0xFFu     /* reg of a sleep: no register is      */

static struct {
    uint8_t  reg;
    uint32_t low;               /* data[0..3], little-endian            */
    uint64_t at;                /* dw1000_now(), us, when it was made;
				   a sleep's, when it ended             */
    uint64_t until;             /* a sleep's end as the role set it     */
} spi_log[SPI_LOG_MAX];
static unsigned        spi_nlog;
static bool            spi_logging;
static pthread_mutex_t spi_log_lock = PTHREAD_MUTEX_INITIALIZER;

void
__wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    pthread_mutex_lock(&spi_log_lock);
    if (spi_logging && spi_nlog < SPI_LOG_MAX) {
	uint32_t low = 0;

	for (size_t i = 0; i < datalen && i < 4; i++)
	    low |= (uint32_t)data[i] << (8 * i);
	spi_log[spi_nlog].reg = hdr[0] & 0x3F;
	spi_log[spi_nlog].low = low;
	spi_log[spi_nlog].at  = dw1000_now();
	spi_nlog++;
    }
    pthread_mutex_unlock(&spi_log_lock);
    __real__dw1000_spi_send(spi, hdr, hdrlen, data, datalen);
}

/* Called on the role's thread before (@p after false) and after each
 * of its sleeps, @p n its ordinal since sleep_n was zeroed: for a step
 * that lands a frame between two of the role's driver calls. */
static void   (*sleep_hook)(unsigned n, bool after);
static unsigned sleep_n;

void
__wrap__dw1000_probe_events_sleep(dw1000_t *dw, dw1000_time_t until)
{
    const unsigned n = ++sleep_n;

    if (sleep_hook != NULL)
	sleep_hook(n, false);
    __real__dw1000_probe_events_sleep(dw, until);
    if (sleep_hook != NULL)
	sleep_hook(n, true);
    pthread_mutex_lock(&spi_log_lock);
    if (spi_logging && spi_nlog < SPI_LOG_MAX) {
	spi_log[spi_nlog].reg   = SPI_LOG_SLEEP;
	spi_log[spi_nlog].low   = 0;
	spi_log[spi_nlog].at    = dw1000_now();
	spi_log[spi_nlog].until = until;
	spi_nlog++;
    }
    pthread_mutex_unlock(&spi_log_lock);
}
#endif

/*----------------------------------------------------------------------*/
/* Frames to be rejected                                                */
/*----------------------------------------------------------------------*/

#define OWN_ADDR   0xc939
#define PEER_ADDR  0x000b

/* The parameters of one run: the defaults, with the budgets for the first
 * POLL and for each one after it cut to 0.4 s and 0.7 s against 60 s and
 * 10 s in the field, 0.7 s the least that still takes the default gap
 * with 3 POLLs lost (dw1000_probe_twr_params_valid()). The gate proves a run that nobody answers ends, and
 * cannot wait out the field budgets to do it. Both responder steps of
 * the exchange test spend their whole budget by construction (nothing
 * ever answers), about a second and a half; the solo steps run on their
 * own clocks. The pointer is to one object, valid until the next call. */
static const struct dw1000_probe_twr_params *
twr_params(long count, bool ss, long warmup)
{
    static struct dw1000_probe_twr_params p;

    p = (struct dw1000_probe_twr_params)DW1000_PROBE_TWR_PARAMS_DEFAULT;
    p.count                 = count;
    p.ss                    = ss;
    p.warmup                = warmup;
    p.own_addr              = OWN_ADDR;
    p.peer_addr             = PEER_ADDR;
    p.first_poll_timeout_us = 400000U;
    p.poll_timeout_us       = 700000U;
    return &p;
}

/* The probe's 12-byte header, built here rather than shared with
 * exchange.c on purpose: a test that built its frames with the code
 * under test would agree with it however wrong both were.
 *
 * @p len is the frame as the probe counts it, without the FCS; the two
 * bytes appended here are what the chip appends and what the length
 * reported to rx_ok includes.
 *
 * Under the stub's lock, and not because the queue is refilled while a
 * role runs: it is not. The receiver is still armed from the step
 * before, so the stub thread is still taking RX_CONFIG requests and
 * still reading `queued` to decide it has nothing to deliver. Without
 * the lock that read races this write, which is what ThreadSanitizer
 * said the first time it was asked. */
static void
enqueue(struct stub *s, const char *mark, char type, uint32_t seq,
	uint16_t dst, uint16_t src, size_t len)
{
    struct queued *q;
    uint16_t fcs;

    pthread_mutex_lock(&s->lock);

    if (s->queued >= QUEUE_MAX || len + DW1000_CRC_LENGTH > FRAME_MAX) {
	pthread_mutex_unlock(&s->lock);
	return;
    }

    q = &s->queue[s->queued++];
    memset(q, 0, sizeof(*q));
    memcpy(q->data, mark, 3);
    q->data[3] = (uint8_t)type;
    q->data[4] = (uint8_t)seq;
    put_u16le(&q->data[5], dst);
    put_u16le(&q->data[7], src);
    q->data[9]  = (uint8_t)(seq >>  8);
    q->data[10] = (uint8_t)(seq >> 16);
    q->data[11] = (uint8_t)(seq >> 24);

    fcs = crc16_ccitt(q->data, len);
    put_u16le(&q->data[len], fcs);
    q->len = len + DW1000_CRC_LENGTH;

    pthread_mutex_unlock(&s->lock);
}

/* Spoil the FCS of the frame queued last, so that the model reports it
 * as a receive error rather than delivering it. */
static void
corrupt_last(struct stub *s)
{
    pthread_mutex_lock(&s->lock);
    if (s->queued > 0) {
	struct queued *q = &s->queue[s->queued - 1];

	q->data[q->len - 1] ^= 0xff;
    }
    pthread_mutex_unlock(&s->lock);
}

/*----------------------------------------------------------------------*/
/* Steps                                                                */
/*----------------------------------------------------------------------*/

/* A responder nobody polls ends, and says so in its STATS line. */
static const char *
step_silence(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer   = PEER_OFF;
    pthread_mutex_unlock(&s->lock);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, twr_params(3, false, 0),
				  "T1", collect);

    if (r.polled != 0 || r.answered != 0)
	return REASON("polled=%u answered=%u, wanted 0 and 0",
		      (unsigned)r.polled, (unsigned)r.answered);
    /* The responder records nothing: its one line is STATS. */
    if (nlines != 1 || strncmp(lines[0], "STATS ", 6) != 0)
	return REASON("%u lines, wanted a STATS line alone", nlines);
    if (strstr(lines[0], " role=twr end=resp ") == NULL)
	return REASON("not the responder's: %s", lines[0]);
    if (field(lines[0], "rx_frames") != 0)
	return REASON("rx_frames=%ld with nothing sent: %s",
		      field(lines[0], "rx_frames"), lines[0]);
    if (field(lines[0], "of") != 0 || field(lines[0], "ok") != 0)
	return REASON("STATS counts wrong: %s", lines[0]);
    /* The cross-exchange offset is the initiator's: the responder holds
     * one end's stamps only. */
    if (strstr(lines[0], " init_poll_ivl_ppm=- ") == NULL ||
	field(lines[0], "init_poll_pairs") != 0)
	return REASON("STATS, the responder's offset keys: %s", lines[0]);

    return NULL;
}

/* ... and one that hears only frames it cannot use says which kind. */
static const char *
step_account(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;
    static const struct {
	const char *key;
	long        want;
    } expect[] = {
	{ "rx_frames",      4 },
	{ "drop_foreign",   1 },
	{ "drop_short",     1 },
	{ "drop_type",      1 },
	{ "drop_dst",       1 },
	{ "drop_overrun",   0 },
	{ "rx_rejected",    1 },
	{ "rej_sfdto",      0 },
	{ "rej_phe",        0 },
	{ "rej_rfsl",       0 },
	{ "rej_fce",        1 },
	{ "rej_lde",        0 },
	{ "rej_filtered",   0 },
	{ "rej_cut",        0 },
	{ "of",             0 },
    };
    unsigned i;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);

    /* One per reason the classifier gives, in its own order. The first
     * carries somebody else's mark, the second ours but is eight bytes
     * where a header is twelve, the third is a RESPONSE where a POLL is
     * awaited, the fourth a POLL for another node. The fifth fails its
     * CRC: the chip rejects it, so it is no frame delivered, and the
     * account counts it apart, as rx_rejected. */
    enqueue(s, "xyz", 'P', 0, OWN_ADDR,  PEER_ADDR, 12);
    enqueue(s, "dwp", 'P', 0, OWN_ADDR,  PEER_ADDR,  8);
    enqueue(s, "dwp", 'R', 0, OWN_ADDR,  PEER_ADDR, 12);
    enqueue(s, "dwp", 'P', 0, 0x0042,    PEER_ADDR, 12);
    enqueue(s, "dwp", 'P', 0, OWN_ADDR,  PEER_ADDR, 12);
    corrupt_last(s);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, twr_params(1, false, 0),
				  "T1", collect);

    if (r.polled != 0)
	return REASON("polled=%u, wanted 0", (unsigned)r.polled);
    if (nlines != 1 || strncmp(lines[0], "STATS ", 6) != 0)
	return REASON("%u lines, wanted a STATS line alone", nlines);

    for (i = 0; i < sizeof(expect) / sizeof(expect[0]); i++) {
	long got = field(lines[0], expect[i].key);

	if (got != expect[i].want)
	    return REASON("%s=%ld, wanted %ld: %s",
			  expect[i].key, got, expect[i].want, lines[0]);
    }

    return NULL;
}

/* A rejection is counted under the first reason its status word gives,
 * in the order the frame meets them: no SFD, the header, the
 * Reed-Solomon sync, the CRC, the leading edge, the filter; a word with
 * none of these is the frame whose timestamp was cut (RXFCG with
 * LDEDONE clear). */
static const char *
step_reject_reason(void)
{
    static const struct {
	uint32_t              status;
	dw1000_probe_reject_t want;
    } cases[] = {
	{ DW1000_FLG_SYS_STATUS_RXSFDTO, DW1000_PROBE_REJECT_SFDTO    },
	{ DW1000_FLG_SYS_STATUS_RXPHE,   DW1000_PROBE_REJECT_PHE      },
	{ DW1000_FLG_SYS_STATUS_RXRFSL,  DW1000_PROBE_REJECT_RFSL     },
	{ DW1000_FLG_SYS_STATUS_RXFCE,   DW1000_PROBE_REJECT_FCE      },
	{ DW1000_FLG_SYS_STATUS_LDEERR,  DW1000_PROBE_REJECT_LDE      },
	{ DW1000_FLG_SYS_STATUS_AFFREJ,  DW1000_PROBE_REJECT_FILTERED },
	{ DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_RXPRD,
	  DW1000_PROBE_REJECT_CUT },
	{ DW1000_FLG_SYS_STATUS_RXPHE | DW1000_FLG_SYS_STATUS_RXFCE,
	  DW1000_PROBE_REJECT_PHE },
	{ DW1000_FLG_SYS_STATUS_RXFCE | DW1000_FLG_SYS_STATUS_LDEERR,
	  DW1000_PROBE_REJECT_FCE },
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
	dw1000_probe_reject_t got = dw1000_probe_reject_reason(cases[i].status);

	if (got != cases[i].want)
	    return REASON("status 0x%08" PRIx32 ": %s, wanted %s",
			  cases[i].status, dw1000_probe_reject_name(got),
			  dw1000_probe_reject_name(cases[i].want));
    }
    return NULL;
}

/* The driver's length counts the CRC: a header of eleven bytes arrives as
 * thirteen and is still short of the twelve a header is. */
static const char *
step_short_header(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer   = PEER_OFF;
    pthread_mutex_unlock(&s->lock);

    enqueue(s, "dwp", 'P', 0, OWN_ADDR, PEER_ADDR, 11);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, twr_params(1, false, 0),
				  "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);

    if (nlines != 1 || strncmp(lines[0], "STATS ", 6) != 0)
	return REASON("%u lines, wanted a STATS line alone", nlines);
    if (r.polled != 0 || field(lines[0], "drop_short") != 1)
	return REASON("polled=%u, wanted 0 and drop_short=1: %s",
		      (unsigned)r.polled, lines[0]);
    return NULL;
}

/* Single buffered, a frame that is not ours leaves the receiver off: the
 * application's rx_ok captures it and re-arms nothing. A responder that
 * relied on the callback would hear the foreign frame and then nothing,
 * the POLL behind it never delivered. */
static const char *
step_resp_after_foreign(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer   = PEER_OFF;
    pthread_mutex_unlock(&s->lock);

    enqueue(s, "xyz", 'P', 0, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'P', 0, OWN_ADDR, PEER_ADDR, 12);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, twr_params(1, true, 0),
				  "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);

    if (nlines != 2 || strncmp(lines[0], "TWRR ", 5) != 0 ||
	strncmp(lines[1], "STATS ", 6) != 0)
	return REASON("%u lines, wanted a TWRR line and a STATS", nlines);
    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1: %s",
		      (unsigned)r.polled, (unsigned)r.answered, lines[1]);
    if (field(lines[1], "rx_frames") != 2 ||
	field(lines[1], "drop_foreign") != 1)
	return REASON("wanted rx_frames=2 drop_foreign=1: %s", lines[1]);

    return NULL;
}

/* The exchange number is 32 bits on the wire, both ways: a POLL carrying
 * 0x01020304 gets a RESPONSE and a REPORT carrying all of it back, and a
 * FINAL whose low byte is the exchange's but whose bits 8 to 31 are not
 * is another exchange's, dropped as drop_seq; the FINAL that carries
 * the whole number, delivered on the re-arm that follows, is taken. */
static const char *
step_resp_xseq_wide(struct stub *s)
{
    const uint32_t xseq  = 0x01020304u;
    const uint32_t other = 0x00000004u;   /* the same low byte */
    struct dw1000_probe_twr_resp_result r;
    unsigned i, ntx, nresp = 0, nrep = 0;
    uint8_t  hdr[TX_AT_MAX][12];

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer        = PEER_OFF;
    s->ntx         = 0;
    s->final_after = true;
    s->final_xseq  = other;
    pthread_mutex_unlock(&s->lock);

    enqueue(s, "dwp", 'P', xseq, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'F', xseq, OWN_ADDR, PEER_ADDR, 12);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, twr_params(1, false, 0),
				  "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->final_after = false;
    ntx = s->ntx < TX_AT_MAX ? s->ntx : TX_AT_MAX;
    memcpy(hdr, s->tx_hdr, sizeof(hdr));
    pthread_mutex_unlock(&s->lock);

    if (nlines != 2 || strncmp(lines[0], "TWRR ", 5) != 0 ||
	strncmp(lines[1], "STATS ", 6) != 0)
	return REASON("%u lines, wanted a TWRR line and a STATS", nlines);
    if (field(lines[1], "drop_seq") != 1)
	return REASON("wanted drop_seq=1, the FINAL of exchange 0x%08"
		      PRIx32 " dropped: %s", other, lines[1]);
    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1: %s",
		      (unsigned)r.polled, (unsigned)r.answered, lines[1]);
    for (i = 0; i < ntx; i++) {
	const uint8_t *h = hdr[i];

	if (memcmp(h, "dwp", 3) != 0)
	    continue;
	if (h[3] == 'R')
	    nresp++;
	else if (h[3] == 'T')
	    nrep++;
	else
	    continue;
	if (frame_xseq(h) != xseq)
	    return REASON("the '%c' sent carries exchange 0x%08" PRIx32
			  ", want 0x%08" PRIx32, h[3], frame_xseq(h), xseq);
    }
    if (nresp != 1 || nrep != 1)
	return REASON("%u RESPONSE and %u REPORT sent, wanted 1 and 1",
		      nresp, nrep);
    return NULL;
}

/* A frame the chip rejects in the wait for a POLL (its PHY header does
 * not decode, RXPHE) leaves the responder listening: the POLL after it
 * is heard and answered, and the rejection counted in STATS. */
static const char *
step_resp_after_rejected(struct stub *s)
{
    static const struct dw1000_emulation_rx_plan phy = { .phy_fail = true };
    struct dw1000_probe_twr_resp_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer        = PEER_OFF;
    s->final_after = true;
    s->final_xseq  = 6;
    pthread_mutex_unlock(&s->lock);

    enqueue(s, "dwp", 'P', 5, OWN_ADDR, PEER_ADDR, 12);  /* RXPHE */
    enqueue(s, "dwp", 'P', 6, OWN_ADDR, PEER_ADDR, 12);
    dw1000_emulation_rx_next(g_emulation, &phy);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, twr_params(1, false, 0),
				  "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->final_after = false;
    pthread_mutex_unlock(&s->lock);

    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1: the receiver"
		      " stayed down after the rejected frame: %s",
		      (unsigned)r.polled, (unsigned)r.answered,
		      nlines > 0 ? lines[nlines - 1] : "(no line)");
    if (field(lines[nlines - 1], "rx_rejected") != 1)
	return REASON("wanted rx_rejected=1: %s", lines[nlines - 1]);
    return NULL;
}

/* A frame the chip rejects in the wait for a FINAL, on the receiver
 * WAIT4RESP put up, leaves the responder listening: the FINAL on the
 * re-arm is heard, and so is the next POLL. */
static const char *
step_resp_after_rejected_final(struct stub *s)
{
    static const struct dw1000_emulation_rx_plan good = { 0 };
    static const struct dw1000_emulation_rx_plan phy  = { .phy_fail = true };
    struct dw1000_probe_twr_resp_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer        = PEER_OFF;
    s->final_after = true;
    s->final_xseq  = 6;
    pthread_mutex_unlock(&s->lock);

    enqueue(s, "dwp", 'P', 6, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'F', 6, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'P', 7, OWN_ADDR, PEER_ADDR, 12);
    dw1000_emulation_rx_next(g_emulation, &good);   /* the POLL         */
    dw1000_emulation_rx_next(g_emulation, &phy);    /* WAIT4RESP's frame */

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, twr_params(2, false, 0),
				  "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->final_after = false;
    pthread_mutex_unlock(&s->lock);

    if (r.polled != 2 || r.answered < 1)
	return REASON("polled=%u answered=%u, wanted 2 and 1 at least: the"
		      " receiver stayed down after the rejected frame: %s",
		      (unsigned)r.polled, (unsigned)r.answered,
		      nlines > 0 ? lines[nlines - 1] : "(no line)");
    if (field(lines[nlines - 1], "rx_rejected") != 1)
	return REASON("wanted rx_rejected=1: %s", lines[nlines - 1]);
    return NULL;
}

/* POLLs lost in a row, @p lost of them, at the longest gap the rule
 * takes for a 1.2 s POLL wait: the responder keeps its run and hears the
 * next one. The next POLL is delivered (lost + 1) gaps after the REPORT
 * of the exchange before, the least an initiator can take, each attempt
 * counted as nothing: a responder whose wait the rule sized for no loss
 * has given up by then. */
static const char *
step_resp_lost_polls(struct stub *s, unsigned lost)
{
    struct dw1000_probe_twr_params p = *twr_params(2, true, 0);
    struct dw1000_probe_twr_resp_result r;
    uint32_t gap;
    bool     was_timed;

    p.poll_timeout_us = 1200000U;
    gap = dw1000_probe_twr_gap_max_us(&p);
    if (gap == 0)
	return "no gap fits a 1.2 s POLL wait";

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer         = PEER_OFF;
    was_timed       = s->timed;
    s->timed        = true;
    s->timed_gap_us = (uint64_t)(lost + 1) * gap;
    pthread_mutex_unlock(&s->lock);

    enqueue(s, "dwp", 'P', 1, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'P', 2 + lost, OWN_ADDR, PEER_ADDR, 12);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->timed        = was_timed;
    s->timed_gap_us = 0;
    pthread_mutex_unlock(&s->lock);

    if (r.polled != 2 || r.answered != 2)
	return REASON("%u POLLs lost at a %" PRIu32 " us gap: polled=%u"
		      " answered=%u, wanted 2 and 2: the run ended before the"
		      " next POLL", lost, gap, (unsigned)r.polled,
		      (unsigned)r.answered);
    return NULL;
}

/* The gap rule at its bound: the longest gap valid and 1 us more
 * refused, at several POLL waits; and the bound moving 1 us for 4 us of
 * wait, room for DW1000_PROBE_TWR_POLLS_LOST_MAX lost POLLs, 3, and
 * the gap and attempt after them. */
static const char *
step_gap_rule(void)
{
    static const uint32_t waits[] = { 1200001U, 2000001U, 10000001U };

    for (size_t i = 0; i < sizeof(waits) / sizeof(waits[0]); i++) {
	struct dw1000_probe_twr_params p = *twr_params(1, false, 0);
	uint32_t max, more;

	p.poll_timeout_us = waits[i];
	max = dw1000_probe_twr_gap_max_us(&p);
	p.gap_us = max;
	if (max == 0 || !dw1000_probe_twr_params_valid(&p))
	    return REASON("wait %" PRIu32 " us: gap %" PRIu32 " us, its bound,"
			  " refused", waits[i], max);
	p.gap_us = max + 1;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("wait %" PRIu32 " us: gap %" PRIu32 " us, 1 us past"
			  " its bound, taken", waits[i], max + 1);
	p.gap_us          = 1;
	p.poll_timeout_us = waits[i] + 4u;
	more = dw1000_probe_twr_gap_max_us(&p);
	if (more != max + 1)
	    return REASON("wait %" PRIu32 " us: the bound moved from %" PRIu32
			  " to %" PRIu32 " us for 4 us more wait, wanted 1",
			  waits[i], max, more);
    }
    return NULL;
}

/* A FINAL for this responder's exchange, with the right exchange number
 * and the right destination, but sent by a node that is not the POLL's
 * source, is another initiator's: dropped as drop_src, and the FINAL of
 * the POLL's own source, delivered on the re-arm that follows, is taken. */
static const char *
step_resp_foreign_src(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer        = PEER_OFF;
    s->final_after = true;
    s->final_xseq  = 7;
    s->final_src   = 0x0c;
    pthread_mutex_unlock(&s->lock);

    enqueue(s, "dwp", 'P', 7, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'F', 7, OWN_ADDR, PEER_ADDR, 12);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, twr_params(1, false, 0),
				  "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->final_after = false;
    s->final_src   = 0;
    pthread_mutex_unlock(&s->lock);

    if (nlines != 2 || strncmp(lines[0], "TWRR ", 5) != 0 ||
	strncmp(lines[1], "STATS ", 6) != 0)
	return REASON("%u lines, wanted a TWRR line and a STATS", nlines);
    if (field(lines[1], "drop_src") != 1)
	return REASON("wanted drop_src=1, the FINAL of another source"
		      " dropped: %s", lines[1]);
    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1: %s",
		      (unsigned)r.polled, (unsigned)r.answered, lines[1]);
    return NULL;
}

/*----------------------------------------------------------------------*/
/* The initiator, which records                                         */
/*----------------------------------------------------------------------*/

/* Set the stand-in responder up and clear what a previous step left. */
static void
peer_set(struct stub *s, int peer, bool ss)
{
    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer           = peer;
    s->peer_ss        = ss;
    s->report_no_die  = false;
    s->report_no_pmsc = false;
    s->report_no_rf   = false;
    s->report_far_sr  = false;
    s->report_stray   = false;
    s->report_echo    = false;
    s->report_pending = false;
    s->gap_foreign    = false;
    s->peer_pad       = 0;
    s->report_reply    = DW1000_PROBE_REPLY_IMMEDIATE;
    s->report_reply_us = 0;
    pthread_mutex_unlock(&s->lock);
}

/* `key=value` as printed, or NULL. */
static const char *
has(const char *line, const char *kv)
{
    char pattern[96];

    snprintf(pattern, sizeof(pattern), " %s ", kv);
    return strstr(line, pattern);
}

/* A POLL whose octet after the header is @p flags: 13 octets and the
 * CRC, as the initiator sends an uncounted one. */
static void
enqueue_poll_flags(struct stub *s, uint32_t xseq, uint8_t flags)
{
    struct queued *q;

    enqueue(s, "dwp", 'P', xseq, OWN_ADDR, PEER_ADDR, 13);
    pthread_mutex_lock(&s->lock);
    q = &s->queue[s->queued - 1];
    q->data[12] = flags;
    put_u16le(&q->data[13], crc16_ccitt(q->data, 13));
    pthread_mutex_unlock(&s->lock);
}

/* The responder's TWRR line, one per POLL it heard. The POLL is given
 * the diagnostics init_diag and, when there is a FINAL, the FINAL
 * final_diag, so the FINAL's eight values on the line are the second
 * set. */
static const char *const diag_name[8] = {
    "rxpacc", "rxpacc_nosat", "fp_index", "fp_ampl1",
    "fp_ampl2", "fp_ampl3", "std_noise", "cir_pwr",
};

/* The flags octet of the POLL resp_twrr_run_p() queues, -1 for a POLL
 * of the header alone. */
static int resp_poll_flags = -1;

/* Run the responder with @p params against a POLL (and a FINAL when
 * @p with_final), leaving what it emitted in lines[]. */
static struct dw1000_probe_twr_resp_result
resp_twrr_run_p(struct stub *s, const struct dw1000_probe_twr_params *params,
		bool with_final, uint32_t xseq)
{
    struct dw1000_probe_twr_resp_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer        = PEER_OFF;
    /* The FINAL goes out as the RESPONSE does, the hook step_resp_xseq_wide
     * uses, carrying this exchange's number. */
    s->final_after = with_final;
    s->final_xseq  = xseq;
    s->final_diag  = with_final ? &final_diag : NULL;
    pthread_mutex_unlock(&s->lock);

    model_rx(&init_diag, 0, NULL);
    if (resp_poll_flags < 0)
	enqueue(s, "dwp", 'P', xseq, OWN_ADDR, PEER_ADDR, 12);
    else
	enqueue_poll_flags(s, xseq, (uint8_t)resp_poll_flags);

    nlines = 0;
    end_line[0] = '\0';
    r = dw1000_probe_twr_resp_run(&dw, params, "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->final_after = false;
    s->final_diag  = NULL;
    pthread_mutex_unlock(&s->lock);
    dw1000_emulation_rx_default(g_emulation, NULL);
    return r;
}

/* The same, with the default parameters, single-sided or not. */
static struct dw1000_probe_twr_resp_result
resp_twrr_run(struct stub *s, bool ss, bool with_final, uint32_t xseq)
{
    return resp_twrr_run_p(s, twr_params(1, ss, 0), with_final, xseq);
}

/* What the three TWRR steps share: the line, then STATS, the exchange
 * number, `heard`, `sent` and the origin. NULL when it holds. */
static const char *
twrr_shape(const char *line, uint32_t xseq, const char *heard,
	   const char *sent)
{
    char want[40];

    if (nlines != 2 || strncmp(lines[0], "TWRR ", 5) != 0 ||
	strncmp(lines[1], "STATS ", 6) != 0)
	return REASON("%u lines, wanted a TWRR line and a STATS", nlines);
    if (field(line, "xseq") != (long)xseq)
	return REASON("xseq: %s", line);
    snprintf(want, sizeof(want), "heard=%s", heard);
    if (!has(line, want))
	return REASON("wanted %s: %s", want, line);
    snprintf(want, sizeof(want), "sent=%s", sent);
    if (!has(line, want))
	return REASON("wanted %s: %s", want, line);
    if (strstr(line, " node=T1 role=twr end=resp run=-") == NULL)
	return REASON("origin: %s", line);
    return NULL;
}

/* A POLL that says its exchange is uncounted is served all the same,
 * RESPONSE and REPORT, but writes no TWRR line, and END counts it in
 * uncounted=; one with the flags octet clear, or only a reserved bit
 * set, is a counted one, its TWRR line written. */
static const char *
step_resp_uncounted(struct stub *s)
{
    static const struct { int flags; bool counted; } c[] = {
	{ 0x01, false }, { 0x00, true }, { 0x02, true }, { 0xfe, true },
	{ 0xff, false },
    };
    struct dw1000_probe_twr_resp_result r;
    const char *why;

    for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
	resp_poll_flags = c[i].flags;
	r = resp_twrr_run(s, false, true, 9);
	resp_poll_flags = -1;
	if (r.polled != 1 || r.answered != 1)
	    return REASON("flags 0x%02x: polled=%u answered=%u, the exchange"
			  " not served", c[i].flags, (unsigned)r.polled,
			  (unsigned)r.answered);
	if (c[i].counted) {
	    if (r.uncounted != 0 || !has(end_line, "uncounted=0"))
		return REASON("flags 0x%02x: counted uncounted: %s",
			      c[i].flags, end_line);
	    if ((why = twrr_shape(lines[0], 9, "pf", "rt")) != NULL)
		return why;
	    continue;
	}
	if (r.uncounted != 1 || !has(end_line, "uncounted=1"))
	    return REASON("flags 0x%02x: uncounted=%u: %s", c[i].flags,
			  (unsigned)r.uncounted, end_line);
	if (nlines != 1 || strncmp(lines[0], "STATS ", 6) != 0)
	    return REASON("flags 0x%02x: %u lines, the first %s; want STATS"
			  " alone", c[i].flags, nlines,
			  nlines > 0 ? lines[0] : "-");
    }
    return NULL;
}

/* Every final_ field absent, as when no FINAL was heard. */
static const char *
twrr_no_final_fields(const char *line)
{
    unsigned k;

    for (k = 0; k < 8; k++) {
	char key[40];

	snprintf(key, sizeof(key), "final_%s=-", diag_name[k]);
	if (!has(line, key))
	    return REASON("wanted %s: %s", key, line);
    }
    return NULL;
}

#if DW1000_WITH_ACCUMULATOR
static void cir_fill_set(void);
#endif

/* The CRC-32 as zlib computes it, written apart from the library's. */
static uint32_t
crc32_ref(const char *s, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < n; i++) {
	crc ^= (uint8_t)s[i];
	for (int b = 0; b < 8; b++)
	    crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
    return ~crc;
}

/* One initiator run with every line through dw1000_emit(), as a host
 * writes them: on the console, each line ends in `*N:CRC`, N from 1 at
 * SETUP and continuous across the kinds (SETUP, PARAMS, the records,
 * STATS, END, and the CIR lines where the build reads them), the CRC
 * that of the octets before the `*`, and no other `*` in the line. */
static const char *
step_console_numbered(struct stub *s)
{
    struct dw1000_probe_twr_params p = *twr_params(3, false, 1);
    struct dw1000_probe_twr_init_result r;
    static const char *const kinds[] = {
	"SETUP ", "PARAMS ", "TWR ", "STATS ", "END ",
#if DW1000_WITH_ACCUMULATOR
	"CIR ",
#endif
    };
    unsigned seen[sizeof(kinds) / sizeof(kinds[0])] = { 0 };
    unsigned n = 0;

#if DW1000_WITH_ACCUMULATOR
    p.cir = true;
    cir_fill_set();
    model_rx(&init_diag, 0, model_cir);
    emit_cir = true;
#else
    model_rx(&init_diag, 0, NULL);
#endif
    peer_set(s, PEER_ANSWERS, false);
    console_n     = 0;
    console_watch = true;
    r = dw1000_probe_twr_init_run(&dw, &p, "T1", dw1000_emit);
    console_watch = false;
    emit_cir      = false;
    peer_set(s, PEER_OFF, false);
#if DW1000_WITH_ACCUMULATOR
    model_cir = NULL;
#endif
    dw1000_emulation_rx_default(g_emulation, NULL);

    if (r.attempted != 3 || r.ok != 3)
	return REASON("attempted=%u ok=%u, wanted 3 and 3",
		      (unsigned)r.attempted, (unsigned)r.ok);
    for (size_t at = 0; at < console_n; n++) {
	const char *l    = console_text + at;
	const char *nl   = memchr(l, '\n', console_n - at);
	const char *star = NULL;
	unsigned long ln, crc;
	int used = 0;

	if (nl == NULL)
	    return REASON("line %u has no newline", n + 1);
	for (const char *c = l; c < nl; c++)
	    if (*c == '*') {
		if (star != NULL)
		    return REASON("line %u holds two '*': %.*s", n + 1,
				  (int)(nl - l), l);
		star = c;
	    }
	if (star == NULL ||
	    sscanf(star, "*%lu:%8lx%n", &ln, &crc, &used) != 2 ||
	    star + used != nl || nl - star < 11 || nl[-9] != ':')
	    return REASON("line %u has no trailer: %.*s", n + 1,
			  (int)(nl - l > 120 ? 120 : nl - l), l);
	if (ln != n + 1UL)
	    return REASON("line %u numbered %lu", n + 1, ln);
	if (crc32_ref(l, (size_t)(star - l)) != (uint32_t)crc)
	    return REASON("line %u: CRC %08lx, not its text's: %.*s", n + 1,
			  crc, (int)(star - l > 120 ? 120 : star - l), l);
	for (size_t k = 0; k < sizeof(kinds) / sizeof(kinds[0]); k++)
	    if (strncmp(l, kinds[k], strlen(kinds[k])) == 0)
		seen[k]++;
	at = (size_t)(nl - console_text) + 1;
    }
    for (size_t k = 0; k < sizeof(kinds) / sizeof(kinds[0]); k++)
	if (seen[k] == 0)
	    return REASON("no %sline among the %u", kinds[k], n);
    return NULL;
}

/* A full double-sided exchange: the FINAL came, the REPORT left, and
 * the line carries the FINAL's eight values. */
static const char *
step_resp_twrr_full(struct stub *s)
{
    const uint16_t mine[8] = {
	final_diag.rxpacc,   final_diag.rxpacc_nosat,
	final_diag.fp_index, final_diag.fp_ampl1,
	final_diag.fp_ampl2, final_diag.fp_ampl3,
	final_diag.std_noise, final_diag.cir_pwr,
    };
    struct dw1000_probe_twr_resp_result r;
    const char *why;
    unsigned k;

    r = resp_twrr_run(s, false, true, 0x01020304u);
    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1",
		      (unsigned)r.polled, (unsigned)r.answered);
    if ((why = twrr_shape(lines[0], 0x01020304u, "pf", "rt")) != NULL)
	return why;
    for (k = 0; k < 8; k++) {
	char key[32];

	snprintf(key, sizeof(key), "final_%s", diag_name[k]);
	if (field(lines[0], key) != (long)mine[k])
	    return REASON("%s=%ld, want %u: %s", key, field(lines[0], key),
			  (unsigned)mine[k], lines[0]);
    }
    /* And the FINAL's LDE threshold, the model's for it. */
    if (field(lines[0], "final_max_noise") != (long)final_diag.lde_thresh)
	return REASON("final_max_noise, want %u: %s",
		      (unsigned)final_diag.lde_thresh, lines[0]);
    /* The REPORT carries the POLL's, at 46, the model's for it. */
    {
	uint8_t  f[FRAME_MAX];
	size_t   len;
	unsigned got;

	pthread_mutex_lock(&s->lock);
	len = s->report_len;
	memcpy(f, s->report_frame, sizeof(f));
	pthread_mutex_unlock(&s->lock);
	got = len >= 12 + 48 ? (unsigned)f[12 + 46] |
			       ((unsigned)f[12 + 47] << 8) : 0;
	if (len < 12 + 48 || got != init_diag.lde_thresh ||
	    !(f[12 + 23] & 32u))
	    return REASON("REPORT's LDE threshold %u (%zu octets, presence"
			  " 0x%02x), want %u", got, len, f[12 + 23],
			  (unsigned)init_diag.lde_thresh);
	/* The run's first REPORT: no die yet (bit 3), nor its state (bit
	 * 6); the die read after it goes in the next one's. */
	if ((f[12 + 23] & (8u | 64u)) || f[12 + 24] != 0)
	    return REASON("the first REPORT carries a die: presence "
			  "0x%02x%02x", f[12 + 24], f[12 + 23]);
    }
    return NULL;
}

/* The die each REPORT carries is the one read after the previous
 * exchange's REPORT: the run's first carries none (presence bits 3 and
 * 6 clear), the second one, read with the chip IDLE (PMSC_STATE 1 in
 * bits 8-12), the receiver down a millisecond (the watch). Two
 * single-sided exchanges, their POLLs STUB_DELIVER_GAP_US apart. */
static const char *
step_resp_die_carried(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;
    uint16_t pres[2];
    unsigned n;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer     = PEER_OFF;
    s->nreports = 0;
    pthread_mutex_unlock(&s->lock);
    model_rx(&init_diag, 0, NULL);
    enqueue(s, "dwp", 'P', 30, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'P', 31, OWN_ADDR, PEER_ADDR, 12);

    nlines = 0;
    end_line[0] = '\0';
    r = dw1000_probe_twr_resp_run(&dw, twr_params(2, true, 0), "T1",
				  collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    n = s->nreports;
    pres[0] = s->report_presence[0];
    pres[1] = s->report_presence[1];
    pthread_mutex_unlock(&s->lock);
    dw1000_emulation_rx_default(g_emulation, NULL);

    if (r.polled != 2 || r.answered != 2 || n != 2)
	return REASON("polled=%u answered=%u, %u REPORTs, wanted 2 2 2",
		      (unsigned)r.polled, (unsigned)r.answered, n);
    if (pres[0] & (8u | 64u | 0x1F00u))
	return REASON("the first REPORT carries a die: presence 0x%04x",
		      pres[0]);
    if ((pres[1] & (8u | 64u)) != (8u | 64u) || ((pres[1] >> 8) & 0x1Fu) != 1)
	return REASON("the second REPORT's die: presence 0x%04x, wanted bits"
		      " 3 and 6 and PMSC_STATE 1", pres[1]);
    return NULL;
}

/* The FINAL withheld: the POLL heard and the RESPONSE sent, no REPORT,
 * and nothing of a FINAL to report. */
static const char *
step_resp_twrr_no_final(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;
    const char *why;

    r = resp_twrr_run(s, false, false, 7);
    if (r.polled != 1 || r.answered != 0)
	return REASON("polled=%u answered=%u, wanted 1 and 0",
		      (unsigned)r.polled, (unsigned)r.answered);
    if ((why = twrr_shape(lines[0], 7, "p", "r")) != NULL)
	return why;
    return twrr_no_final_fields(lines[0]);
}

/* A single-sided exchange has no FINAL to hear: heard=p always, and
 * the REPORT leaves all the same. */
static const char *
step_resp_twrr_ss(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;
    const char *why;

    r = resp_twrr_run(s, true, false, 9);
    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1",
		      (unsigned)r.polled, (unsigned)r.answered);
    if ((why = twrr_shape(lines[0], 9, "p", "rt")) != NULL)
	return why;
    return twrr_no_final_fields(lines[0]);
}

/* What END must say of one POLL's exchange: each of the five outcomes,
 * uncounted= and uncounted_answered=, the values the result holds too. */
struct resp_end_want {
    long answered, report_failed, reply_late, response_failed, no_final;
    long uncounted, uncounted_answered;
};

static const char *
resp_end_is(const char *what, const struct dw1000_probe_twr_resp_result *r,
	    const struct resp_end_want *w)
{
    const struct { const char *key; long want; uint32_t got; } k[] = {
	{ "polled",             1,                     r->polled },
	{ "answered",           w->answered,           r->answered },
	{ "report_failed",      w->report_failed,      r->report_failed },
	{ "reply_late",         w->reply_late,         r->reply_late },
	{ "response_failed",    w->response_failed,    r->response_failed },
	{ "no_final",           w->no_final,           r->no_final },
	{ "uncounted",          w->uncounted,          r->uncounted },
	{ "uncounted_answered", w->uncounted_answered, r->uncounted_answered },
    };

    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); i++)
	if (field(end_line, k[i].key) != k[i].want ||
	    (long)k[i].got != k[i].want)
	    return REASON("%s: %s=%u in the result, want %ld: %s", what,
			  k[i].key, (unsigned)k[i].got, k[i].want, end_line);
    return NULL;
}

/* Each way a POLL's exchange can end has its END key: the RESPONSE whose
 * completion never comes (response_failed=), the FINAL that never comes
 * (no_final=), the REPORT that leaves (answered=), and for an uncounted
 * POLL, uncounted_answered= beside answered= when its REPORT left and
 * not when the FINAL did not come. */
static const char *
step_resp_outcomes(struct stub *s)
{
    static const struct resp_end_want
	failed  = { .response_failed = 1 },
	nofinal = { .no_final = 1 },
	ok      = { .answered = 1 },
	unc_ok  = { .answered = 1, .uncounted = 1, .uncounted_answered = 1 },
	unc_nof = { .no_final = 1, .uncounted = 1 };
    struct dw1000_probe_twr_resp_result r;
    const char *why;

    /* The RESPONSE's completion held: the send is not confirmed within
     * its settle window, the radio then turned off. */
    pthread_mutex_lock(&s->lock);
    s->hold_tx_done = true;
    pthread_mutex_unlock(&s->lock);
    r = resp_twrr_run(s, false, false, 11);
    pthread_mutex_lock(&s->lock);
    s->hold_tx_done = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(&dw);
    if ((why = resp_end_is("RESPONSE held", &r, &failed)) != NULL)
	return why;
    if ((why = twrr_shape(lines[0], 11, "p", "none")) != NULL)
	return why;

    r = resp_twrr_run(s, false, false, 12);
    if ((why = resp_end_is("no FINAL", &r, &nofinal)) != NULL)
	return why;
    r = resp_twrr_run(s, false, true, 13);
    if ((why = resp_end_is("answered", &r, &ok)) != NULL)
	return why;

    resp_poll_flags = 0x01;
    r = resp_twrr_run(s, false, true, 14);
    why = resp_end_is("uncounted, answered", &r, &unc_ok);
    if (why == NULL) {
	r = resp_twrr_run(s, false, false, 15);
	why = resp_end_is("uncounted, no FINAL", &r, &unc_nof);
    }
    resp_poll_flags = -1;
    return why;
}

/* twr init --settle on a small rule (a reading every 100 ms, two 1 s
 * windows within 0.2 degree, giving up at 4 s): the stand-in answering,
 * both dies still, each settles on its second window, a SETTLE line per
 * window per die and no record of the phase's exchanges; then the
 * warm-up and the counted ones, numbered on the wire after the phase,
 * and a STATS account of those alone. With nobody answering, the
 * responder's die has no reading and gives up by the clock while this
 * one settles. */
static const char *
step_init_settle(struct stub *s)
{
    static const struct dw1000_probe_settle_params rule = {
	.interval_ms = 100, .window_s = 1, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 4,
    };
    struct dw1000_probe_twr_params p;
    struct dw1000_probe_twr_init_result r;
    unsigned settle_lines = 0, twr_lines = 0, stats = 0;
    char want[96];

    p = *twr_params(3, false, 1);
    p.settle        = true;
    p.settle_params = rule;

    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->polls_uncounted = s->polls_counted = 0;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    end_line[0] = '\0';
    r = dw1000_probe_twr_init_run(&dw, &p, "T1", collect);
    peer_set(s, PEER_OFF, false);

    /* The phase's and the warm-up's POLLs say uncounted, the counted
     * ones do not. */
    pthread_mutex_lock(&s->lock);
    const unsigned flagged = s->polls_uncounted, plain = s->polls_counted;
    pthread_mutex_unlock(&s->lock);
    if (flagged != r.settled_after + 1 || plain != 3)
	return REASON("%u POLLs flagged uncounted, %u not; want %u and 3",
		      flagged, plain, r.settled_after + 1);

    if (r.failed || r.attempted != 3 || r.ok != 3)
	return REASON("failed=%d attempted=%u ok=%u, wanted 3 and 3",
		      (int)r.failed, r.attempted, r.ok);
    if (r.settle_init != DW1000_PROBE_SETTLE_SETTLED ||
	r.settle_resp != DW1000_PROBE_SETTLE_SETTLED)
	return REASON("still dies: init %s, resp %s",
		      dw1000_probe_settle_state_name(r.settle_init),
		      dw1000_probe_settle_state_name(r.settle_resp));
    /* At least the 19 exchanges two windows of ten readings take, one
     * every 100 ms at most. */
    if (r.settled_after < 19)
	return REASON("settled after %u exchanges", r.settled_after);
    for (unsigned i = 0; i < nlines; i++) {
	const char *l = lines[i];

	if (strncmp(l, "SETTLE ", 7) == 0) {
	    const char *die = settle_lines % 2 == 0 ? "die=init" : "die=resp";

	    if (twr_lines != 0 || !has(l, die) ||
		field(l, "window") != (long)(settle_lines / 2 + 1) ||
		!has(l, settle_lines < 2 ? "state=unsettled"
					 : "state=settled") ||
		!has(l, "role=twr end=init"))
		return REASON("SETTLE line %u: %s", settle_lines + 1, l);
	    settle_lines++;
	} else if (strncmp(l, "TWR ", 4) == 0) {
	    if (field(l, "seq") != (long)twr_lines ||
		field(l, "xseq") != (long)(r.settled_after + 1 + twr_lines))
		return REASON("record %u: %s", twr_lines, l);
	    twr_lines++;
	} else if (strncmp(l, "STATS ", 6) == 0) {
	    /* The warm-up's and the counted exchanges' RESPONSE and
	     * REPORT, none of the phase's. */
	    if (field(l, "rx_frames") != 8)
		return REASON("STATS counts the phase: %s", l);
	    stats++;
	}
    }
    if (settle_lines != 4 || twr_lines != 3 || stats != 1)
	return REASON("%u SETTLE, %u TWR, %u STATS lines; want 4, 3, 1",
		      settle_lines, twr_lines, stats);
    snprintf(want, sizeof(want), "END attempted=3 ok=3 settle_init=settled"
	     " settle_resp=settled settle_exchanges=%u ", r.settled_after);
    if (strstr(end_line, want) != end_line)
	return REASON("END: %s", end_line);
    /* The phase's exchanges and the warm-up's, every one answered. */
    if (r.uncounted != r.settled_after + 1 ||
	r.uncounted_ok != r.uncounted || r.uncounted_no_response != 0 ||
	field(end_line, "uncounted") != (long)r.uncounted ||
	field(end_line, "uncounted_ok") != (long)r.uncounted)
	return REASON("uncounted=%u uncounted_ok=%u, want %u each: %s",
		      r.uncounted, r.uncounted_ok, r.settled_after + 1,
		      end_line);

    /* Nobody answers: no REPORT, no reading of the responder's die. */
    nlines = 0;
    end_line[0] = '\0';
    r = dw1000_probe_twr_init_run(&dw, &p, "T1", collect);
    if (r.settle_init != DW1000_PROBE_SETTLE_SETTLED ||
	r.settle_resp != DW1000_PROBE_SETTLE_GAVE_UP)
	return REASON("nobody answering: init %s, resp %s",
		      dw1000_probe_settle_state_name(r.settle_init),
		      dw1000_probe_settle_state_name(r.settle_resp));
    if (nlines < 4 || !has(lines[2], "die=resp") ||
	!has(lines[2], "state=gave-up") || field(lines[2], "window") != 0 ||
	field(lines[2], "elapsed") < 4)
	return REASON("the responder's give-up: %s", nlines > 2 ? lines[2]
							       : "(none)");
    if (strstr(end_line, " settle_resp=gave-up ") == NULL)
	return REASON("END: %s", end_line);
    if (r.uncounted != r.settled_after + 1 || r.uncounted_ok != 0 ||
	r.uncounted_no_response != r.uncounted ||
	field(end_line, "uncounted_no_response") != (long)r.uncounted)
	return REASON("nobody answering: uncounted=%u uncounted_ok=%u"
		      " uncounted_no_response=%u: %s", r.uncounted,
		      r.uncounted_ok, r.uncounted_no_response, end_line);
    return NULL;
}

/* Four frames, the stand-in answering all of them: every counted attempt
 * resolves, carries REPORT's numbers as sent, and the warm-up attempt is
 * run but not recorded. */
static const char *
step_init_resolves(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;
    char want[64];
    unsigned i;

    /* -1745 steps of the integrator: the responder 1.000 ppm fast on
     * channel 5 at 6.8 Mbps, the radio this file starts with (UM
     * 7.2.40.11, table 35: -0.5731e-3 ppm a step). */
    model_rx(&init_diag, -1745, NULL);
    peer_set(s, PEER_ANSWERS, false);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(3, false, 1),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);
    dw1000_emulation_rx_default(g_emulation, NULL);

    if (r.attempted != 3 || r.ok != 3)
	return REASON("attempted=%u ok=%u, wanted 3 and 3",
		      r.attempted, r.ok);
    if (nlines != 4 || strncmp(lines[3], "STATS ", 6) != 0)
	return REASON("%u lines, wanted 3 records and a STATS", nlines);

    for (i = 0; i < 3; i++) {
	const char *l = lines[i];

	if (strncmp(l, "TWR ", 4) != 0 || field(l, "seq") != (long)i)
	    return REASON("record %u: %s", i, l);
	if (!has(l, "status=ok") || !has(l, "exchange=ds") ||
	    !has(l, "role=twr end=init"))
	    return REASON("record %u did not resolve: %s", i, l);
	snprintf(want, sizeof(want), "t_rp=%" PRIu64, (uint64_t)PEER_T_RP);
	if (!has(l, want))
	    return REASON("record %u lacks %s: %s", i, want, l);
	snprintf(want, sizeof(want), "t_sr=%" PRIu64, (uint64_t)PEER_T_SR);
	if (!has(l, want))
	    return REASON("record %u lacks %s: %s", i, want, l);
	snprintf(want, sizeof(want), "t_rf=%" PRIu64, (uint64_t)PEER_T_RF);
	if (!has(l, want))
	    return REASON("record %u lacks %s: %s", i, want, l);
	/* Sign-extended on receipt, the voltage and the receive power as
	 * sent, and the first-path power, marked absent, printed `-`. */
	if (field(l, "resp_temp") != PEER_TEMP ||
	    field(l, "resp_vbat") != PEER_VBAT ||
	    field(l, "resp_rx")   != PEER_RX   || !has(l, "resp_fp=-"))
	    return REASON("record %u, the responder's readings: %s", i, l);
	/* The recording end's own die, in every record. */
	if (has(l, "init_temp=-") || has(l, "init_vbat=-"))
	    return REASON("record %u lacks the initiator's die: %s", i, l);
	/* The chip's state at each die read: the responder's from bits
	 * 8-12 of REPORT's presence word, the initiator's its own,
	 * a PMSC_STATE (0 to 5). */
	if (field(l, "resp_die_pmsc") != PEER_DIE_PMSC ||
	    has(l, "init_die_pmsc=-") || field(l, "init_die_pmsc") < 0 ||
	    field(l, "init_die_pmsc") > 5)
	    return REASON("record %u, the states at the die reads: %s", i, l);
	if (has(l, "sym_mm=-") || has(l, "asym_mm=-") || has(l, "ss_mm=-"))
	    return REASON("record %u lacks an estimate: %s", i, l);
	/* The RESPONSE's two clock offsets: the model's time tracking
	 * reads 0 over a non-zero interval, and its integrator is the one
	 * given above, converted and signed. */
	if (!has(l, "init_ttck_ppm=0.000") ||
	    !has(l, "init_carint_ppm=1.000"))
	    return REASON("record %u, the clock offsets: %s", i, l);
	/* The third, from timestamps: the stand-in's fixed t_rp and t_rf
	 * against the node's own t_sp and t_sf, so not 0, but what the
	 * line's own four stamps give, to its last printed digit. */
	{
	    const uint64_t mask = (UINT64_C(1) << 40) - 1;
	    const uint64_t drx  = ((uint64_t)field(l, "t_rf") -
				   (uint64_t)field(l, "t_rp")) & mask;
	    const uint64_t dtx  = ((uint64_t)field(l, "t_sf") -
				   (uint64_t)field(l, "t_sp")) & mask;
	    const char    *at   = strstr(l, " init_ivl_ppm=");
	    const double   want_ppm = ((double)drx / (double)dtx - 1.0) * 1e6;

	    if (dtx == 0 || at == NULL ||
		fabs(strtod(at + strlen(" init_ivl_ppm="), NULL) - want_ppm)
		> 0.001)
		return REASON("record %u, init_ivl_ppm against its stamps"
			      " (%.3f): %s", i, want_ppm, l);
	}
	/* The exchange number on the wire: the loop index, the warm-up
	 * attempt counted, so one ahead of seq. */
	if (field(l, "xseq") != (long)i + 1)
	    return REASON("record %u, xseq: %s", i, l);
	/* The responder's diagnostics as REPORT carried them, and the
	 * initiator's own as the model gave them for the RESPONSE. */
	{
	    static const char *const name[8] = {
		"rxpacc", "rxpacc_nosat", "fp_index", "fp_ampl1",
		"fp_ampl2", "fp_ampl3", "std_noise", "cir_pwr",
	    };
	    const uint16_t mine[8] = {
		init_diag.rxpacc,   init_diag.rxpacc_nosat,
		init_diag.fp_index, init_diag.fp_ampl1,
		init_diag.fp_ampl2, init_diag.fp_ampl3,
		init_diag.std_noise, init_diag.cir_pwr,
	    };
	    unsigned k;

	    for (k = 0; k < 8; k++) {
		char key[32];

		snprintf(key, sizeof(key), "resp_%s", name[k]);
		if (field(l, key) != (long)peer_diag[k])
		    return REASON("record %u, %s=%ld, want %u: %s", i, key,
				  field(l, key), (unsigned)peer_diag[k], l);
		snprintf(key, sizeof(key), "init_%s", name[k]);
		if (field(l, key) != (long)mine[k])
		    return REASON("record %u, %s=%ld, want %u: %s", i, key,
				  field(l, key), (unsigned)mine[k], l);
	    }
	}
	/* The two LDE thresholds: REPORT's for the POLL, the model's
	 * for the RESPONSE. */
	if (field(l, "resp_max_noise") != PEER_MAX_NOISE ||
	    field(l, "init_max_noise") != (long)init_diag.lde_thresh)
	    return REASON("record %u, the max_noise pair: %s", i, l);
    }
    if (field(lines[3], "of") != 3 || field(lines[3], "ok") != 3 ||
	!has(lines[3], "role=twr end=init"))
	return REASON("STATS: %s", lines[3]);
    return NULL;
}

#if defined(DW1000_PROBE_TEST_SPI_LOG)
/* The responder's receiver window before REPORT (--listen=report:L[,G],
 * dw1000_probe_twr_params::listen), in the SPI writes of a four-frame
 * exchange and the role's sleeps among them. From RESPONSE's TXSTRT to
 * REPORT's TXSTRT, the writes that enable the receiver by hand are
 * SYS_CTRL's RXENAB ones (a WAIT4RESP start carries TXSTRT, so is not
 * one). Default: none, one sleep, to REPORT's time. With the option:
 * two sleeps, the second set to end the listen after the first, the
 * RXENAB between them, a TRXOFF after the second, then REPORT's
 * TX_BUFFER and its TXSTRT. With an idle too: three sleeps, the
 * third set to end the idle after the second, the TRXOFF between them,
 * REPORT's TX_BUFFER after the third.
 *
 * What is checked is the schedule the role sets, and that no write
 * comes before its sleep's end: both hold whatever the host's load. How
 * long the receiver was up on the host's clock is not checked: a host
 * that runs the role late shortens or lengthens the window by its
 * lateness, which says nothing of the role. */
#define WINDOW_US       400u   /* the listen                            */
#define GAP_US          500u   /* the idle after it                     */

struct listen_trace {
    unsigned n_rxenab;          /* RXENAB-only writes before REPORT's send,
                                   from the role's first sleep on          */
    unsigned n_rxenab_kept;     /* ... before it: the driver keeping a
                                   double buffered receiver up, in the
                                   last frame's pass                       */
    unsigned at_rxenab;         /* index of the first                      */
    unsigned at_trxoff;         /* index of the first TRXOFF after it      */
    unsigned at_buffer;         /* index of REPORT's TX_BUFFER write       */
    unsigned at_start;          /* index of REPORT's TXSTRT                */
    unsigned n_start;           /* TXSTRT writes in all                    */
    unsigned n_sleep;           /* sleeps between the two TXSTRTs          */
    unsigned at_sleep[3];       /* their indices, the first three          */
    uint64_t until[3];          /* when each was set to end                */
};

static const char *
resp_listen_run(struct stub *s, uint32_t listen_us, uint32_t idle_us,
		struct listen_trace *t, struct dw1000_probe_twr_resp_result *r)
{
    struct dw1000_probe_twr_params p = *twr_params(1, false, 0);
    unsigned i, last_buffer = 0, first_start = 0;

    p.listen_frame     = listen_us != 0 ? DW1000_PROBE_TWR_FRAME_REPORT
					: DW1000_PROBE_TWR_FRAME_NONE;
    p.listen.listen_us = listen_us;
    p.listen.idle_us   = idle_us;
    pthread_mutex_lock(&spi_log_lock);
    spi_nlog    = 0;
    spi_logging = true;
    pthread_mutex_unlock(&spi_log_lock);
    *r = resp_twrr_run_p(s, &p, true, 0x01020304u);
    pthread_mutex_lock(&spi_log_lock);
    spi_logging = false;
    pthread_mutex_unlock(&spi_log_lock);

    memset(t, 0, sizeof(*t));
    for (i = 0; i < spi_nlog; i++) {
	const uint32_t low = spi_log[i].low;

	if (spi_log[i].reg == DW1000_REG_TX_BUFFER)
	    last_buffer = i;
	if (spi_log[i].reg != DW1000_REG_SYS_CTRL)
	    continue;
	if (low & DW1000_FLG_SYS_CTRL_TXSTRT) {
	    if (t->n_start == 0)
		first_start = i;
	    t->n_start++;
	    t->at_start = i;
	}
    }
    t->at_buffer = last_buffer;
    for (i = first_start; i < t->at_start; i++) {
	const uint32_t low = spi_log[i].low;

	if (spi_log[i].reg == SPI_LOG_SLEEP) {
	    if (t->n_sleep < 3) {
		t->at_sleep[t->n_sleep] = i;
		t->until[t->n_sleep]    = spi_log[i].until;
	    }
	    t->n_sleep++;
	    continue;
	}
	if (spi_log[i].reg != DW1000_REG_SYS_CTRL ||
	    (low & DW1000_FLG_SYS_CTRL_TXSTRT) ||
	    !(low & DW1000_FLG_SYS_CTRL_RXENAB))
	    continue;
	if (t->n_sleep == 0) {
	    t->n_rxenab_kept++;
	    continue;
	}
	if (t->n_rxenab++ == 0)
	    t->at_rxenab = i;
    }
    if (t->n_rxenab != 0) {
	for (i = t->at_rxenab + 1; i < spi_nlog; i++)
	    if (spi_log[i].reg == DW1000_REG_SYS_CTRL &&
		(spi_log[i].low & DW1000_FLG_SYS_CTRL_TRXOFF)) {
		t->at_trxoff = i;
		break;
	    }
    }
    if (r->polled != 1 || r->answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1",
		      (unsigned)r->polled, (unsigned)r->answered);
    if (t->n_start != 2)
	return REASON("%u TXSTRT writes, wanted RESPONSE's and REPORT's",
		      t->n_start);
    return NULL;
}

/* Write @p at of the log is not before sleep @p k's end. */
static bool
listen_not_early(const struct listen_trace *t, unsigned at, unsigned k)
{
    return spi_log[at].at >= t->until[k];
}

static const char *
step_resp_listen(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;
    struct listen_trace t;
    const char *why;
    /* Double buffered, the driver keeps the receiver up after FINAL,
     * one RXENAB in FINAL's pass, before the role's first sleep (UM
     * 4.3.3); single buffered, none. */
    const unsigned kept = cfgp->dblbuff ? 1 : 0;

    /* Default: the role enables nothing between the two sends, and
     * sleeps once, to REPORT's time. */
    if ((why = resp_listen_run(s, 0, 0, &t, &r)) != NULL)
	return why;
    if (t.n_rxenab != 0 || t.n_rxenab_kept != kept)
	return REASON("default: %u RXENAB writes before REPORT, %u in FINAL's"
		      " pass (want 0 and %u)", t.n_rxenab, t.n_rxenab_kept,
		      kept);
    if (t.n_sleep != 1)
	return REASON("default: %u sleeps before REPORT, wanted 1",
		      t.n_sleep);

    /* 400 us: one RXENAB after a first sleep, a second sleep set to end
     * 400 us after the first, a TRXOFF after it and before REPORT's
     * frame is written, REPORT's TXSTRT last; no write early. */
    if ((why = resp_listen_run(s, WINDOW_US, 0, &t, &r)) != NULL)
	return why;
    if (t.n_rxenab != 1 || t.n_rxenab_kept != kept)
	return REASON("400 us: %u RXENAB writes, %u in FINAL's pass (want 1"
		      " and %u)", t.n_rxenab, t.n_rxenab_kept, kept);
    if (t.n_sleep != 2)
	return REASON("400 us: %u sleeps before REPORT, wanted 2", t.n_sleep);
    if (t.at_trxoff == 0)
	return REASON("400 us: no TRXOFF after the RXENAB");
    if (!(t.at_sleep[0] < t.at_rxenab && t.at_rxenab < t.at_sleep[1] &&
	  t.at_sleep[1] < t.at_trxoff && t.at_trxoff < t.at_buffer &&
	  t.at_buffer < t.at_start))
	return REASON("400 us: order sleep %u, RXENAB %u, sleep %u, TRXOFF %u,"
		      " TX_BUFFER %u, TXSTRT %u", t.at_sleep[0], t.at_rxenab,
		      t.at_sleep[1], t.at_trxoff, t.at_buffer, t.at_start);
    if (t.until[1] - t.until[0] != WINDOW_US)
	return REASON("400 us: the window set to %" PRIu64 " us",
		      t.until[1] - t.until[0]);
    if (!listen_not_early(&t, t.at_rxenab, 0) ||
	!listen_not_early(&t, t.at_trxoff, 1))
	return REASON("400 us: a write before its sleep's end");

    /* 400 us and a 500 us gap: the receiver up for the 400 us, then one
     * explicit TRXOFF that ends it, a third sleep set to end the gap
     * after it, and only then REPORT's frame and TXSTRT. The send's own
     * idle follows the explicit one, a second TRXOFF, to a radio already
     * down. */
    if ((why = resp_listen_run(s, WINDOW_US, GAP_US, &t, &r)) != NULL)
	return why;
    if (t.n_rxenab != 1 || t.n_rxenab_kept != kept)
	return REASON("400+500 us: %u RXENAB writes, %u in FINAL's pass (want"
		      " 1 and %u)", t.n_rxenab, t.n_rxenab_kept, kept);
    if (t.n_sleep != 3)
	return REASON("400+500 us: %u sleeps before REPORT, wanted 3",
		      t.n_sleep);
    if (t.at_trxoff == 0)
	return REASON("400+500 us: no TRXOFF after the RXENAB");
    if (!(t.at_sleep[0] < t.at_rxenab && t.at_rxenab < t.at_sleep[1] &&
	  t.at_sleep[1] < t.at_trxoff && t.at_trxoff < t.at_sleep[2] &&
	  t.at_sleep[2] < t.at_buffer && t.at_buffer < t.at_start))
	return REASON("400+500 us: order sleep %u, RXENAB %u, sleep %u, "
		      "TRXOFF %u, sleep %u, TX_BUFFER %u, TXSTRT %u",
		      t.at_sleep[0], t.at_rxenab, t.at_sleep[1], t.at_trxoff,
		      t.at_sleep[2], t.at_buffer, t.at_start);
    if (t.until[1] - t.until[0] != WINDOW_US ||
	t.until[2] - t.until[1] != GAP_US)
	return REASON("400+500 us: the window set to %" PRIu64 " us, the gap "
		      "to %" PRIu64 " us", t.until[1] - t.until[0],
		      t.until[2] - t.until[1]);
    if (!listen_not_early(&t, t.at_rxenab, 0) ||
	!listen_not_early(&t, t.at_trxoff, 1) ||
	!listen_not_early(&t, t.at_buffer, 2))
	return REASON("400+500 us: a write before its sleep's end");

    /* The range's ends are the parameters check's. */
    {
	struct dw1000_probe_twr_params p = *twr_params(1, false, 0);

	p.listen_frame     = DW1000_PROBE_TWR_FRAME_REPORT;
	p.listen.listen_us = p.report_delay_us -
			     DW1000_PROBE_TWR_LISTEN_MARGIN_US;
	if (!dw1000_probe_twr_params_valid(&p))
	    return REASON("the listen at the range's end was refused");
	p.listen.listen_us++;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("the listen past the range was accepted");

	/* The idle shares the range with the listen, and needs one. */
	p.listen.listen_us = 400;
	p.listen.idle_us   = p.report_delay_us -
			     DW1000_PROBE_TWR_LISTEN_MARGIN_US -
			     p.listen.listen_us;
	if (!dw1000_probe_twr_params_valid(&p))
	    return REASON("listen and idle at the range's end were refused");
	p.listen.idle_us++;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("listen and idle past the range were accepted");
	p.listen.listen_us = 0;
	p.listen.idle_us   = 1;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("an idle without a listen was accepted");
	p.listen_frame     = DW1000_PROBE_TWR_FRAME_NONE;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("an idle with no frame was accepted");

	/* RESPONSE and FINAL take none: the reply time is the
	 * exchange's. */
	p.listen.listen_us = 400;
	p.listen.idle_us   = 0;
	p.listen_frame     = DW1000_PROBE_TWR_FRAME_RESPONSE;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("a listen before RESPONSE was accepted");
	p.listen_frame     = DW1000_PROBE_TWR_FRAME_FINAL;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("a listen before FINAL was accepted");
	p.listen_frame     = DW1000_PROBE_TWR_FRAME__COUNT;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("a listen before no frame was accepted");
    }
    return NULL;
}

/* The initiator's receiver window before POLL (--listen=poll:L[,G]), in
 * the SPI writes before the first POLL's TXSTRT and the role's sleeps
 * among them, the same schedule as REPORT's: one sleep to the listen's
 * start, the RXENAB, a sleep set to end the listen after it, the TRXOFF,
 * a sleep set to end the idle after that, then the POLL's TX_BUFFER and
 * its TXSTRT; no write before its sleep's end. Then the second POLL,
 * after the gap, one RXENAB more before it than without the option.
 * Default: no RXENAB before the first POLL. */
static const char *
init_listen_run(struct stub *s, uint32_t listen_us, uint32_t idle_us,
		struct listen_trace *t, unsigned *rxenab_second)
{
    struct dw1000_probe_twr_params p = *twr_params(2, false, 0);
    struct dw1000_probe_twr_init_result r;
    unsigned i, starts = 0, first = 0, second = 0;

    p.listen_frame     = listen_us != 0 ? DW1000_PROBE_TWR_FRAME_POLL
					: DW1000_PROBE_TWR_FRAME_NONE;
    p.listen.listen_us = listen_us;
    p.listen.idle_us   = idle_us;
    model_rx(&init_diag, -1745, NULL);
    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&spi_log_lock);
    spi_nlog    = 0;
    spi_logging = true;
    pthread_mutex_unlock(&spi_log_lock);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, &p, "T1", collect);
    pthread_mutex_lock(&spi_log_lock);
    spi_logging = false;
    pthread_mutex_unlock(&spi_log_lock);
    peer_set(s, PEER_OFF, false);
    dw1000_emulation_rx_default(g_emulation, NULL);
    if (r.failed || r.attempted != 2 || r.ok != 2)
	return REASON("failed=%d attempted=%u ok=%u", (int)r.failed,
		      (unsigned)r.attempted, (unsigned)r.ok);

    /* The first POLL's TXSTRT, and the second's: the first TXSTRT after
     * the first exchange's last (its FINAL, four-frame). */
    for (i = 0; i < spi_nlog; i++)
	if (spi_log[i].reg == DW1000_REG_SYS_CTRL &&
	    (spi_log[i].low & DW1000_FLG_SYS_CTRL_TXSTRT)) {
	    if (starts == 0)
		first = i;
	    if (starts == 2)
		second = i;
	    starts++;
	}
    if (starts != 4)
	return REASON("%u TXSTRT writes, wanted two POLLs and two FINALs",
		      starts);

    memset(t, 0, sizeof(*t));
    t->at_start = first;
    for (i = 0; i < first; i++) {
	const uint32_t low = spi_log[i].low;

	if (spi_log[i].reg == DW1000_REG_TX_BUFFER)
	    t->at_buffer = i;
	if (spi_log[i].reg == SPI_LOG_SLEEP) {
	    if (t->n_sleep < 3) {
		t->at_sleep[t->n_sleep] = i;
		t->until[t->n_sleep]    = spi_log[i].until;
	    }
	    t->n_sleep++;
	    continue;
	}
	if (spi_log[i].reg != DW1000_REG_SYS_CTRL)
	    continue;
	if ((low & DW1000_FLG_SYS_CTRL_RXENAB) &&
	    !(low & DW1000_FLG_SYS_CTRL_TXSTRT) && t->n_rxenab++ == 0)
	    t->at_rxenab = i;
	if ((low & DW1000_FLG_SYS_CTRL_TRXOFF) && t->n_rxenab != 0 &&
	    t->at_trxoff == 0)
	    t->at_trxoff = i;
    }
    /* The second POLL's RXENAB: after the first exchange's REPORT, the
     * last receiver start of that exchange being FINAL's WAIT4RESP. */
    *rxenab_second = 0;
    for (i = second - 1; i > first; i--)
	if (spi_log[i].reg == DW1000_REG_SYS_CTRL &&
	    (spi_log[i].low & DW1000_FLG_SYS_CTRL_TXSTRT))
	    break;
    for (unsigned k = i + 1; k < second; k++)
	if (spi_log[k].reg == DW1000_REG_SYS_CTRL &&
	    (spi_log[k].low & DW1000_FLG_SYS_CTRL_RXENAB) &&
	    !(spi_log[k].low & DW1000_FLG_SYS_CTRL_TXSTRT))
	    (*rxenab_second)++;
    return NULL;
}

static const char *
step_init_listen(struct stub *s)
{
    struct listen_trace t;
    unsigned second, second0;
    const char *why;

    if ((why = init_listen_run(s, 0, 0, &t, &second0)) != NULL)
	return why;
    if (t.n_rxenab != 0)
	return REASON("default: %u RXENAB writes before the POLL",
		      t.n_rxenab);

    if ((why = init_listen_run(s, WINDOW_US, GAP_US, &t, &second)) != NULL)
	return why;
    if (t.n_rxenab != 1 || t.n_sleep != 3 || t.at_trxoff == 0)
	return REASON("400+500 us: %u RXENAB writes, %u sleeps, TRXOFF %u, "
		      "wanted 1, 3 and one", t.n_rxenab, t.n_sleep,
		      t.at_trxoff);
    if (!(t.at_sleep[0] < t.at_rxenab && t.at_rxenab < t.at_sleep[1] &&
	  t.at_sleep[1] < t.at_trxoff && t.at_trxoff < t.at_sleep[2] &&
	  t.at_sleep[2] < t.at_buffer && t.at_buffer < t.at_start))
	return REASON("400+500 us: order sleep %u, RXENAB %u, sleep %u, "
		      "TRXOFF %u, sleep %u, TX_BUFFER %u, TXSTRT %u",
		      t.at_sleep[0], t.at_rxenab, t.at_sleep[1], t.at_trxoff,
		      t.at_sleep[2], t.at_buffer, t.at_start);
    if (t.until[1] - t.until[0] != WINDOW_US ||
	t.until[2] - t.until[1] != GAP_US)
	return REASON("400+500 us: the window set to %" PRIu64 " us, the "
		      "idle to %" PRIu64 " us", t.until[1] - t.until[0],
		      t.until[2] - t.until[1]);
    if (!listen_not_early(&t, t.at_rxenab, 0) ||
	!listen_not_early(&t, t.at_trxoff, 1) ||
	!listen_not_early(&t, t.at_buffer, 2))
	return REASON("400+500 us: a write before its sleep's end");
    if (second != second0 + 1)
	return REASON("400+500 us: %u RXENAB writes before the second POLL, "
		      "wanted %u", second, second0 + 1);

    /* The range: the gap holds the two and the margin. */
    {
	struct dw1000_probe_twr_params p = *twr_params(1, false, 0);

	p.listen_frame     = DW1000_PROBE_TWR_FRAME_POLL;
	p.listen.listen_us = 400;
	p.listen.idle_us   = p.gap_us - DW1000_PROBE_TWR_LISTEN_MARGIN_US -
			     p.listen.listen_us;
	if (!dw1000_probe_twr_params_valid(&p))
	    return REASON("a POLL's listen and idle at the gap were refused");
	p.listen.idle_us++;
	if (dw1000_probe_twr_params_valid(&p))
	    return REASON("a POLL's listen and idle past the gap were "
			  "accepted");
    }
    return NULL;
}
#endif


/* The interval method, against a stand-in whose clock runs at the
 * node's rate: it reports the node's own POLL and FINAL stamps plus a
 * time of flight as t_rp and t_rf, so the responder's interval equals
 * the initiator's and init_ivl_ppm is 0 to its last printed digit, in
 * every record; so is the cross-exchange figure on STATS, from the two
 * pairs of consecutive counted POLLs (the warm-up attempt not among
 * them). The emulation's clocks do not drift, so no other offset can be
 * produced here; record.c's arithmetic and sign are pinned in format.c
 * with known offsets. */
static const char *
step_init_interval(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;
    unsigned i;

    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->report_echo = true;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(3, false, 1),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 3)
	return REASON("attempted=%u, wanted 3", r.attempted);
    if (nlines != 4 || strncmp(lines[3], "STATS ", 6) != 0)
	return REASON("%u lines, wanted 3 records and a STATS", nlines);

    for (i = 0; i < 3; i++) {
	const char *l = lines[i];
	const long  tof = (long)PEER_ECHO_TOF;

	if (field(l, "t_rp") - field(l, "t_sp") != tof ||
	    field(l, "t_rf") - field(l, "t_sf") != tof)
	    return REASON("record %u, the echoed stamps: %s", i, l);
	if (!has(l, "init_ivl_ppm=0.000"))
	    return REASON("record %u, the interval offset: %s", i, l);
    }
    if (!has(lines[3], "init_poll_ivl_ppm=0.000") ||
	field(lines[3], "init_poll_pairs") != 2)
	return REASON("STATS, the cross-exchange offset: %s", lines[3]);
    return NULL;
}

/* The padded length the steps below run at: between REPORT's 62 and a
 * standard frame's 127, and no frame's own length. */
#define PAYLOAD_TEST 100

/* @p line with the value of each key in @p keys replaced by `*`, into
 * @p out: what is left is what two runs must agree on. */
static void
line_masked(char *out, size_t cap, const char *line,
	    const char *const *keys, size_t nkeys)
{
    snprintf(out, cap, "%s", line);
    for (size_t k = 0; k < nkeys; k++) {
	char  pattern[40];
	char  rest[DW1000_PROBE_RECORD_MAX];
	char *at, *end;

	snprintf(pattern, sizeof(pattern), " %s=", keys[k]);
	if ((at = strstr(out, pattern)) == NULL)
	    continue;
	at += strlen(pattern);
	end = strchr(at, ' ');
	snprintf(rest, sizeof(rest), "%s", end != NULL ? end : "");
	snprintf(at, cap - (size_t)(at - out), "*%s", rest);
    }
}

/* The node's POLLs since ntx was reset whose PSDU length is @p len and
 * whose flags octet is @p flags (0: none). */
static unsigned
tx_polls(struct stub *s, size_t len, uint8_t flags)
{
    unsigned i, n = 0, ntx;

    pthread_mutex_lock(&s->lock);
    ntx = s->ntx < TX_AT_MAX ? s->ntx : TX_AT_MAX;
    for (i = 0; i < ntx; i++)
	if (memcmp(s->tx_hdr[i], "dwp", 3) == 0 && s->tx_hdr[i][3] == 'P' &&
	    s->tx_len[i] == len && s->tx_flags[i] == flags)
	    n++;
    pthread_mutex_unlock(&s->lock);
    return n;
}

/* What the medium carried of the node's frames of type @p type since
 * ntx was reset: how many, and whether every one had PSDU length
 * @p want. */
static unsigned
tx_frames(struct stub *s, char type, size_t want, bool *all_want)
{
    unsigned i, n = 0, ntx;

    *all_want = true;
    pthread_mutex_lock(&s->lock);
    ntx = s->ntx < TX_AT_MAX ? s->ntx : TX_AT_MAX;
    for (i = 0; i < ntx; i++) {
	if (memcmp(s->tx_hdr[i], "dwp", 3) != 0 || s->tx_hdr[i][3] != type)
	    continue;
	n++;
	if (s->tx_len[i] != want)
	    *all_want = false;
    }
    pthread_mutex_unlock(&s->lock);
    return n;
}

/* One initiator run of two counted attempts and one warm-up against the
 * stand-in, the node padding to @p payload and the stand-in to
 * @p peer_pad (0: neither pads), into lines[]. */
static struct dw1000_probe_twr_init_result
init_payload_run(struct stub *s, bool ss, uint8_t payload, size_t peer_pad)
{
    struct dw1000_probe_twr_params p = *twr_params(2, ss, 1);
    struct dw1000_probe_twr_init_result r;

    p.len = payload;
    model_rx(&init_diag, -1745, NULL);
    peer_set(s, PEER_ANSWERS, ss);
    pthread_mutex_lock(&s->lock);
    s->peer_pad = peer_pad;
    s->ntx      = 0;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, &p, "T1", collect);
    peer_set(s, PEER_OFF, false);
    dw1000_emulation_rx_default(g_emulation, NULL);
    return r;
}

/* --len at the initiator, both exchanges: every POLL and FINAL it
 * puts on the medium is PAYLOAD_TEST octets, where without it they are
 * the 14 of a header and its CRC; the RESPONSE and REPORT of a stand-in
 * padding its own are taken, their pad ignored; and the records are the
 * ones the same run makes unpadded, but for what the stub's clock
 * moves between two runs: the initiator's three instants and what is
 * computed from them. The RESPONSE's raw time tracking registers are
 * there and are what init_ttck_ppm is computed from. */
static const char *
step_init_payload(struct stub *s)
{
    static const char *const clocked[] = {
	"t_sp", "t_rr", "t_sf", "sym_mm", "asym_mm", "ss_mm", "init_ivl_ppm",
    };
    const size_t nclocked = sizeof(clocked) / sizeof(clocked[0]);
    char base[2][DW1000_PROBE_RECORD_MAX];
    char want[DW1000_PROBE_RECORD_MAX];
    char got[DW1000_PROBE_RECORD_MAX];

    for (int ss = 0; ss <= 1; ss++) {
	struct dw1000_probe_twr_init_result r;
	unsigned i, n;
	bool     all;

	r = init_payload_run(s, ss, 0, 0);
	if (r.attempted != 2 || r.ok != 2 || nlines != 3)
	    return REASON("%s unpadded: attempted=%u ok=%u, %u lines",
			  ss ? "ss" : "ds", r.attempted, r.ok, nlines);
	/* The counted POLLs the header alone; the warm-up's its flag
	 * after it. */
	n = tx_frames(s, 'P', 12 + DW1000_CRC_LENGTH, &all);
	if (n != 3 || tx_polls(s, 14, 0) != 2 || tx_polls(s, 15, 1) != 1)
	    return REASON("%s unpadded: %u POLLs, not two of 14 octets and a "
			  "flagged one of 15", ss ? "ss" : "ds", n);
	n = tx_frames(s, 'F', 12 + DW1000_CRC_LENGTH, &all);
	if (n != (ss ? 0u : 3u) || !all)
	    return REASON("%s unpadded: %u FINALs, not all of 14 octets",
			  ss ? "ss" : "ds", n);
	memcpy(base, lines, sizeof(base));

	r = init_payload_run(s, ss, PAYLOAD_TEST, PAYLOAD_TEST);
	if (r.attempted != 2 || r.ok != 2 || nlines != 3)
	    return REASON("%s padded: attempted=%u ok=%u, %u lines: %s",
			  ss ? "ss" : "ds", r.attempted, r.ok, nlines,
			  lines[0]);
	n = tx_frames(s, 'P', PAYLOAD_TEST, &all);
	if (n != 3 || !all || tx_polls(s, PAYLOAD_TEST, 1) != 1)
	    return REASON("%s padded: %u POLLs, not all of %d octets, the "
			  "warm-up's flagged in its pad",
			  ss ? "ss" : "ds", n, PAYLOAD_TEST);
	n = tx_frames(s, 'F', PAYLOAD_TEST, &all);
	if (n != (ss ? 0u : 3u) || !all)
	    return REASON("%s padded: %u FINALs, not all of %d octets",
			  ss ? "ss" : "ds", n, PAYLOAD_TEST);

	/* Short settings: 14 is the frames' own length, 20 pads them. */
	for (size_t k = 0; k < 2; k++) {
	    const uint8_t want_len = k == 0 ? 14 : 20;

	    r = init_payload_run(s, ss, want_len, 0);
	    if (r.attempted != 2 || r.ok != 2)
		return REASON("%s len %u: attempted=%u ok=%u",
			      ss ? "ss" : "ds", (unsigned)want_len,
			      r.attempted, r.ok);
	    /* At 14 the warm-up's flag makes its POLL 15 octets; at 20
	     * the flag sits in the pad. */
	    n = tx_frames(s, 'P', want_len, &all);
	    if (n != 3 || tx_polls(s, want_len, 0) != 2 ||
		tx_polls(s, want_len == 14 ? 15 : want_len, 1) != 1)
		return REASON("%s len %u: %u POLLs, not two of %u octets "
			      "and the warm-up's flagged",
			      ss ? "ss" : "ds", (unsigned)want_len, n,
			      (unsigned)want_len);
	    n = tx_frames(s, 'F', want_len, &all);
	    if (n != (ss ? 0u : 3u) || !all)
		return REASON("%s len %u: %u FINALs, not all of %u octets",
			      ss ? "ss" : "ds", (unsigned)want_len, n,
			      (unsigned)want_len);
	}

	for (i = 0; i < 2; i++) {
	    const char *l = lines[i];
	    char        ppm[32];
	    long        tofs  = field(l, "init_rxtofs");
	    long        ttcki = field(l, "init_rxttcki");
	    long long   ppb;

	    line_masked(want, sizeof(want), base[i], clocked, nclocked);
	    line_masked(got, sizeof(got), l, clocked, nclocked);
	    if (strcmp(got, want) != 0)
		return REASON("%s record %u padded: %s\n  unpadded: %s",
			      ss ? "ss" : "ds", i, got, want);
	    /* The registers as the model sets them for every frame it
	     * receives, RX_TTCKI 0x1000 and RX_TTCKO 0, so the offset is
	     * present and is computed from the two. */
	    if (!has(l, "init_rxtofs=0") || !has(l, "init_rxttcki=4096") ||
		has(l, "init_ttck_ppm=-"))
		return REASON("%s record %u, the raw registers, wanted"
			      " init_rxtofs=0 init_rxttcki=4096: %s",
			      ss ? "ss" : "ds", i, l);
	    ppb = llround(-1e9 * (double)tofs / (double)ttcki);
	    snprintf(ppm, sizeof(ppm), "init_ttck_ppm=%s%lld.%03lld",
		     ppb < 0 ? "-" : "", llabs(ppb) / 1000, llabs(ppb) % 1000);
	    if (!has(l, ppm))
		return REASON("%s record %u, init_ttck_ppm is not -%ld/%ld"
			      " (%s): %s", ss ? "ss" : "ds", i, tofs, ttcki,
			      ppm, l);
	}
    }
    return NULL;
}

/* --len at the responder: a frame is padded to L only when it is
 * shorter, so its RESPONSE is max(14, L) octets on the medium and its
 * REPORT max(62, L), where without it they are 14 and 62; L is swept
 * across both frames' own lengths and either side of REPORT's. A padded
 * POLL and a padded FINAL are taken, their pad ignored; and the
 * exchange completes, the REPORT sent. */
static const char *
step_resp_payload(struct stub *s)
{
    static const struct { uint8_t len; size_t resp, report; } t[] = {
	{ 0,            12 + DW1000_CRC_LENGTH, 12 + 48 + DW1000_CRC_LENGTH },
	{ 14,           14,                     62                          },
	{ 20,           20,                     62                          },
	{ 61,           61,                     62                          },
	{ 62,           62,                     62                          },
	{ 63,           63,                     63                          },
	{ PAYLOAD_TEST, PAYLOAD_TEST,           PAYLOAD_TEST                },
	{ 127,          127,                    127                         },
    };

    for (size_t k = 0; k < sizeof(t) / sizeof(t[0]); k++) {
	struct dw1000_probe_twr_params p = *twr_params(1, false, 0);
	struct dw1000_probe_twr_resp_result r;
	const uint32_t xseq = 0x01020304u;
	const size_t   pad  = t[k].len;
	unsigned n;
	bool     all;

	p.len = t[k].len;
	pthread_mutex_lock(&s->lock);
	s->queued = s->sent = 0;
	s->peer        = PEER_OFF;
	s->ntx         = 0;
	s->final_after = true;
	s->final_xseq  = xseq;
	s->peer_pad    = pad;
	pthread_mutex_unlock(&s->lock);
	enqueue(s, "dwp", 'P', xseq, OWN_ADDR, PEER_ADDR,
		pad != 0 ? pad - DW1000_CRC_LENGTH : 12);

	nlines = 0;
	r = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);

	pthread_mutex_lock(&s->lock);
	s->queued = s->sent = 0;
	s->final_after = false;
	s->peer_pad    = 0;
	pthread_mutex_unlock(&s->lock);

	if (r.polled != 1 || r.answered != 1 || nlines != 2 ||
	    !has(lines[0], "heard=pf") || !has(lines[0], "sent=rt"))
	    return REASON("len %u: polled=%u answered=%u: %s",
			  (unsigned)t[k].len, (unsigned)r.polled,
			  (unsigned)r.answered, lines[0]);
	n = tx_frames(s, 'R', t[k].resp, &all);
	if (n != 1 || !all)
	    return REASON("len %u: %u RESPONSEs, not all of %zu octets",
			  (unsigned)t[k].len, n, t[k].resp);
	n = tx_frames(s, 'T', t[k].report, &all);
	if (n != 1 || !all)
	    return REASON("len %u: %u REPORTs, not all of %zu octets",
			  (unsigned)t[k].len, n, t[k].report);
    }
    return NULL;
}

/* A RESPONSE with the right exchange number and destination from a node
 * other than the peer is another responder's: dropped as drop_src, and
 * the exchange resolves on the peer's own RESPONSE, delivered on the
 * re-arm that follows. */
static const char *
step_init_foreign_src(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->resp_src = 0x0c;
    pthread_mutex_unlock(&s->lock);
    enqueue(s, "dwp", 'R', 0, OWN_ADDR, PEER_ADDR, 12);

    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);
    pthread_mutex_lock(&s->lock);
    s->resp_src = 0;
    pthread_mutex_unlock(&s->lock);

    if (r.attempted != 1 || r.ok != 1 || nlines != 2 ||
	strncmp(lines[1], "STATS ", 6) != 0)
	return REASON("attempted=%u ok=%u lines=%u",
		      r.attempted, r.ok, nlines);
    if (field(lines[1], "drop_src") != 1)
	return REASON("wanted drop_src=1, the RESPONSE of another source"
		      " dropped: %s", lines[1]);
    if (!has(lines[0], "status=ok"))
	return REASON("the exchange did not resolve: %s", lines[0]);
    return NULL;
}

/* A foreign frame taken between two waits, in the POLL's own send, is
 * examined by the wait that follows and counted once, as the drop it
 * is: rx_frames is the eight drops and the frames matched, two to an
 * exchange that resolves (RESPONSE, REPORT). An account that also
 * called it unwatched would hear one frame more than it was sent. */
static const char *
step_init_account(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;
    static const char *const drops[] = {
	"drop_unwatched", "drop_overrun", "drop_foreign", "drop_short",
	"drop_type", "drop_dst", "drop_src", "drop_seq",
    };
    long     sum = 0;
    unsigned i;

    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->gap_foreign = true;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 1 || r.ok != 1 || nlines != 2 ||
	strncmp(lines[1], "STATS ", 6) != 0)
	return REASON("attempted=%u ok=%u lines=%u",
		      r.attempted, r.ok, nlines);
    for (i = 0; i < sizeof(drops) / sizeof(drops[0]); i++) {
	long got = field(lines[1], drops[i]);

	if (got < 0)
	    return REASON("no %s: %s", drops[i], lines[1]);
	sum += got;
    }
    if (field(lines[1], "rx_frames") != 3 ||
	field(lines[1], "drop_foreign") != 1)
	return REASON("wanted rx_frames=3 drop_foreign=1: %s", lines[1]);
    if (field(lines[1], "rx_frames") != sum + 2 * field(lines[1], "ok"))
	return REASON("rx_frames=%ld, the drops %ld and 2 x ok=%ld: %s",
		      field(lines[1], "rx_frames"), sum,
		      field(lines[1], "ok"), lines[1]);
    return NULL;
}

/* A header-only frame addressed to another node, heard during the wait
 * for REPORT, the stand-in sending it in the REPORT's place: blamed on
 * its destination, the narrowest reason that fits, not on the REPORT
 * payload it lacks. */
static const char *
step_init_report_wait_dst(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->report_stray = true;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 1 || nlines != 2 ||
	strncmp(lines[1], "STATS ", 6) != 0)
	return REASON("attempted=%u lines=%u", r.attempted, nlines);
    if (field(lines[1], "drop_dst") != 1 ||
	field(lines[1], "drop_short") != 0)
	return REASON("wanted drop_dst=1 drop_short=0: %s", lines[1]);
    return NULL;
}

/* A negative warm-up is refused before anything is sent: the run's total
 * is warm-up plus count, and a negative warm-up would overflow the
 * saturation test. */
static const char *
step_init_negative_warmup(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_OFF, false);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, -1),
				  "T1", collect);
    if (!r.failed || r.attempted != 0 || nlines != 0)
	return REASON("warmup -1: failed=%d attempted=%u, %u lines",
		      (int)r.failed, r.attempted, nlines);
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, LONG_MIN),
				  "T1", collect);
    if (!r.failed || nlines != 0)
	return REASON("warmup LONG_MIN: failed=%d, %u lines",
		      (int)r.failed, nlines);
    return NULL;
}

/* Equal addresses: the initiator has no peer to range and refuses before
 * anything is sent; the responder takes no peer, answers whoever polls it
 * and runs as usual (here: nobody polls, so it ends with its STATS line). */
static const char *
step_equal_addresses(struct stub *s)
{
    struct dw1000_probe_twr_params p;
    struct dw1000_probe_twr_init_result ri;
    struct dw1000_probe_twr_resp_result rr;

    peer_set(s, PEER_OFF, false);
    p = *twr_params(1, false, 0);
    p.peer_addr = p.own_addr;
    nlines = 0;
    ri = dw1000_probe_twr_init_run(&dw, &p, "T1", collect);
    if (!ri.failed || ri.attempted != 0 || nlines != 0)
	return REASON("initiator, equal addresses: failed=%d attempted=%u, "
		      "%u lines", (int)ri.failed, ri.attempted, nlines);

    p.peer_addr = 0;
    nlines = 0;
    rr = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);
    if (rr.failed || nlines != 1 || strncmp(lines[0], "STATS ", 6) != 0)
	return REASON("responder, peer_addr 0: failed=%d, %u lines",
		      (int)rr.failed, nlines);

    p.peer_addr = p.own_addr;
    nlines = 0;
    rr = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);
    if (rr.failed || nlines != 1 || strncmp(lines[0], "STATS ", 6) != 0)
	return REASON("responder, peer_addr == own_addr: failed=%d, %u lines",
		      (int)rr.failed, nlines);
    return NULL;
}

/* The parameters' own check, with no frame: each refusal dw1000_probe_
 * twr_params_valid() lists, one at a time, and the defaults accepted;
 * equal addresses are no concern of it (the roles decide). */
static const char *
step_twr_params_valid(struct stub *s)
{
    struct dw1000_probe_twr_params ok = DW1000_PROBE_TWR_PARAMS_DEFAULT;
    struct dw1000_probe_twr_params p;

    (void)s;
    ok.own_addr  = OWN_ADDR;
    ok.peer_addr = PEER_ADDR;
    if (!dw1000_probe_twr_params_valid(&ok))
	return REASON("the defaults with distinct addresses were refused");
    p = ok;
    p.peer_addr = ok.own_addr;
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("equal addresses were refused by the params check");

#define REFUSED(what, assign)                                           \
    do {                                                                \
	p = ok;                                                           \
	p.assign;                                                         \
	if (dw1000_probe_twr_params_valid(&p))                            \
	    return REASON("%s was accepted", what);                       \
    } while (0)

    REFUSED("count 0",                  count = 0);
    REFUSED("count -1",                 count = -1);
    REFUSED("warmup -1",                warmup = -1);
    REFUSED("frame_timeout_us 0",       frame_timeout_us = 0);
    REFUSED("frame_timeout_us 65536",   frame_timeout_us = 65536U);
    REFUSED("gap_us 0",                 gap_us = 0);
    REFUSED("first_poll_timeout_us 0",  first_poll_timeout_us = 0);
    REFUSED("poll_timeout_us 0",        poll_timeout_us = 0);
    REFUSED("report_delay_us 0",        report_delay_us = 0);
    REFUSED("report_delay_cir_us 0",    report_delay_cir_us = 0);
    /* A gap the responder's wait for the next POLL cannot cover. */
    REFUSED("gap_us = poll_timeout_us", gap_us = ok.poll_timeout_us);
    /* A padded length shorter than the shortest frame, or past a
     * standard frame. */
    REFUSED("len 13",                   len = DW1000_PROBE_LEN_MIN - 1);
    REFUSED("len 128",                  len = DW1000_PROBE_LEN_MAX + 1);
    REFUSED("len 1",                    len = 1);
    /* A reply mode out of range, a value for `immediate`, and a reply
     * time below the host's setup or past the frame timeout less it. */
    REFUSED("reply __COUNT",            reply = DW1000_PROBE_REPLY__COUNT);
    REFUSED("immediate, 1 us",          reply_us = 1);
    REFUSED("lead 0 us",                reply = DW1000_PROBE_REPLY_LEAD);
    REFUSED("wait 0 us",                reply = DW1000_PROBE_REPLY_WAIT);
    p = ok;
    p.reply    = DW1000_PROBE_REPLY_LEAD;
    p.reply_us = DW1000_PROBE_TWR_REPLY_SETUP_US - 1;
    if (dw1000_probe_twr_params_valid(&p))
	return REASON("lead %u us was accepted", (unsigned)p.reply_us);
    p.reply_us = ok.frame_timeout_us - DW1000_PROBE_TWR_REPLY_SETUP_US + 1;
    if (dw1000_probe_twr_params_valid(&p))
	return REASON("lead %u us was accepted", (unsigned)p.reply_us);
    p.reply    = DW1000_PROBE_REPLY_WAIT;
    p.reply_us = DW1000_PROBE_TWR_REPLY_SETUP_US;
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("wait %u us was refused", (unsigned)p.reply_us);
    p.reply_us = ok.frame_timeout_us - DW1000_PROBE_TWR_REPLY_SETUP_US;
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("wait %u us was refused", (unsigned)p.reply_us);
#if !DW1000_WITH_ACCUMULATOR
    REFUSED("CIR mode without the accumulator", cir = true);
#endif
#undef REFUSED

    p = ok;
    p.frame_timeout_us = 65535U;
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("frame_timeout_us 65535 was refused");
    p = ok;
    p.len = DW1000_PROBE_LEN_MIN;
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("len %d was refused", DW1000_PROBE_LEN_MIN);
    p.len = DW1000_PROBE_LEN_MAX;
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("len %d was refused", DW1000_PROBE_LEN_MAX);
#if DW1000_WITH_ACCUMULATOR
    p = ok;
    p.cir = true;
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("CIR mode was refused with the accumulator");
    /* A listen before REPORT fits the pause REPORT waits, less the
     * margin: report_delay_cir_us single-sided under CIR,
     * report_delay_us otherwise. */
    p.ss                = true;
    p.listen_frame      = DW1000_PROBE_TWR_FRAME_REPORT;
    p.listen.listen_us  = ok.report_delay_cir_us -
			  DW1000_PROBE_TWR_LISTEN_MARGIN_US;
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("single-sided CIR, a listen of %" PRIu32 " us before"
		      " REPORT was refused", p.listen.listen_us);
    p.listen.listen_us++;
    if (dw1000_probe_twr_params_valid(&p))
	return REASON("single-sided CIR, a listen of %" PRIu32 " us before"
		      " REPORT was accepted", p.listen.listen_us);
    p.ss                = false;
    p.listen.listen_us  = ok.report_delay_us -
			  DW1000_PROBE_TWR_LISTEN_MARGIN_US + 1;
    if (dw1000_probe_twr_params_valid(&p))
	return REASON("double-sided CIR, a listen of %" PRIu32 " us before"
		      " REPORT was accepted", p.listen.listen_us);
    /* The longest gap single-sided under CIR: the longer pause before
     * REPORT leaves less than the double-sided default's, and it is
     * the one the params check holds to. */
    p = ok;
    p.ss  = true;
    p.cir = true;
    p.gap_us = dw1000_probe_twr_gap_max_us(&p);
    if (p.gap_us != dw1000_probe_twr_gap_max_us(&ok) -
		    (ok.report_delay_cir_us - ok.report_delay_us))
	return REASON("single-sided CIR, the longest gap %" PRIu32 " us",
		      p.gap_us);
    if (!dw1000_probe_twr_params_valid(&p))
	return REASON("single-sided CIR, a gap of %" PRIu32 " us was "
		      "refused", p.gap_us);
    p.gap_us++;
    if (dw1000_probe_twr_params_valid(&p))
	return REASON("single-sided CIR, a gap of %" PRIu32 " us was "
		      "accepted", p.gap_us);
#endif
    return NULL;
}

/* The reply time as the responder's TWRR line and its REPORT give it:
 * NULL when they say @p reply and @p reply_us, and REPORT's t_sr stands
 * as it must to its t_rp: for `lead`, the lead on the 512-tick grid plus
 * the antenna delay; for `wait`, at least the reply time. */
static const char *
reply_holds(struct stub *s, const char *line, dw1000_probe_reply_t reply,
	    uint32_t reply_us)
{
    const uint64_t mask = STUB_CLOCK_MASK;
    char     want[64];
    uint8_t  f[FRAME_MAX];
    size_t   len;
    uint64_t t_rp = 0, t_sr = 0;
    uint32_t us;
    unsigned b;

    if (reply == DW1000_PROBE_REPLY_IMMEDIATE)
	snprintf(want, sizeof(want), " reply=immediate reply_us=- ");
    else
	snprintf(want, sizeof(want), " reply=%s reply_us=%" PRIu32 " ",
		 dw1000_probe_reply_name(reply), reply_us);
    if (strstr(line, want) == NULL)
	return REASON("TWRR lacks '%s': %s", want, line);

    pthread_mutex_lock(&s->lock);
    len = s->report_len;
    memcpy(f, s->report_frame, sizeof(f));
    pthread_mutex_unlock(&s->lock);
    if (len < 12 + 48)
	return REASON("REPORT of %zu octets, wanted %d at least", len,
		      12 + 48);
    for (b = 0; b < 5; b++) {
	t_rp |= (uint64_t)f[12 + b] << (8 * b);
	t_sr |= (uint64_t)f[12 + 5 + b] << (8 * b);
    }
    us = (uint32_t)f[12 + 42] | ((uint32_t)f[12 + 43] << 8) |
	 ((uint32_t)f[12 + 44] << 16) | ((uint32_t)f[12 + 45] << 24);
    if (f[12 + 41] != (uint8_t)reply || us != reply_us)
	return REASON("REPORT says reply %u, %" PRIu32 " us; wanted %u, %"
		      PRIu32, (unsigned)f[12 + 41], us, (unsigned)reply,
		      reply_us);

    switch (reply) {
    case DW1000_PROBE_REPLY_LEAD: {
	const uint64_t dx = (t_rp + DW1000_USEC_TO_CLOCK((uint64_t)reply_us))
			    & mask;
	const uint64_t tx = ((dx & ~(uint64_t)0x1FF) +
			     cfgp->tx_antenna_delay) & mask;

	if (t_sr != tx)
	    return REASON("lead: t_sr %" PRIu64 ", wanted %" PRIu64
			  " (t_rp %" PRIu64 " plus the lead on the grid"
			  " plus the antenna delay)", t_sr, tx, t_rp);
	break;
    }
    case DW1000_PROBE_REPLY_WAIT:
	if (((t_sr - t_rp) & mask) <
	    DW1000_USEC_TO_CLOCK((uint64_t)reply_us))
	    return REASON("wait: t_sr - t_rp is %" PRIu64 " ticks, below"
			  " %" PRIu32 " us", (t_sr - t_rp) & mask, reply_us);
	break;
    case DW1000_PROBE_REPLY_IMMEDIATE:
    case DW1000_PROBE_REPLY__COUNT:
	break;
    }
    return NULL;
}

/* One responder run against one POLL, the stub stamping on the model's
 * clock, @p back_us behind it for the POLL, with a FINAL when double
 * sided; lines[] holds what it emitted. */
static struct dw1000_probe_twr_resp_result
resp_reply_run(struct stub *s, bool ss, dw1000_probe_reply_t reply,
	       uint32_t reply_us, uint32_t back_us)
{
    struct dw1000_probe_twr_params p = *twr_params(1, ss, 0);
    struct dw1000_probe_twr_resp_result r;

    p.reply    = reply;
    p.reply_us = reply_us;
    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer        = PEER_OFF;
    s->final_after = !ss;
    s->final_xseq  = 21;
    s->real_clock  = true;
    s->rx_back_us  = back_us;
    s->report_len  = 0;
    pthread_mutex_unlock(&s->lock);
    enqueue(s, "dwp", 'P', 21, OWN_ADDR, PEER_ADDR, 12);

    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->final_after = false;
    s->real_clock  = false;
    s->rx_back_us  = 0;
    pthread_mutex_unlock(&s->lock);
    return r;
}

/* The three reply modes, single and double sided: each exchange
 * completes, and its RESPONSE left when the mode says. */
static const char *
step_resp_reply(struct stub *s)
{
    static const struct { dw1000_probe_reply_t reply; uint32_t us; } t[] = {
	{ DW1000_PROBE_REPLY_IMMEDIATE, 0    },
	{ DW1000_PROBE_REPLY_LEAD,      8000 },
	{ DW1000_PROBE_REPLY_WAIT,      8000 },
    };

    for (int ss = 0; ss <= 1; ss++)
	for (size_t k = 0; k < sizeof(t) / sizeof(t[0]); k++) {
	    struct dw1000_probe_twr_resp_result r;
	    const char *why;

	    r = resp_reply_run(s, ss, t[k].reply, t[k].us, 0);
	    if (r.failed || r.polled != 1 || r.answered != 1 ||
		r.reply_late != 0 || nlines != 2 ||
		!has(lines[0], ss ? "heard=p" : "heard=pf") ||
		!has(lines[0], "sent=rt"))
		return REASON("%s %s: failed=%d polled=%u answered=%u"
			      " late=%u: %s", ss ? "ss" : "ds",
			      dw1000_probe_reply_name(t[k].reply),
			      (int)r.failed, (unsigned)r.polled,
			      (unsigned)r.answered, (unsigned)r.reply_late,
			      lines[0]);
	    if ((why = reply_holds(s, lines[0], t[k].reply, t[k].us)) != NULL)
		return REASON("%s %s: %s", ss ? "ss" : "ds",
			      dw1000_probe_reply_name(t[k].reply), why);
	}
    return NULL;
}

/* A `lead` whose start is already past, the POLL stamped 100 ms back:
 * the chip refuses it as too late, no RESPONSE leaves, and the run
 * counts it. */
static const char *
step_resp_reply_late(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;

    r = resp_reply_run(s, true, DW1000_PROBE_REPLY_LEAD, 8000, 100000);
    if (r.failed || r.polled != 1 || r.answered != 0 ||
	r.reply_late != 1 || nlines != 2 || !has(lines[0], "sent=none") ||
	!has(lines[0], "reply=lead"))
	return REASON("failed=%d polled=%u answered=%u late=%u: %s",
		      (int)r.failed, (unsigned)r.polled,
		      (unsigned)r.answered, (unsigned)r.reply_late,
		      lines[0]);
    return NULL;
}

/* The range with the airtime, on this radio: its floor and ceiling
 * taken, one past either refused, and a responder given one of those
 * refused before it emits anything. */
static const char *
step_resp_reply_range(struct stub *s)
{
    struct dw1000_probe_twr_params p = *twr_params(1, false, 0);
    struct dw1000_probe_twr_resp_result r;
    uint32_t lo, hi;

    (void)s;
    p.reply = DW1000_PROBE_REPLY_IMMEDIATE;
    if (!dw1000_probe_twr_reply_range(&dw, &p, &lo, &hi))
	return REASON("immediate refused");
    if (lo <= DW1000_PROBE_TWR_REPLY_SETUP_US ||
	hi != p.frame_timeout_us - lo)
	return REASON("range %" PRIu32 "..%" PRIu32 ": no airtime in it",
		      lo, hi);
    for (int mode = DW1000_PROBE_REPLY_LEAD;
	 mode <= DW1000_PROBE_REPLY_WAIT; mode++) {
	const struct { uint32_t us; bool ok; } t[] = {
	    { lo - 1, false }, { lo, true }, { hi, true }, { hi + 1, false },
	};

	p.reply = (dw1000_probe_reply_t)mode;
	for (size_t k = 0; k < sizeof(t) / sizeof(t[0]); k++) {
	    p.reply_us = t[k].us;
	    if (dw1000_probe_twr_reply_range(&dw, &p, NULL, NULL) != t[k].ok)
		return REASON("%s %" PRIu32 " us (range %" PRIu32 "..%"
			      PRIu32 "): %s", dw1000_probe_reply_name(p.reply),
			      p.reply_us, lo, hi,
			      t[k].ok ? "refused" : "accepted");
	}
    }
    p.reply    = DW1000_PROBE_REPLY_LEAD;
    p.reply_us = lo - 1;
    nlines = 0;
    r = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);
    if (!r.failed || r.polled != 0 || nlines != 0)
	return REASON("a lead below the floor ran: failed=%d, %u lines",
		      (int)r.failed, nlines);
    return NULL;
}

/* The initiator prints the reply mode REPORT brought, each of the
 * three. */
static const char *
step_init_reply(struct stub *s)
{
    static const struct {
	dw1000_probe_reply_t reply; uint32_t us; const char *want;
    } t[] = {
	{ DW1000_PROBE_REPLY_IMMEDIATE, 0,
	  " xseq=0 reply=immediate reply_us=- status=ok " },
	{ DW1000_PROBE_REPLY_LEAD,      8000,
	  " xseq=0 reply=lead reply_us=8000 status=ok "   },
	{ DW1000_PROBE_REPLY_WAIT,      12345,
	  " xseq=0 reply=wait reply_us=12345 status=ok "  },
    };

    for (size_t k = 0; k < sizeof(t) / sizeof(t[0]); k++) {
	struct dw1000_probe_twr_init_result r;

	peer_set(s, PEER_ANSWERS, false);
	pthread_mutex_lock(&s->lock);
	s->report_reply    = (uint8_t)t[k].reply;
	s->report_reply_us = t[k].us;
	pthread_mutex_unlock(&s->lock);
	nlines = 0;
	r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				      "T1", collect);
	peer_set(s, PEER_OFF, false);
	if (r.attempted != 1 || r.ok != 1 || nlines != 2 ||
	    strstr(lines[0], t[k].want) == NULL)
	    return REASON("%s: attempted=%u ok=%u: %s",
			  dw1000_probe_reply_name(t[k].reply), r.attempted,
			  r.ok, lines[0]);
    }
    return NULL;
}

/* Three frames, POLL, RESPONSE, REPORT: the single-sided estimate and
 * nothing that needs FINAL. */
static const char *
step_init_ss(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_ANSWERS, true);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(2, true, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 2 || r.ok != 2)
	return REASON("attempted=%u ok=%u, wanted 2 and 2",
		      r.attempted, r.ok);
    if (nlines != 3)
	return REASON("%u lines, wanted 2 records and a STATS", nlines);
    if (!has(lines[0], "status=ok") || !has(lines[0], "exchange=ss") ||
	has(lines[0], "ss_mm=-") || !has(lines[0], "t_sf=-") ||
	!has(lines[0], "t_rf=-") || !has(lines[0], "sym_mm=-"))
	return REASON("record: %s", lines[0]);
    return NULL;
}

/* The responder answers the POLL and never sends REPORT: no-report, and
 * no distance at all, every estimate needing t_sr. */
static const char *
step_init_no_report(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_NO_REPORT, false);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 1 || r.ok != 0 || nlines != 2)
	return REASON("attempted=%u ok=%u lines=%u",
		      r.attempted, r.ok, nlines);
    if (!has(lines[0], "status=no-report") || has(lines[0], "t_sp=-") ||
	has(lines[0], "t_rr=-") || has(lines[0], "t_sf=-") ||
	!has(lines[0], "t_sr=-") || !has(lines[0], "ss_mm=-"))
	return REASON("record: %s", lines[0]);
    return NULL;
}

/* A REPORT whose responder's die read was refused leaves the presence bit
 * clear: the record prints the responder's temperature and voltage as
 * absent, never as the zeros the frame carries. */
static const char *
step_init_no_die(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_ANSWERS, false);
    s->report_no_die = true;
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 1 || nlines != 2)
	return REASON("attempted=%u lines=%u", r.attempted, nlines);
    if (!has(lines[0], "status=ok") || !has(lines[0], "resp_temp=-") ||
	!has(lines[0], "resp_vbat=-") || has(lines[0], "resp_rx=-") ||
	!has(lines[0], "resp_die_pmsc=-"))
	return REASON("record: %s", lines[0]);
    return NULL;
}

/* A REPORT from a responder that sends no PMSC_STATE (bit 6 of the
 * presence word clear, bits 8-12 zero), the die read itself present:
 * the temperature and voltage print, the state is absent, not 0. */
static const char *
step_init_no_pmsc(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->report_no_pmsc = true;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 1 || nlines != 2)
	return REASON("attempted=%u lines=%u", r.attempted, nlines);
    if (!has(lines[0], "status=ok") || has(lines[0], "resp_temp=-") ||
	has(lines[0], "resp_vbat=-") || !has(lines[0], "resp_die_pmsc=-"))
	return REASON("record: %s", lines[0]);
    return NULL;
}

/* A double-sided exchange whose REPORT carries no t_rf (the responder ran
 * single-sided): no-t-rf, not bad-distance, with the single-sided
 * estimate still there. */
static const char *
step_init_no_t_rf(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_ANSWERS, false);
    s->report_no_rf = true;
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 1 || nlines != 2)
	return REASON("attempted=%u lines=%u", r.attempted, nlines);
    if (!has(lines[0], "status=no-t-rf") || !has(lines[0], "exchange=ds") ||
	has(lines[0], "ss_mm=-") || !has(lines[0], "t_rf=-"))
	return REASON("record: %s", lines[0]);

    /* ... and no-t-rf still when ss is past int32_t as well: the missing
     * t_rf comes first in the chain, ss being judged on its own. */
    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->report_no_rf  = true;
    s->report_far_sr = true;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 1 || nlines != 2)
	return REASON("ss far: attempted=%u lines=%u", r.attempted, nlines);
    if (!has(lines[0], "status=no-t-rf") || !has(lines[0], "ss_mm=-") ||
	!has(lines[0], "t_rf=-"))
	return REASON("ss far: record: %s", lines[0]);
    return NULL;
}

/* One exchange of three whose REPORT puts ss past int32_t: every instant
 * there and a distance absent, so bad-distance; and STATS ok= counts the
 * records whose status is ok, which that one is not. */
static const char *
step_init_bad_distance(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;
    long     nok = 0;
    unsigned i;

    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->report_far_sr = true;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(3, false, 0),
				  "T1", collect);
    peer_set(s, PEER_OFF, false);

    if (r.attempted != 3 || nlines != 4 ||
	strncmp(lines[3], "STATS ", 6) != 0)
	return REASON("attempted=%u lines=%u", r.attempted, nlines);
    if (!has(lines[0], "status=bad-distance") || !has(lines[0], "ss_mm=-") ||
	has(lines[0], "t_rf=-"))
	return REASON("the far record: %s", lines[0]);
    for (i = 0; i < 3; i++)
	if (has(lines[i], "status=ok"))
	    nok++;
    if (nok != 2)
	return REASON("%ld records ok, wanted 2: %s", nok, lines[1]);
    if (field(lines[3], "ok") != nok)
	return REASON("STATS ok=%ld, %ld records ok: %s",
		      field(lines[3], "ok"), nok, lines[3]);
    return NULL;
}

/* Nobody there: the POLL leaves and nothing answers. The initiator's
 * die read still happens, and with the receiver down (PMSC_STATE 1,
 * IDLE), the wait having timed out with it listening. */
static const char *
step_init_nobody(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;

    peer_set(s, PEER_OFF, false);
    nlines = 0;
    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect);

    if (r.attempted != 1 || r.ok != 0 || nlines != 2)
	return REASON("attempted=%u ok=%u lines=%u",
		      r.attempted, r.ok, nlines);
    if (!has(lines[0], "status=no-response") || has(lines[0], "t_sp=-") ||
	!has(lines[0], "t_rr=-") || has(lines[0], "init_temp=-") ||
	has(lines[0], "init_vbat=-") || has(lines[0], "init_die_pmsc=-") ||
	field(lines[0], "init_die_pmsc") != 1)
	return REASON("record: %s", lines[0]);
    return NULL;
}

/* The warm-up's exchanges write no record, and END counts them: two
 * answered in full are two uncounted_ok=; with nobody answering, two
 * uncounted_no_response=; with the REPORT withheld, neither. */
static const char *
step_init_uncounted_end(struct stub *s)
{
    static const struct {
	int peer; long ok, no_response; const char *what;
    } c[] = {
	{ PEER_ANSWERS,   2, 0, "answered" },
	{ PEER_OFF,       0, 2, "nobody" },
	{ PEER_NO_REPORT, 0, 0, "no REPORT" },
    };

    for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
	struct dw1000_probe_twr_init_result r;

	peer_set(s, c[i].peer, false);
	nlines = 0;
	end_line[0] = '\0';
	r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 2),
				      "T1", collect);
	peer_set(s, PEER_OFF, false);
	if (r.attempted != 1 || r.uncounted != 2 ||
	    r.uncounted_ok != (uint32_t)c[i].ok ||
	    r.uncounted_no_response != (uint32_t)c[i].no_response)
	    return REASON("%s: attempted=%u uncounted=%u uncounted_ok=%u"
			  " uncounted_no_response=%u, want 1 2 %ld %ld",
			  c[i].what, r.attempted, r.uncounted,
			  r.uncounted_ok, r.uncounted_no_response, c[i].ok,
			  c[i].no_response);
	if (field(end_line, "uncounted") != 2 ||
	    field(end_line, "uncounted_ok") != c[i].ok ||
	    field(end_line, "uncounted_no_response") != c[i].no_response ||
	    !has(end_line, "settle_exchanges=-"))
	    return REASON("%s: END %s", c[i].what, end_line);
    }
    return NULL;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* For step_stats_takes_held_frame(): the stub to deliver through, set
 * while the step's next line is to place the frame, and why placing it
 * failed, NULL if it did not. */
static struct stub *held_stub;
static const char  *held_why;
static uint32_t     held_status;

/* Bounds on the hook's wait for the frame to stand in SYS_STATUS, and on
 * the clean-up's waits for the model's threads. */
#define HELD_POLLS     2000
#define HELD_POLL_US   1000
#define HELD_DRAIN_MS  1000

/* The role's emit_line for that step: the line, then, once, on the
 * role's own thread after its last wait's pass, the receiver put up
 * (the initiator takes it down before its die read) and a foreign
 * frame with the interrupt line's edges held, waited for until it is
 * complete in the registers. Nothing has told the role of it when
 * this returns. */
static void
collect_then_held_frame(const char *line)
{
    struct sockaddr_un peer;
    socklen_t peerlen;
    uint8_t   f[12];
    unsigned  i;

    collect(line);
    if (held_stub == NULL)
	return;

    pthread_mutex_lock(&held_stub->lock);
    peer    = held_stub->rx_peer;
    peerlen = held_stub->rx_peerlen;
    pthread_mutex_unlock(&held_stub->lock);

    (void)dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE);
    dw1000_emulation_irq_hold(g_emulation, true);
    peer_header(f, 'P', 0);
    memcpy(f, "xyz", 3);
    stub_deliver(held_stub, &peer, peerlen, f, sizeof(f));
    held_stub = NULL;

    for (i = 0; i < HELD_POLLS; i++) {
	held_status = _dw1000_reg_read32(&dw, DW1000_REG_SYS_STATUS,
					 DW1000_OFF_NONE);
	if (held_status & DW1000_FLG_SYS_STATUS_RXFCG)
	    return;
	usleep(HELD_POLL_US);
    }
    held_why = "the frame did not complete";
}

/* A frame that completes, its edge not yet delivered, after the role's
 * last wait and before stats_emit() turns the receiver off is in the
 * STATS line: the event pass before dw1000_txrx_off() runs whether or
 * not a wake is latched. An initiator nobody answers, its frame wait
 * timeout held on the model's thread; the record line is the role's
 * last act before stats_emit(), and its emit_line puts the receiver up
 * and places the frame. */
static const char *
step_stats_takes_held_frame(struct stub *s)
{
    struct dw1000_probe_twr_init_result r;
    unsigned ran;
    bool     timer_held;
    bool     have_peer;

    peer_set(s, PEER_OFF, false);
    pthread_mutex_lock(&s->lock);
    have_peer = s->rx_peerlen != 0;
    pthread_mutex_unlock(&s->lock);
    if (!have_peer)
	return "no RX_CONFIG yet: nowhere to deliver the frame";

    nlines      = 0;
    held_why    = NULL;
    held_status = 0;
    held_stub   = s;
    dw1000_emulation_timer_hold(g_emulation, true);

    r = dw1000_probe_twr_init_run(&dw, twr_params(1, false, 0),
				  "T1", collect_then_held_frame);

    held_stub = NULL;
    ran        = dw1000_emulation_timer_actions(g_emulation);
    timer_held = dw1000_emulation_timer_wait_held(g_emulation, 0);
    dw1000_emulation_irq_hold(g_emulation, false);
    dw1000_emulation_timer_hold(g_emulation, false);
    if (timer_held &&
	!dw1000_emulation_timer_wait_actions(g_emulation, ran + 1,
					     HELD_DRAIN_MS))
	return "the held frame wait timeout did not run once released";
    if (!dw1000_emulation_irq_drain(g_emulation, HELD_DRAIN_MS))
	return "the held edges were not delivered once released";
    (void)dw1000_wait(0);

    if (held_why != NULL)
	return REASON("%s (SYS_STATUS 0x%08" PRIx32 ")", held_why,
		      held_status);
    if (r.attempted != 1 || nlines != 2 || strncmp(lines[1], "STATS ", 6) != 0)
	return REASON("attempted=%u lines=%u, wanted 1 and a record and a "
		      "STATS", (unsigned)r.attempted, nlines);
    if (field(lines[1], "rx_frames") != 1 ||
	field(lines[1], "drop_unwatched") != 1)
	return REASON("the frame completed before the off is not counted:"
		      " %s", lines[1]);
    return NULL;
}
#endif

/* A run past 65535 exchanges prints its true counts: the STATS line's
 * of=, ok= and rx_frames= are 32-bit, so a count that has gone past
 * the old 16-bit bound is not clamped or wrapped on the way out. A run
 * that long takes over twenty minutes at the role's fixed 20 ms gap, so
 * the counts are handed to the formatter directly. */
static const char *
step_init_count_wide(void)
{
    struct dw1000_probe_origin o = {
	.node = "T1", .role = DW1000_PROBE_ROLE_TWR_INIT, .run = "r",
    };
    struct dw1000_probe_stats st = {
	.driver_version = "x",
	.attempted      = 70000u,
	.ok             = 69999u,
	.rx_frames      = 200000u,
	.drop_seq       = 100000u,
    };
    char out[DW1000_PROBE_RECORD_MAX];

    dw1000_probe_stats_format(out, sizeof(out), &st, &o);
    if (field(out, "of") != 70000 || field(out, "ok") != 69999 ||
	field(out, "rx_frames") != 200000 || field(out, "drop_seq") != 100000)
	return REASON("counts past 65535 not printed as given: %s", out);
    return NULL;
}

/*----------------------------------------------------------------------*/
/* The roles a node runs alone                                          */
/*----------------------------------------------------------------------*/

/* The TEMP line's elapsed field, in tenths, or -1 if @p line is not
 * a TEMP line. */
static long
temp_elapsed_ds(const char *line)
{
    unsigned whole, tenth;

    if (sscanf(line, "TEMP elapsed_s=%u.%u ", &whole, &tenth) != 2)
	return -1;
    return (long)whole * 10 + tenth;
}

/* Every TEMP line later than the one before it: a reading falling due at
 * the very end of a run is the closing one, not a second line at the same
 * time (which is what the bench showed before it was fixed). */
static const char *
temp_lines_increase(void)
{
    long prev = -1;
    unsigned i;

    for (i = 0; i < nlines && i < LINES_MAX; i++) {
	long ds = temp_elapsed_ds(lines[i]);

	if (ds < 0)
	    continue;
	if (ds <= prev)
	    return REASON("line %u at %ld.%ld s, not after the one before: %s",
			  i, ds / 10, ds % 10, lines[i]);
	prev = ds;
    }
    return NULL;
}

static const char *
step_tx(struct stub *s)
{
    struct dw1000_probe_tx_result r;

    (void)s;
    nlines = 0;
    r = dw1000_probe_tx_run(&dw, 5, 2000, 0, 0,
			    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1", collect);

    if (r.attempted != 5 || r.started != 5 || r.completed != 5)
	return REASON("attempted=%u started=%u completed=%u, wanted 5 each",
		      (unsigned)r.attempted, (unsigned)r.started,
		      (unsigned)r.completed);
    if (nlines < 2 || nlines > LINES_MAX)
	return REASON("%u lines, wanted an opening and a closing TEMP",
		      nlines);
    if (temp_elapsed_ds(lines[0]) != 0)
	return REASON("first line is not TEMP at 0.0: %s", lines[0]);
    if (temp_elapsed_ds(lines[nlines - 1]) < 0)
	return REASON("last line is not TEMP: %s", lines[nlines - 1]);
    return NULL;
}

/* The tx role's --len: every frame on the medium the role's eight
 * octets and the CRC, 10, without it; with it, that PSDU length, the
 * eight octets first and zeros after them, and the SETUP line saying
 * len=; the largest jitter is the gap less that frame's airtime. */
static const char *
step_tx_len(struct stub *s)
{
    static const uint8_t lens[] = { 0, DW1000_PROBE_LEN_MIN, 60,
				    DW1000_PROBE_LEN_MAX };

    for (size_t k = 0; k < sizeof(lens) / sizeof(lens[0]); k++) {
	const size_t want = lens[k] != 0 ? lens[k] : 8 + DW1000_CRC_LENGTH;
	struct dw1000_probe_tx_result r;
	unsigned i, n;

	pthread_mutex_lock(&s->lock);
	s->ntx = 0;
	pthread_mutex_unlock(&s->lock);
	setup_line[0] = '\0';
	nlines = 0;
	r = dw1000_probe_tx_run(&dw, 3, 3000, 0, lens[k],
				DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				collect);
	if (r.failed || r.started != 3 || r.completed != 3)
	    return REASON("len %u: failed=%d started=%u completed=%u",
			  (unsigned)lens[k], (int)r.failed,
			  (unsigned)r.started, (unsigned)r.completed);
	pthread_mutex_lock(&s->lock);
	n = s->ntx;
	for (i = 0; i < n && i < TX_AT_MAX; i++)
	    if (s->tx_len[i] != want ||
		memcmp(s->tx_hdr[i], "PROBETX!\0\0\0\0",
		       want > 12 ? 12 : 8) != 0)
		break;
	pthread_mutex_unlock(&s->lock);
	if (n != 3 || i != n)
	    return REASON("len %u: %u frames, frame %u not %zu octets of "
			  "PROBETX! and zeros", (unsigned)lens[k], n, i,
			  want);
	if ((lens[k] != 0) != (strstr(setup_line, " len=") != NULL))
	    return REASON("len %u: SETUP %s", (unsigned)lens[k], setup_line);

	const uint64_t air = dw1000_tx_get_frame_airtime(&dw, want);
	const uint32_t air_us =
	    (uint32_t)((air * 1000000 + DW1000_TIME_CLOCK_HZ - 1)
		       / DW1000_TIME_CLOCK_HZ);
	if (dw1000_probe_tx_jitter_max_us(&dw, 20000, lens[k]) !=
	    20000 - air_us)
	    return REASON("len %u: the largest jitter is not the gap less "
			  "the %" PRIu32 " us airtime", (unsigned)lens[k],
			  air_us);
    }
    return NULL;
}

/* The tx role's jitter. Eight frames 20 ms apart, each up to the largest
 * jitter late in its slot: every frame goes out within its own slot,
 * the spacings between them spread over several milliseconds, where a
 * strict schedule keeps them within a fraction of one, and the run still
 * spans its seven gaps, give or take the jitter. The largest jitter is the
 * gap less the frame's airtime, rounded up to the microsecond, none when
 * the gap is not above it; one past the largest is refused before
 * anything is sent.
 */
static const char *
step_tx_jitter(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    const uint32_t gap = 20000;
    const unsigned n   = 8;
    uint64_t       at[TX_AT_MAX], lo = UINT64_MAX, hi = 0, m0;
    unsigned       got, i;

    const uint64_t air  = dw1000_tx_get_frame_airtime(&dw, 8 + DW1000_CRC_LENGTH);
    const uint32_t air_us =
	(uint32_t)((air * 1000000 + DW1000_TIME_CLOCK_HZ - 1)
		   / DW1000_TIME_CLOCK_HZ);
    const uint32_t max  = dw1000_probe_tx_jitter_max_us(&dw, gap, 0);

    if (max != gap - air_us)
	return REASON("largest jitter %" PRIu32 " us, want the gap less the"
		      " %" PRIu32 " us airtime", max, air_us);
    if (dw1000_probe_tx_jitter_max_us(&dw, air_us, 0) != 0)
	return "a jitter was allowed at a gap no longer than the airtime";

    pthread_mutex_lock(&s->lock);
    s->ntx = 0;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_tx_run(&dw, n, gap, max + 1, 0,
			    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1", collect);
    if (!r.failed || r.attempted != 0 ||
	r.refusal != DW1000_PROBE_TX_REFUSED_JITTER)
	return REASON("a jitter past the largest: failed=%d attempted=%u"
		      " refusal=%d, wanted refused for the jitter with nothing"
		      " sent", (int)r.failed, (unsigned)r.attempted,
		      (int)r.refusal);
    pthread_mutex_lock(&s->lock);
    got = s->ntx;
    pthread_mutex_unlock(&s->lock);
    if (got != 0)
	return REASON("a refused jitter: %u sends seen, wanted 0", got);

    pthread_mutex_lock(&s->lock);
    s->ntx = 0;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    m0 = host_us();
    r = dw1000_probe_tx_run(&dw, n, gap, max, 0,
			    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1", collect);
    pthread_mutex_lock(&s->lock);
    got = s->ntx;
    memcpy(at, s->tx_at, sizeof(at));
    pthread_mutex_unlock(&s->lock);

    if (r.failed || r.started != n || r.completed != n || got != n)
	return REASON("failed=%d started=%u completed=%u, %u sends seen,"
		      " wanted %u each", (int)r.failed, (unsigned)r.started,
		      (unsigned)r.completed, got, n);
    /* Each frame in its own slot: never before the slot's start, and not
     * past its start and the jitter, give or take what the run takes to
     * start (the 50 ms is the same allowance as the span's). */
    for (i = 0; i < n; i++) {
	const uint64_t from = m0 + (uint64_t)i * gap;

	if (at[i] < from || at[i] > from + max + 50000)
	    return REASON("frame %u at %" PRId64 " us into the run, wanted"
			  " within [%" PRIu64 ", %" PRIu64 "] of its slot",
			  i, (int64_t)(at[i] - m0), (uint64_t)i * gap,
			  (uint64_t)i * gap + max + 50000);
    }
    for (i = 1; i < n; i++) {
	const uint64_t d = at[i] - at[i - 1];
	if (d < lo) lo = d;
	if (d > hi) hi = d;
    }
    if (hi - lo < 3000)
	return REASON("spacings from %" PRIu64 " to %" PRIu64 " us: a %"
		      PRIu32 " us jitter left them within 3 ms", lo, hi,
		      max);
    const uint64_t span = at[n - 1] - at[0];
    if (span + max < (n - 1) * gap || span > (n - 1) * gap + max + 50000)
	return REASON("%u frames over %" PRIu64 " us, wanted %u gaps of %"
		      PRIu32 " us give or take %" PRIu32, n, span, n - 1,
		      gap, max);
    return NULL;
}

/* The tx role's count of frames behind their slot. Ten frames 20 ms
 * apart: run alone, none is behind. With the role's thread held 45 ms
 * in the fifth completion (the frame due at 80 ms), the frame due at
 * 100 ms comes to its send some 25 ms late, past the gap less the
 * airtime, and is counted, and the furthest is past that slack too.
 */
static const char *
step_tx_behind(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    const uint32_t   gap   = 20000;
    const unsigned   n     = 10;

    (void)s;
    const uint64_t air  = dw1000_tx_get_frame_airtime(&dw, 8 + DW1000_CRC_LENGTH);
    const uint32_t air_us =
	(uint32_t)((air * 1000000 + DW1000_TIME_CLOCK_HZ - 1)
		   / DW1000_TIME_CLOCK_HZ);

    nlines = 0;
    r = dw1000_probe_tx_run(&dw, n, gap, 0, 0, DW1000_PROBE_SAMPLE_INTERVAL_MS,
			    "T1", collect);
    if (r.failed || r.started != n)
	return REASON("alone: failed=%d started=%u, wanted %u started",
		      (int)r.failed, (unsigned)r.started, n);
    if (r.behind_slack_us != gap - air_us)
	return REASON("slack %" PRIu32 " us, wanted the gap less the %"
		      PRIu32 " us airtime", r.behind_slack_us, air_us);
    if (r.behind != 0)
	return REASON("alone: %" PRIu32 " frames behind their slot, the"
		      " furthest %" PRIu32 " us, wanted none", r.behind,
		      r.behind_max_us);

    stall.skip    = 4;
    stall.hold_us = 45000;
    stall.armed   = true;
    nlines = 0;
    r = dw1000_probe_tx_run(&dw, n, gap, 0, 0, DW1000_PROBE_SAMPLE_INTERVAL_MS,
			    "T1", collect);
    stall.armed = false;
    if (r.failed || r.attempted != n)
	return REASON("stalled: failed=%d attempted=%u, wanted %u attempted",
		      (int)r.failed, (unsigned)r.attempted, n);
    if (r.behind < 1 || r.behind_max_us <= r.behind_slack_us)
	return REASON("stalled: %" PRIu32 " frames behind, the furthest %"
		      PRIu32 " us, wanted at least one past the %" PRIu32
		      " us slack", r.behind, r.behind_max_us, r.behind_slack_us);
    return NULL;
}

/* A tx run behind its slots still samples. At gap 0 every slot has
 * passed when the run reaches it, so a wait that gave up at a past
 * deadline before looking for a due sample would emit the opening and
 * the closing TEMP lines only. 20000 frames sampled every 5 ms run for
 * far more than three intervals, and must carry more than two lines. */
static const char *
step_tx_behind_samples(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    const uint32_t  interval_ms = 5;
    struct timespec t0, t1;

    (void)s;
    nlines = 0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    r = dw1000_probe_tx_run(&dw, 20000, 0, 0, 0, interval_ms, "T1", collect);
    clock_gettime(CLOCK_MONOTONIC, &t1);

    const long ran_ms = (long)(t1.tv_sec - t0.tv_sec) * 1000 +
			(t1.tv_nsec - t0.tv_nsec) / 1000000;
    if (r.failed || r.attempted != 20000)
	return REASON("failed=%d attempted=%u, wanted 20000 attempted",
		      (int)r.failed, (unsigned)r.attempted);
    if (ran_ms <= 3 * (long)interval_ms)
	return REASON("ran %ld ms, not past three %" PRIu32 " ms intervals",
		      ran_ms, interval_ms);
    if (nlines <= 2)
	return REASON("%u TEMP lines over %ld ms sampled every %" PRIu32
		      " ms, wanted more than the opening and closing ones",
		      nlines, ran_ms, interval_ms);
    return NULL;
}

/* What the medium had been asked to send when each line was emitted,
 * and when, for the step that orders a sample against the sends. */
#define ORDER_MAX 64

static struct stub *order_stub;
static unsigned     order_ntx[ORDER_MAX];
static uint64_t     order_at[ORDER_MAX];
static unsigned     norder;

static void
collect_order(const char *line)
{
    if (norder < ORDER_MAX) {
	pthread_mutex_lock(&order_stub->lock);
	order_ntx[norder] = order_stub->ntx;
	pthread_mutex_unlock(&order_stub->lock);
	order_at[norder] = host_us();
    }
    norder++;
    collect(line);
}

/* A sample due at a slot is taken after that slot's send, not before
 * it: a read there would make the send late by the read. Six frames 50
 * ms apart, sampled every 90 ms; the second completion is held 70 ms.
 * The wait for the third frame's slot (100 ms) takes that completion
 * before the sample falls due (90 ms) and comes out of the hold past
 * the slot (at 120 ms or later) with the sample due there. The first
 * line emitted after the hold must find the medium already asked for
 * the third frame.
 *
 * The hold must begin before the sample falls due: begun later, it was
 * taken after the second send, whose own sample is rightly read before
 * the third, and the attempt judged nothing. The sample falls due an
 * interval after the run's opening reading, so no earlier than an
 * interval after the run was called; a hold that does not begin before
 * that is a host held up past a 40 ms margin, and the attempt is made
 * once more, as flags_at_instant_once() in tests/emulation/timing.c
 * does. */
#define SAMPLE_SEND_N           6
#define SAMPLE_SEND_GAP_US      50000u
#define SAMPLE_SEND_INTERVAL_MS 90u
#define SAMPLE_SEND_HOLD_US     70000u

static const char *
sample_after_send_once(struct stub *s, bool *missed)
{
    struct dw1000_probe_tx_result r;
    const unsigned n = SAMPLE_SEND_N;
    unsigned       i;

    *missed = false;
    pthread_mutex_lock(&s->lock);
    s->ntx = 0;
    pthread_mutex_unlock(&s->lock);
    order_stub     = s;
    norder         = 0;
    nlines         = 0;
    stall.skip     = 1;
    stall.hold_us  = SAMPLE_SEND_HOLD_US;
    stall.began_us = 0;
    stall.ended_us = 0;
    stall.armed    = true;
    const uint64_t due_min = host_us() + SAMPLE_SEND_INTERVAL_MS * 1000u;
    r = dw1000_probe_tx_run(&dw, n, SAMPLE_SEND_GAP_US, 0, 0,
			    SAMPLE_SEND_INTERVAL_MS, "T1", collect_order);
    stall.armed = false;
    if (r.failed || r.attempted != n || stall.ended_us == 0)
	return REASON("failed=%d attempted=%u held=%d, wanted %u attempted"
		      " and the hold taken", (int)r.failed,
		      (unsigned)r.attempted, stall.ended_us != 0, n);
    if (stall.began_us >= due_min) {
	*missed = true;
	return NULL;
    }
    for (i = 0; i < norder && i < ORDER_MAX; i++)
	if (order_at[i] >= stall.ended_us)
	    break;
    if (i == norder || i == ORDER_MAX)
	return "no line emitted after the hold";
    if (order_ntx[i] < 3)
	return REASON("the first line after the hold came with %u sends"
		      " made: a sample was read between the third slot and"
		      " its send", order_ntx[i]);
    return NULL;
}

static const char *
step_tx_sample_after_send(struct stub *s)
{
    bool        missed;
    const char *why = sample_after_send_once(s, &missed);

    if (why == NULL && missed)
	why = sample_after_send_once(s, &missed);
    if (why == NULL && missed)
	why = "the hold began past the sample's due time twice: the host"
	      " was held up too long for the step to tell anything";
    return why;
}

/* A slot already overdue when its wait begins still has the previous
 * send's completion taken before its send. At gap 0 every slot is
 * overdue. The stub sends each completion before it answers the send's
 * request, so every completion is raised on the chip before the next
 * slot's pass, and none can reach it between that pass and the send: a
 * send made without a pass first takes it over unreported, and the run
 * counts nearly every frame consumed; with the pass, every frame is
 * started and completed, none consumed and none refused as busy. */
static const char *
step_tx_overdue_completes(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    const unsigned n = 200;

    pthread_mutex_lock(&s->lock);
    s->done_first = true;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    r = dw1000_probe_tx_run(&dw, n, 0, 0, 0, DW1000_PROBE_SAMPLE_INTERVAL_MS,
			    "T1", collect);
    pthread_mutex_lock(&s->lock);
    s->done_first = false;
    pthread_mutex_unlock(&s->lock);

    if (r.failed || r.attempted != n)
	return REASON("failed=%d attempted=%u, wanted %u attempted",
		      (int)r.failed, (unsigned)r.attempted, n);
    if (r.started != n || r.completed != n || r.consumed != 0 ||
	r.busy != 0)
	return REASON("started=%u completed=%u consumed=%u busy=%u, wanted"
		      " %u started and completed, none consumed or busy",
		      (unsigned)r.started, (unsigned)r.completed,
		      (unsigned)r.consumed, (unsigned)r.busy, n);
    return NULL;
}

/* A completion whose edge was lost is taken before the next send. With
 * no edge at all, the wait for each slot ends on its timeout, a few
 * milliseconds after the last pass: the previous send, over on the
 * chip, is still pending in the driver's record until a pass sights
 * it, and a send made without that pass takes its completion over or
 * is refused as busy. Every frame is then started and completed, none
 * consumed. */
static const char *
step_tx_edge_lost(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    const unsigned n = 10;

    (void)s;
    nlines = 0;
    atomic_store(&edges_lost, true);
    r = dw1000_probe_tx_run(&dw, n, 5000, 0, 0,
			    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1", collect);
    atomic_store(&edges_lost, false);
    if (r.failed || r.attempted != n)
	return REASON("failed=%d attempted=%u, wanted %u attempted",
		      (int)r.failed, (unsigned)r.attempted, n);
    if (r.started != n || r.completed != r.started || r.consumed != 0 ||
	r.busy != 0)
	return REASON("started=%u completed=%u consumed=%u busy=%u, wanted"
		      " %u started and completed, none consumed or busy",
		      (unsigned)r.started, (unsigned)r.completed,
		      (unsigned)r.consumed, (unsigned)r.busy, n);
    return NULL;
}

/* A send at gap 0 behind a frame still on the air is refused as busy,
 * and refused before it writes anything: the frame on the air keeps its
 * bytes (Errata TX-2). The stub holds every completion back, so the
 * first frame never ends: it is the only one the medium is asked to
 * send, every later attempt is counted busy, none refused, and nothing
 * completes. The model copies the frame at its start, so a write under
 * it would not show here; what this holds is the count. */
static const char *
step_tx_on_air(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    const unsigned n = 4;
    unsigned       ntx;
    uint64_t       first;

    pthread_mutex_lock(&s->lock);
    s->hold_tx_done = true;
    s->ntx          = 0;
    pthread_mutex_unlock(&s->lock);

    nlines = 0;
    r = dw1000_probe_tx_run(&dw, n, 0, 0, 0, DW1000_PROBE_SAMPLE_INTERVAL_MS,
			    "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->hold_tx_done = false;
    ntx             = s->ntx;
    first           = s->tx_stamp[0];
    pthread_mutex_unlock(&s->lock);
    /* The held frame ends here, and no completion is left to come. */
    dw1000_txrx_off(&dw);

    if (r.failed || r.attempted != n)
	return REASON("failed=%d attempted=%u, wanted %u attempted",
		      (int)r.failed, (unsigned)r.attempted, n);
    if (r.started != 1 || r.busy != n - 1 || r.refused != 0 ||
	r.completed != 0)
	return REASON("started=%u busy=%u refused=%u completed=%u, wanted"
		      " 1 started, %u busy, none refused or completed",
		      (unsigned)r.started, (unsigned)r.busy,
		      (unsigned)r.refused, (unsigned)r.completed, n - 1);
    if (ntx != 1)
	return REASON("the medium was asked to send %u frames, wanted 1",
		      ntx);
    /* "PROBE", little-endian, as the stub reads a frame's first five
     * bytes. */
    if (first != 0x45424F5250ull)
	return REASON("the frame on the air begins 0x%010" PRIx64
		      ", not \"PROBE\"", first);
    return NULL;
}

/* The tx role's samples between the sends. A sample falls due while a
 * send is pending, often right after one returns, and is put off until
 * the send is over rather than read through it: delayed sends 3 ms ahead
 * of each slot, 5 ms apart, leave 2 ms of every 5 to read in, and a 1.5 s
 * run sampled every 200 ms must still carry a sample each interval beside
 * the opening and closing ones. None of the reads writes the chip's RF or SAR
 * registers while a send waits or is on the air, which the model counts.
 */
static const char *
step_dsend_samples_between_sends(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    const struct dw1000_probe_dsend_params lead = { .lead_us = 3000 };
    unsigned i, mid = 0;

    (void)s;
    nlines = 0;
    r = dw1000_probe_dsend_run(&dw, 300, 5000, &lead, 200, "T1",
				    collect);
    if (r.failed || r.started + r.late + r.busy + r.refused != r.attempted)
	return REASON("failed=%d attempted=%u started=%u", (int)r.failed,
		      (unsigned)r.attempted, (unsigned)r.started);
    if (r.started == 0)
	return "no frame was started, so no read was beside a send";
    if (dw1000_emulation_rf_writes_in_send(g_emulation) != 0)
	return REASON("%u writes to RF_CONF or TC_SARC during a send,"
		      " wanted 0",
		      dw1000_emulation_rf_writes_in_send(g_emulation));
    for (i = 1; i + 1 < nlines; i++)
	if (temp_elapsed_ds(lines[i]) > 0)
	    mid++;
    if (mid < 3)
	return REASON("%u samples between the opening and the closing one"
		      " over 1.5 s, wanted 3 at least", mid);
    return NULL;
}

/* The timestamps of @p n delayed frames the stub received, against when
 * each could have been dated. A frame carries its send time, the read that
 * dated it plus the lead rounded up to DX_TIME's 512 ticks, and the
 * antenna delay; so the read is the timestamp less those two, within the
 * rounding. It cannot precede the frame's slot, @p c0 (the device clock
 * before the run) plus i gaps, and cannot follow the clock at which the
 * request reached the stub. NULL when every one holds. */
static const char *
delayed_stamps_hold(struct stub *s, uint64_t c0, unsigned n, uint32_t gap_us,
		    uint32_t lead_us)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const uint64_t half = 1ull << (DW1000_TIME_CLOCK_BITS - 1);
    const uint64_t lead = DW1000_USEC_TO_CLOCK((uint64_t)lead_us);
    const uint64_t gap  = DW1000_USEC_TO_CLOCK((uint64_t)gap_us);
    uint64_t       clk[TX_AT_MAX], stamp[TX_AT_MAX];
    unsigned       got, i;

    pthread_mutex_lock(&s->lock);
    got = s->ntx;
    memcpy(clk, s->tx_clk, sizeof(clk));
    memcpy(stamp, s->tx_stamp, sizeof(stamp));
    pthread_mutex_unlock(&s->lock);

    if (got != n)
	return REASON("%u sends seen, wanted %u", got, n);
    for (i = 0; i < n; i++) {
	const uint64_t read = (stamp[i] - cfgp->tx_antenna_delay - lead)
			      & mask;
	const uint64_t slot = (c0 + i * gap) & mask;

	if (((read - slot) & mask) >= half)
	    return REASON("frame %u: dated %" PRIu64 " ticks before its slot",
			  i, (slot - read) & mask);
	if (((clk[i] + (DW1000_CLOCK_MIN - 1) - read) & mask) >= half)
	    return REASON("frame %u: dated %" PRIu64 " ticks after the"
			  " request reached the medium", i,
			  (read - clk[i]) & mask);
    }
    return NULL;
}

/* The delayed tx role: every frame a delayed send carrying its
 * timestamp, on the schedule, the driver's too-late counters zeroed when
 * it starts and holding its own sends at its end. With room, nothing is
 * late. With a lead a microsecond past the airtime, every first attempt
 * is late, far less than any host takes to reach TXSTRT; the retry, half
 * as long again, may get the frame out, and what it does not is the
 * role's late count. The frames are 20 ms apart, so that a stall of a
 * loaded host, a few milliseconds, cannot make one busy: 5 ms apart, a
 * 2 ms lead would leave under 3 ms.
 */
static const char *
step_dsend(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    dw1000_tx_late_counters_t     c;
    const uint32_t tight =
	(uint32_t)DW1000_CLOCK_TO_USEC(dw1000_tx_get_preamble_airtime(&dw)) + 1;
    const struct dw1000_probe_dsend_params roomy   = { .lead_us = 2000 };
    const struct dw1000_probe_dsend_params tight_p = { .lead_us = tight };
    const char *why;
    uint64_t    c0;

    pthread_mutex_lock(&s->lock);
    s->ntx = 0;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    c0 = dw1000_emulation_clock();
    r = dw1000_probe_dsend_run(&dw, 5, 20000, &roomy,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    if (r.attempted != 5 || r.started != 5 || r.late != 0 ||
	r.completed != 5)
	return REASON("2 ms lead: attempted=%u started=%u late=%u"
		      " completed=%u, wanted 5 5 0 5",
		      (unsigned)r.attempted, (unsigned)r.started,
		      (unsigned)r.late, (unsigned)r.completed);
    dw1000_tx_get_late_counters(&dw, &c);
    if (c.sends != 5 || c.late_first != 0 || c.late_retry != 0)
	return REASON("2 ms lead: the driver counted sends %" PRIu32
		      " late first %" PRIu32 " late retry %" PRIu32
		      ", wanted 5 0 0", c.sends, c.late_first, c.late_retry);
    if ((why = delayed_stamps_hold(s, c0, 5, 20000, 2000)) != NULL)
	return REASON("2 ms lead: %s", why);
    if (nlines < 2 || nlines > LINES_MAX ||
	temp_elapsed_ds(lines[0]) != 0 ||
	temp_elapsed_ds(lines[nlines - 1]) < 0)
	return REASON("%u lines, wanted an opening and a closing TEMP",
		      nlines);

    nlines = 0;
    r = dw1000_probe_dsend_run(&dw, 5, 20000, &tight_p,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    dw1000_tx_get_late_counters(&dw, &c);
    if (c.sends != 5 || c.late_first != 5)
	return REASON("%" PRIu32 " us lead: the driver counted sends %"
		      PRIu32 " late first %" PRIu32 ", wanted 5 5 (the"
		      " counters zeroed at the start)", tight, c.sends,
		      c.late_first);
    if (r.attempted != 5 || r.late != c.late_retry ||
	r.started + r.late != 5 || r.completed != r.started)
	return REASON("%" PRIu32 " us lead: attempted=%u started=%u late=%u"
		      " completed=%u, late retries %" PRIu32, tight,
		      (unsigned)r.attempted, (unsigned)r.started,
		      (unsigned)r.late, (unsigned)r.completed, c.late_retry);
    return NULL;
}

/* Every attempt is counted once: started, late, busy or refused. */
static bool
all_counted(const struct dw1000_probe_tx_result *r)
{
    return r->started + r->late + r->busy + r->refused == r->attempted;
}

/* Whether this host gives a thread of the process a real-time priority,
 * as the stress asks for its own: a scratch thread at the lowest
 * SCHED_FIFO priority, started and joined. */
static void *
scratch_entry(void *arg)
{
    return arg;
}

static bool
realtime_available(void)
{
    struct sched_param sp;
    pthread_attr_t     attr;
    pthread_t          th;
    int                rc;

    sp.sched_priority = sched_get_priority_min(SCHED_FIFO);
    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    pthread_attr_setschedparam(&attr, &sp);
    rc = pthread_create(&th, &attr, scratch_entry, NULL);
    pthread_attr_destroy(&attr);
    if (rc != 0)
	return false;
    pthread_join(th, NULL);
    return true;
}

/* The TEMP lines of lines[]. */
static unsigned
temp_lines(void)
{
    unsigned n = 0;

    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], "TEMP ", 5) == 0)
	    n++;
    return n;
}

/* dsend --io takes a sample due after a send alone, and only when its
 * read, the millisecond with the receiver down and SOLO_IO_GUARD_US end
 * before the next slot. Sent at once, a 1.2 ms gap leaves no room, the
 * read alone being 1.4 ms: the opening and closing samples only, with
 * one due every 5 ms, however many sends a loaded host started. A 10 ms
 * gap leaves room: samples between the sends, and every send started. */
static const char *
step_dsend_io_guard(struct stub *s)
{
    const struct dw1000_probe_dsend_params io = { .io = DW1000_PROBE_IO_KEEP };
    const uint8_t keep_on = cfgp->rx_keep_on;
    struct dw1000_probe_tx_result r;
    const char *why = NULL;
    unsigned n;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    cfgp->rx_keep_on = 1;

    nlines = 0;
    r = dw1000_probe_dsend_run(&dw, 60, 1200, &io, 5, "T1", collect);
    n = temp_lines();
    if (r.failed || n != 2)
	why = REASON("a 1.2 ms gap: failed=%d, %u TEMP lines, wanted 0 2",
		     (int)r.failed, n);

    nlines = 0;
    r = dw1000_probe_dsend_run(&dw, 15, 10000, &io, 5, "T1", collect);
    n = temp_lines();
    if (why == NULL && (r.failed || r.started != 15 || n < 6))
	why = REASON("a 10 ms gap: failed=%d started=%u, %u TEMP lines,"
		     " wanted 0 15 and 6 or more", (int)r.failed,
		     (unsigned)r.started, n);

    cfgp->rx_keep_on = keep_on;
    return why;
}

/* The delayed tx role under its two loads, and how it counts. Without
 * io, frames waiting for the node are not heard. io: refused without
 * the driver's keep-on; with it, heard for the whole run, more frames
 * than sends, while the sends still all go out; the stacks' way, the
 * callbacks re-arming, hears a second frame after the first. A gap
 * shorter than the lead: sends refused as busy, every attempt counted
 * once. cpu: where the host gives a real-time priority, a stress runs
 * beside every send and is gone after, the caller on the processors it
 * had; where it does not, the stress cannot be had and the run fails
 * before anything is sent; and one no host can give (busy not below the
 * period) fails it the same.
 */
static const char *
step_dsend_load(struct stub *s)
{
    const struct dw1000_probe_dsend_params base = { .lead_us = 2000 };
    const struct dw1000_probe_dsend_params io  = { .lead_us = 2000,
							.io = DW1000_PROBE_IO_KEEP };
    const struct dw1000_probe_dsend_params rearm = { .lead_us = 2000,
							  .io = DW1000_PROBE_IO_REARM };
    const struct dw1000_probe_dsend_params cpu = { .lead_us = 2000,
							.cpu_busy_us = 200,
							.cpu_period_us = 1000 };
    const struct dw1000_probe_dsend_params bad = { .lead_us = 2000,
							.cpu_busy_us = 1000,
							.cpu_period_us = 1000 };
    struct dw1000_probe_tx_result r;
#if defined(HAVE_AFFINITY)
    cpus_t   cpus_before, cpus_after;
#endif
    bool     realtime;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    enqueue(s, "xyz", 'P', 0, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "xyz", 'P', 1, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "xyz", 'P', 2, OWN_ADDR, PEER_ADDR, 12);

    nlines = 0;
    r = dw1000_probe_dsend_run(&dw, 3, 3 * STUB_DELIVER_GAP_US, &base,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    pthread_mutex_lock(&s->lock);
    unsigned taken = s->sent;
    pthread_mutex_unlock(&s->lock);
    if (r.failed || r.attempted != 3 || r.started != 3 || r.received != 0 ||
	taken != 0 || !all_counted(&r))
	return REASON("baseline: failed=%d attempted=%u started=%u"
		      " received=%u, %u frame(s) taken, wanted 0 3 3 0 0",
		      (int)r.failed, (unsigned)r.attempted,
		      (unsigned)r.started, (unsigned)r.received, taken);

    /* io wants the driver's keep-on: without it the run is refused, not
     * run under a load it does not apply. */
    nlines = 0;
    cfgp->rx_keep_on = 0;
    r = dw1000_probe_dsend_run(&dw, 3, 3 * STUB_DELIVER_GAP_US, &io,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    if (!r.failed || r.attempted != 0 ||
	r.refusal != DW1000_PROBE_TX_REFUSED_IO_KEEP)
	return REASON("io without keep-on: failed=%d attempted=%u refusal=%d,"
		      " wanted refused for keep-on with nothing sent",
		      (int)r.failed, (unsigned)r.attempted, (int)r.refusal);

    /* With it, the receiver is up for the whole run: more frames are
     * heard than there are sends, which one frame per send could not
     * give. The stub delivers one frame per STUB_DELIVER_GAP_US, and a
     * frame arriving while the node's own is waiting or on the air is
     * lost, as on a half-duplex radio, so each gap is six deliveries
     * long: several land clear of the sends. */
    for (uint8_t seq = 3 ; seq < 8 ; seq++)
	enqueue(s, "xyz", 'P', seq, OWN_ADDR, PEER_ADDR, 12);
    nlines = 0;
    cfgp->rx_keep_on = 1;
    r = dw1000_probe_dsend_run(&dw, 3, 6 * STUB_DELIVER_GAP_US, &io,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    /* A delivery the stub is still pacing lands now, on a receiver that
     * is off, rather than in the next step; and nothing stays queued.
     * The policy changes only after it has, with nothing in flight. */
    dw1000_sleep(2 * STUB_DELIVER_GAP_US);
    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    if (r.failed || r.attempted != 3 || r.started != 3 || r.late != 0 ||
	r.completed != 3 || r.received <= 3 || r.received > 8 ||
	!all_counted(&r))
	return REASON("io: failed=%d attempted=%u started=%u late=%u"
		      " completed=%u received=%u, wanted 0 3 3 0 3 4..8",
		      (int)r.failed, (unsigned)r.attempted,
		      (unsigned)r.started, (unsigned)r.late,
		      (unsigned)r.completed, (unsigned)r.received);

    /* The stacks's way, the callbacks re-arming: refused under keep-on,
     * which would make it the driver's way; run without it, the probe's
     * callbacks re-arming after a frame heard and after every send, and
     * a wrapper on rx_ok counting what they hear. A second frame heard
     * is a frame heard after a re-arm, which nothing but the callbacks
     * gave. Both changes are made with no
     * delivery in flight: the receiver has been off since the run above
     * ended, and the refused run does not start it. */
    nlines = 0;
    cfgp->rx_keep_on = 1;
    r = dw1000_probe_dsend_run(&dw, 3, 3 * STUB_DELIVER_GAP_US, &rearm,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    cfgp->rx_keep_on = 0;
    if (!r.failed || r.attempted != 0)
	return REASON("rearm under keep-on: failed=%d attempted=%u, wanted 1 0",
		      (int)r.failed, (unsigned)r.attempted);
    for (uint8_t seq = 0 ; seq < 6 ; seq++)
	enqueue(s, "xyz", 'P', seq, OWN_ADDR, PEER_ADDR, 12);
    nlines = 0;
    rearm_heard = 0;
    cfgp->cb.rx_ok    = cb_rx_ok_rearm;
    r = dw1000_probe_dsend_run(&dw, 3, 6 * STUB_DELIVER_GAP_US, &rearm,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    dw1000_sleep(2 * STUB_DELIVER_GAP_US);
    cfgp->cb.rx_ok    = dw1000_probe_cb_rx_ok;
    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    if (r.failed || r.attempted != 3 || r.started != 3 || r.completed != 3 ||
	!all_counted(&r))
	return REASON("rearm: failed=%d attempted=%u started=%u completed=%u,"
		      " wanted 0 3 3 3", (int)r.failed, (unsigned)r.attempted,
		      (unsigned)r.started, (unsigned)r.completed);
    if (rearm_heard < 2 || r.received < 2)
	return REASON("rearm: %u frames heard by the callbacks, %u counted,"
		      " wanted a second after the re-arm", rearm_heard,
		      (unsigned)r.received);

    /* A gap shorter than the lead: each send finds the last one still
     * waiting for its time, and is refused as busy, not started. */
    nlines = 0;
    r = dw1000_probe_dsend_run(&dw, 4, 500, &base,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    if (r.failed || r.attempted != 4 || r.started < 1 || r.busy < 1 ||
	r.refused != 0 || !all_counted(&r))
	return REASON("busy: started=%u late=%u busy=%u refused=%u of %u,"
		      " wanted 4 attempted",
		      (unsigned)r.started, (unsigned)r.late, (unsigned)r.busy,
		      (unsigned)r.refused, (unsigned)r.attempted);
    /* Past the last one's time, before the next run. */
    dw1000_sleep(10000);

    /* The stress runs above the sender, a real-time priority, which a
     * host may or may not give: asked of the host itself, not of who
     * runs this. Where it is given the stress runs beside the sends, and
     * every completion finds the OSAL's one thread taken; otherwise the
     * run fails before sending anything. Either way the caller is left
     * on the processors it had. */
    realtime = realtime_available();
#if defined(HAVE_AFFINITY)
    CPU_ZERO(&cpus_before);
    CPU_ZERO(&cpus_after);
    if (pthread_getaffinity_np(pthread_self(), sizeof(cpus_before),
			       &cpus_before) != 0)
	return "cpu: the caller's processors could not be read";
#endif
    nlines = 0;
    stress_seen  = 0;
    stress_watch = true;
    r = dw1000_probe_dsend_run(&dw, 5, 5000, &cpu,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    stress_watch = false;
#if defined(HAVE_AFFINITY)
    if (pthread_getaffinity_np(pthread_self(), sizeof(cpus_after),
			       &cpus_after) != 0)
	return "cpu: the caller's processors could not be read after";
    if (memcmp(&cpus_before, &cpus_after, sizeof(cpus_before)) != 0)
	return "cpu: the run left the caller on other processors than it had";
#endif
    if (realtime) {
	if (r.failed || r.attempted != 5 || r.started != 5 ||
	    r.completed != 5 || r.received != 0)
	    return REASON("cpu, real-time: failed=%d attempted=%u started=%u"
			  " completed=%u received=%u, wanted 0 5 5 5 0",
			  (int)r.failed, (unsigned)r.attempted,
			  (unsigned)r.started, (unsigned)r.completed,
			  (unsigned)r.received);
	if (stress_seen != 5)
	    return REASON("cpu, real-time: the stress was running at %u of 5"
			  " completions", stress_seen);
    } else if (!r.failed || r.attempted != 0 || stress_seen != 0) {
	return REASON("cpu, no real-time: failed=%d attempted=%u stress seen"
		      " %u times, wanted 1 0 0", (int)r.failed,
		      (unsigned)r.attempted, stress_seen);
    }
    /* Joined or never started: the OSAL's thread is free again. */
    dw1000_thread_t *t =
	dw1000_thread_start(thread_nothing, NULL, 0);
    if (t == NULL)
	return "cpu: the run left its stress running";
    dw1000_thread_join(t);

    nlines = 0;
    r = dw1000_probe_dsend_run(&dw, 5, 5000, &bad,
				    DW1000_PROBE_SAMPLE_INTERVAL_MS, "T1",
				    collect);
    if (!r.failed || r.attempted != 0)
	return REASON("an impossible stress: failed=%d attempted=%u, wanted"
		      " 1 0", (int)r.failed, (unsigned)r.attempted);
    return NULL;
}

static const char *
step_rx(struct stub *s)
{
    struct dw1000_probe_rx_result r;
    unsigned i;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);

    /* Whoever's frames: the rx role counts them all. The middle one is
     * spoilt, and is the chip's to reject. */
    enqueue(s, "xyz", 'P', 0, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'P', 0, OWN_ADDR, PEER_ADDR, 12);
    corrupt_last(s);
    enqueue(s, "dwp", 'R', 0, 0x0042,   PEER_ADDR, 12);

    nlines = 0;
    r = dw1000_probe_rx_run(&dw, 1, DW1000_PROBE_SAMPLE_INTERVAL_MS,
			    "T1", collect);

    if (r.failed)
	return "the receiver did not start";
    if (r.received != 2 || r.rejected != 1)
	return REASON("received=%u rejected=%u, wanted 2 and 1",
		      (unsigned)r.received, (unsigned)r.rejected);
    if (r.elapsed_ds < 10)
	return REASON("listened %u ds of 10", (unsigned)r.elapsed_ds);
    if (r.settle != DW1000_PROBE_SETTLE_SAMPLING)
	return "a timed run reports a settle verdict";
    if (nlines < 2 || nlines > dw1000_probe_sampled_lines(1, 1000))
	return REASON("%u lines for one second at 1 Hz", nlines);
    for (i = 0; i < nlines; i++)
	if (temp_elapsed_ds(lines[i]) < 0)
	    return REASON("line %u is not TEMP: %s", i, lines[i]);
    /* The run's progress on its lines: none at the opening one, the
     * run's own counts at the closing one, the receiver still on. */
    if (strstr(lines[0], " rx_frames=0 rx_rejected=0 rx_overruns=0"
			 " state=rx sys_state=0x") == NULL)
	return REASON("opening line: %s", lines[0]);
    if (strstr(lines[nlines - 1], " rx_frames=2 rx_rejected=1"
				  " rx_overruns=0 state=rx sys_state=0x")
	== NULL)
	return REASON("closing line: %s", lines[nlines - 1]);
    if (strstr(lines[nlines - 1], " sys_status=0x") == NULL)
	return REASON("closing line lacks sys_status: %s", lines[nlines - 1]);
    return temp_lines_increase();
}

static const char *node_dblbuff(bool on);

/* The chip's receiver state at each TEMP line of a run: PMSC_STATE (SYS_STATE
 * bits 16..20, UM 7.2.35) read as the line is emitted, right after the
 * reading it dates. 3 is RX_WAIT, the first microseconds after an enable,
 * and 5 is RX. */
#define PMSC_STATES_MAX 16
static unsigned pmsc_at[PMSC_STATES_MAX];
static unsigned npmsc;

static void
collect_pmsc(const char *line)
{
    uint32_t v = _dw1000_reg_read32(&dw, DW1000_REG_SYS_STATE,
				    DW1000_OFF_NONE);

    /* The END line follows the receiver's stop and dates no reading. */
    if (strncmp(line, "END ", 4) == 0) {
	collect(line);
	return;
    }
    if (npmsc < PMSC_STATES_MAX)
	pmsc_at[npmsc] = (v >> 16) & 0x1F;
    npmsc++;
    collect(line);
}

/* Every TEMP line of an rx run is read with the receiver down a
 * millisecond (the watch, dieread.h) and made with it listening again:
 * each read takes it down and starts it again, the opening and the
 * closing one too. */
static const char *
step_rx_temp_receiver_on(struct stub *s)
{
    struct dw1000_probe_rx_result r;
    unsigned i;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);

    nlines = npmsc = 0;
    r = dw1000_probe_rx_run(&dw, 1, 250, "T1", collect_pmsc);
    if (r.failed)
	return "the receiver did not start";
    if (nlines < 3 || npmsc != nlines || npmsc > PMSC_STATES_MAX)
	return REASON("%u lines, %u states, wanted three or more alike",
		      nlines, npmsc);
    for (i = 0; i < npmsc; i++)
	if (pmsc_at[i] != 5 && pmsc_at[i] != 3)
	    return REASON("TEMP line %u read with the receiver off (PMSC %u): "
			  "%s", i, pmsc_at[i], lines[i]);
    return NULL;
}

/* Restart the node with double buffering @p on, as main() brought it up
 * otherwise: the radio it had, and nothing else changed. */
static const char *
node_dblbuff(bool on)
{
    struct dw1000_radio radio = dw.radio;

    cfgp->dblbuff = on;
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0)
	return "dw1000_initialise failed";
    if (dw1000_configure(&dw, &radio) != 0)
	return "dw1000_configure failed";
    return NULL;
}

#if defined(DW1000_PROBE_TEST_SPI_LOG)
/* A listen's frames, landed from sleep_hook on the role's own thread:
 * delivered through the stub's medium, with the FCS spoiled when @p bad
 * (the model then rejects it, RXFCE), and waited for in SYS_STATUS, so
 * that the frame stands before the role's next driver call. */
static struct stub *land_stub;

static bool
land_frame(const uint8_t *frame, size_t len, bool bad, uint32_t bits)
{
    struct dw1000_driver_iopkt out;
    struct sockaddr_un peer;
    socklen_t peerlen;
    uint16_t  fcs = crc16_ccitt(frame, len);
    const uint32_t s0 = _dw1000_reg_read32(&dw, DW1000_REG_SYS_STATUS,
					   DW1000_OFF_NONE);

    if (bad)
	fcs ^= 0xffff;
    pthread_mutex_lock(&land_stub->lock);
    peer    = land_stub->rx_peer;
    peerlen = land_stub->rx_peerlen;
    pthread_mutex_unlock(&land_stub->lock);
    memset(&out, 0, sizeof(out));
    out.type         = DW1000_RSVC_RX;
    out.rx.timestamp = 0x10000;
    memcpy(out.rx.frame, frame, len);
    out.rx.frame[len]     = (uint8_t)(fcs & 0xff);
    out.rx.frame[len + 1] = (uint8_t)(fcs >> 8);
    stub_send(land_stub->fd, &peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &out,
	      offsetof(struct dw1000_driver_iopkt, rx.frame) + len + 2);
    for (unsigned i = 0; i < 2000; i++) {
	const uint32_t st = _dw1000_reg_read32(&dw, DW1000_REG_SYS_STATUS,
					       DW1000_OFF_NONE);
	if (((st ^ s0) & bits) != 0)
	    return true;
	usleep(1000);
    }
    return false;
}

/* SYS_STATE's PMSC state: 1 IDLE, 3 RX_WAIT, 5 RX. */
static unsigned
pmsc_state(void)
{
    return (_dw1000_reg_read32(&dw, DW1000_REG_SYS_STATE,
			       DW1000_OFF_NONE) >> 16) & 0x1F;
}

static bool     idle_landed;
static unsigned idle_pmsc;

/* The initiator's sleeps with a listen and an idle: the listen's start,
 * its end (the idle next), the idle's end (the POLL next). */
static void
idle_land_hook(unsigned n, bool after)
{
    uint8_t f[12];

    if (!after)
	return;
    if (n == 2) {
	peer_header(f, 'P', 0);
	idle_landed = land_frame(f, sizeof(f), true,
				 DW1000_FLG_SYS_STATUS_RXFCE);
    }
    if (n == 3)
	idle_pmsc = pmsc_state();
}

/* --listen=poll with an idle: a frame the chip rejects, landed after
 * the listen's last pass and before its idle, is reported during the
 * idle. The radio stays idle until the POLL: one RXENAB, the listen's. */
static const char *
step_init_listen_idle_error(struct stub *s)
{
    struct listen_trace t;
    unsigned second;
    const char *why;

    land_stub   = s;
    idle_landed = false;
    idle_pmsc   = 0;
    sleep_n     = 0;
    sleep_hook  = idle_land_hook;
    why = init_listen_run(s, WINDOW_US, 5000u, &t, &second);
    sleep_hook  = NULL;
    if (why != NULL)
	return why;
    if (!idle_landed)
	return "the rejected frame never stood: the case did not arise";
    if (idle_pmsc != 1 || t.n_rxenab != 1)
	return REASON("PMSC %u at the idle's end, %u RXENAB before the POLL;"
		      " want 1 (IDLE) and 1", idle_pmsc, t.n_rxenab);
    return NULL;
}

static bool listen_stray;           /* a frame in the reply wait too */
static bool listen_landed_stray, listen_landed_poll;

/* The responder's sleeps, reply=wait and --listen=report: the reply
 * wait, then the listen before REPORT. */
static void
listen_land_hook(unsigned n, bool after)
{
    uint8_t f[12];
    const uint32_t rx = DW1000_FLG_SYS_STATUS_RXFCG |
			DW1000_FLG_SYS_STATUS_ICRBP;

    if (after)
	return;
    if (n == 1 && listen_stray) {
	peer_header(f, 'P', 0);
	memcpy(f, "xyz", 3);            /* a frame not the probe's */
	listen_landed_stray = land_frame(f, sizeof(f), false, rx);
    }
    if (n == 3) {
	peer_header(f, 'P', 1);         /* exchange 1's POLL, early */
	listen_landed_poll = land_frame(f, sizeof(f), false, rx);
    }
}

static struct dw1000_probe_twr_resp_result
listen_unwatched_run(struct stub *s, bool stray, long *unwatched)
{
    struct dw1000_probe_twr_params p = *twr_params(2, true, 0);
    struct dw1000_probe_twr_resp_result r;

    p.reply            = DW1000_PROBE_REPLY_WAIT;
    p.reply_us         = 3000;
    p.listen_frame     = DW1000_PROBE_TWR_FRAME_REPORT;
    p.listen.listen_us = 1500;
    p.listen.idle_us   = 0;
    land_stub           = s;
    listen_stray        = stray;
    listen_landed_stray = listen_landed_poll = false;
    sleep_n             = 0;
    sleep_hook          = listen_land_hook;
    r = resp_twrr_run_p(s, &p, false, 0);
    sleep_hook          = NULL;
    *unwatched = -1;
    for (unsigned i = 0; i < nlines && i < LINES_MAX; i++)
	if (strncmp(lines[i], "STATS ", 6) == 0)
	    *unwatched = field(lines[i], "drop_unwatched");
    return r;
}

/* Double buffered, --listen=report: a POLL heard during the listen is
 * counted unwatched and not answered, whether or not a frame from before
 * the listen still waits to be examined. */
static const char *
step_resp_listen_unwatched(struct stub *s)
{
    struct dw1000_probe_twr_resp_result rc, rs;
    long uw_c, uw_s;
    const char *why;

    if ((why = node_dblbuff(true)) != NULL)
	return why;
    rc = listen_unwatched_run(s, false, &uw_c);
    const bool control = listen_landed_poll;
    rs = listen_unwatched_run(s, true, &uw_s);
    if ((why = node_dblbuff(false)) != NULL)
	return why;
    if (!control || !listen_landed_stray || !listen_landed_poll)
	return "a frame never stood: the case did not arise";
    if (rc.polled != 1 || uw_c != 1)
	return REASON("control: polled=%" PRIu32 " unwatched=%ld, want 1 and"
		      " 1", rc.polled, uw_c);
    if (rs.polled != 1 || uw_s != 1)
	return REASON("a frame unexamined before the listen: polled=%" PRIu32
		      " unwatched=%ld, want 1 and 1", rs.polled, uw_s);
    return NULL;
}
#endif

/* The probe's start: the reset line held, the chip silent; released,
 * the chip a DW1000 again. The node is then brought back up as it was. */
static const char *
step_reset_check(void)
{
    uint32_t held = 0, after = 0;
    int      rc   = dw1000_hardreset_check(&dw, &held, &after);
    const char *why;

    /* Back up first, whatever the verdict: the steps after this one
     * want the node as it was. */
    if ((why = node_dblbuff(cfgp->dblbuff)) != NULL)
	return why;
    if (rc != 0)
	return REASON("dw1000_hardreset_check: %d, held DEV_ID=0x%08" PRIx32
		      " released DEV_ID=0x%08" PRIx32, rc, held, after);
    if (held == 0xDECA0130u || after != 0xDECA0130u)
	return REASON("held DEV_ID=0x%08" PRIx32 " released DEV_ID=0x%08"
		      PRIx32, held, after);
    return NULL;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* ... and a line that does not reach the chip is caught: with the model
 * answering through the hold, as a board whose RSTn is not wired would,
 * the check says so instead of reporting a reset. */
static const char *
step_reset_check_unwired(void)
{
    uint32_t held = 0, after = 0;
    int      rc;
    const char *why;

    dw1000_emulation_reset_ignore_hold(g_emulation, true);
    rc = dw1000_hardreset_check(&dw, &held, &after);
    dw1000_emulation_reset_ignore_hold(g_emulation, false);

    if ((why = node_dblbuff(cfgp->dblbuff)) != NULL)
	return why;
    if (rc != -1 || held != 0xDECA0130u)
	return REASON("an unwired reset line: %d, held DEV_ID=0x%08" PRIx32
		      ", wanted -1 and 0xdeca0130", rc, held);
    return NULL;
}
#endif

/* The burst of step_rx_overrun(), on a thread of its own, through the
 * stub's socket to where the last RX_CONFIG came from: once the node's
 * rx_ok holds, three frames, then a fourth queued for the next
 * RX_CONFIG, then the hold released. Released whether or not the hold
 * began, so that nothing is left waiting. */
static void *
burst_entry(void *arg)
{
    struct stub *s = arg;
    struct sockaddr_un peer;
    socklen_t peerlen;
    bool held;

    pthread_mutex_lock(&rx_hold.lock);
    held = rx_hold_wait(&rx_hold.holding);
    if (!held)
	rx_hold.timed_out = true;
    pthread_mutex_unlock(&rx_hold.lock);

    if (held) {
	for (uint32_t seq = 1; seq <= 3; seq++)
	    enqueue(s, "dwp", 'P', seq, OWN_ADDR, PEER_ADDR, 12);
	pthread_mutex_lock(&s->lock);
	peer    = s->rx_peer;
	peerlen = s->rx_peerlen;
	pthread_mutex_unlock(&s->lock);
	/* Whatever of the three the RX_CONFIG that came with the first
	 * frame has not taken already. */
	for (;;) {
	    struct queued q;
	    bool          have;

	    pthread_mutex_lock(&s->lock);
	    have = s->sent < s->queued;
	    if (have)
		q = s->queue[s->sent++];
	    pthread_mutex_unlock(&s->lock);
	    if (!have)
		break;
	    dw1000_sleep(STUB_BURST_GAP_US);
	    stub_deliver(s, &peer, peerlen, q.data,
			 q.len - DW1000_CRC_LENGTH);
	}
	dw1000_sleep(STUB_BURST_SETTLE_US);
	enqueue(s, "dwp", 'P', 4, OWN_ADDR, PEER_ADDR, 12);
    }

    pthread_mutex_lock(&rx_hold.lock);
    rx_hold.released = true;
    pthread_cond_broadcast(&rx_hold.cond);
    pthread_mutex_unlock(&rx_hold.lock);
    return NULL;
}

/* Double buffered, a host that holds both buffers loses the frames that
 * come next to an overrun (UM 4.3.5): the rx role counts it as such, not
 * as frames the chip rejected, and the receiver hears again after it.
 * The first frame's rx_ok holds; while it does, three more arrive: the
 * second buffer takes one, and the two after it overrun. The fifth is
 * delivered on the RX_CONFIG of the re-arm that follows. With RXAUTR
 * as well as the double buffer: the model, as the chip does, overruns
 * only when the receiver re-enables itself into a full pair (UM 5.3.2);
 * without it the receiver stops after the second frame and the rest
 * are lost to a receiver that is off, not to an overrun. */
static const char *
step_rx_overrun(struct stub *s)
{
    struct dw1000_probe_rx_result r;
    const char *why, *back;
    pthread_t burst;
    bool timed_out;
    unsigned after;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    enqueue(s, "dwp", 'P', 0, OWN_ADDR, PEER_ADDR, 12);

    pthread_mutex_lock(&rx_hold.lock);
    rx_hold.armed     = true;
    rx_hold.holding   = false;
    rx_hold.released  = false;
    rx_hold.timed_out = false;
    rx_hold.after     = 0;
    pthread_mutex_unlock(&rx_hold.lock);

    memset(&r, 0, sizeof(r));
    cfgp->rxauto = 1;
    why = node_dblbuff(true);
    if (why == NULL && pthread_create(&burst, NULL, burst_entry, s) != 0)
	why = "the burst thread could not be started";
    if (why == NULL) {
	cfgp->cb.rx_ok = cb_rx_ok_hold;
	nlines = 0;
	r = dw1000_probe_rx_run(&dw, 1, DW1000_PROBE_SAMPLE_INTERVAL_MS,
				"T1", collect);
	cfgp->cb.rx_ok = dw1000_probe_cb_rx_ok;
	/* Done within its two waits, both shorter than the run. */
	pthread_join(burst, NULL);
    }

    /* Every path: no hold left armed, the queue empty, and the node
     * single buffered again, without RXAUTR. */
    pthread_mutex_lock(&rx_hold.lock);
    rx_hold.armed = false;
    timed_out     = rx_hold.timed_out;
    after         = rx_hold.after;
    pthread_mutex_unlock(&rx_hold.lock);
    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    cfgp->rxauto = 0;
    back = node_dblbuff(false);

    if (why != NULL)
	return why;
    if (back != NULL)
	return back;
    if (r.failed)
	return "the receiver did not start";
    if (timed_out)
	return "the hold or the burst waited out its time";
    if (r.overruns == 0 || r.rejected != 0)
	return REASON("overruns=%u rejected=%u, wanted some and 0",
		      (unsigned)r.overruns, (unsigned)r.rejected);
    if (after == 0)
	return REASON("no frame heard after the overrun (received=%u)",
		      (unsigned)r.received);
    return NULL;
}

static const char *
step_rx_settle(struct stub *s)
{
    static const struct dw1000_probe_settle_params p = {
	.interval_ms = 100, .window_s = 1, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 4,
    };
    struct dw1000_probe_rx_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);

    nlines = 0;
    r = dw1000_probe_rx_settle_run(&dw, &p, "T1", collect);

    if (r.failed)
	return "the receiver did not start";
    if (r.settle != DW1000_PROBE_SETTLE_SETTLED)
	return REASON("a still die ended %s",
		      dw1000_probe_settle_state_name(r.settle));
    if (nlines != 4)
	return REASON("%u lines, wanted TEMP, two SETTLE, TEMP", nlines);
    if (temp_elapsed_ds(lines[0]) != 0 || temp_elapsed_ds(lines[3]) < 0)
	return REASON("not bracketed by TEMP: %s / %s", lines[0], lines[3]);
    if (strstr(lines[1], "SETTLE window=1 ") != lines[1] ||
	strstr(lines[1], " spread=- ") == NULL ||
	strstr(lines[1], " state=unsettled ") == NULL)
	return REASON("first window: %s", lines[1]);
    if (strstr(lines[2], "SETTLE window=2 ") != lines[2] ||
	strstr(lines[2], " spread=0 ") == NULL ||
	strstr(lines[2], " state=settled ") == NULL ||
	strstr(lines[2], " role=rx ") == NULL)
	return REASON("second window: %s", lines[2]);
    return NULL;
}

static const char *
step_temperature(struct stub *s)
{
    struct dw1000_probe_temperature_result r;

    (void)s;
    nlines = 0;
    r = dw1000_probe_temperature_run(&dw, 0, DW1000_PROBE_SAMPLE_INTERVAL_MS,
				     "T1", collect);
    if (r.samples != 1 || nlines != 1 || temp_elapsed_ds(lines[0]) != 0)
	return REASON("no duration: %u samples, %u lines, first %s",
		      (unsigned)r.samples, nlines, lines[0]);

    nlines = 0;
    r = dw1000_probe_temperature_run(&dw, 1, 250, "T1", collect);
    if (r.samples != nlines)
	return REASON("%u samples reported, %u lines emitted",
		      (unsigned)r.samples, nlines);
    if (nlines < 3 || nlines > dw1000_probe_sampled_lines(1, 250))
	return REASON("%u lines for one second at 4 Hz", nlines);
    if (temp_elapsed_ds(lines[nlines - 1]) < 10)
	return REASON("ended before a second: %s", lines[nlines - 1]);
    return temp_lines_increase();
}

/* temperature --settle: the radio stopped, a still die settles after
 * two windows, the lines TEMP, two SETTLE, TEMP, the SETTLE lines the
 * temperature role's and no sample; END says the verdict. */
static const char *
step_temperature_settle(struct stub *s)
{
    static const struct dw1000_probe_settle_params p = {
	.interval_ms = 100, .window_s = 1, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 4,
    };
    struct dw1000_probe_temperature_result r;

    (void)s;
    nlines = 0;
    end_line[0] = '\0';
    r = dw1000_probe_temperature_settle_run(&dw, &p, "T1", collect);

    if (r.failed)
	return "refused";
    if (r.settle != DW1000_PROBE_SETTLE_SETTLED)
	return REASON("a still die ended %s",
		      dw1000_probe_settle_state_name(r.settle));
    if (nlines != 4 || r.samples != 2)
	return REASON("%u lines, %u samples, wanted TEMP, two SETTLE, TEMP",
		      nlines, (unsigned)r.samples);
    if (temp_elapsed_ds(lines[0]) != 0 || temp_elapsed_ds(lines[3]) < 0)
	return REASON("not bracketed by TEMP: %s / %s", lines[0], lines[3]);
    if (strstr(lines[1], "SETTLE window=1 ") != lines[1] ||
	strstr(lines[1], " state=unsettled ") == NULL ||
	strstr(lines[1], " role=temperature ") == NULL)
	return REASON("first window: %s", lines[1]);
    if (strstr(lines[2], "SETTLE window=2 ") != lines[2] ||
	strstr(lines[2], " state=settled ") == NULL)
	return REASON("second window: %s", lines[2]);
    if (strstr(end_line, "END samples=2 settle=settled ") != end_line)
	return REASON("END: %s", end_line);
    return NULL;
}

/* temperature --rxoff: one RXOFF line a repetition; the on read, with
 * the receiver listening, refused by the driver (its four keys "-"),
 * every off read with it idle (PMSC_STATE 1), and each after at least
 * its delay; END counts the lines. Zero repetitions are refused,
 * nothing emitted. */
static const char *
step_temperature_rxoff(struct stub *s)
{
    static const struct { const char *name; long least; } reads[] = {
	{ "on", DW1000_PROBE_RXOFF_ON_US }, { "off0", 0 }, { "off50", 50 },
	{ "off200", 200 }, { "off1000", 1000 }, { "off20000", 20000 },
	{ "ref", 200000 },
    };
    struct dw1000_probe_temperature_result r;
    char key[32];

    (void)s;
    nlines = 0;
    end_line[0] = '\0';
    r = dw1000_probe_temperature_rxoff_run(&dw, 0, "T1", collect);
    if (!r.failed || nlines != 0 || end_line[0] != '\0')
	return "0 repetitions not refused";

    r = dw1000_probe_temperature_rxoff_run(&dw, 2, "T1", collect);
    if (r.failed || r.rxoff != 2 || r.samples != 0 || nlines != 2)
	return REASON("%u RXOFF counted, %u lines", (unsigned)r.rxoff,
		      nlines);
    for (unsigned l = 0; l < 2; l++) {
	char want[24];

	snprintf(want, sizeof(want), "RXOFF rep=%u ", l + 1);
	if (strstr(lines[l], want) != lines[l] ||
	    strstr(lines[l], " role=temperature ") == NULL)
	    return REASON("line %u: %s", l + 1, lines[l]);
	if (strstr(lines[l], " on_us=- on_pmsc=- on_temp_cdeg=- on_vbat_mv=- ")
	    == NULL)
	    return REASON("the on read not refused: %s", lines[l]);
	for (size_t i = 1; i < sizeof(reads) / sizeof(reads[0]); i++) {
	    snprintf(key, sizeof(key), "%s_pmsc", reads[i].name);
	    const long pmsc = field(lines[l], key);

	    if (pmsc != 1)
		return REASON("%s=%ld, want 1 (IDLE): %s", key, pmsc,
			      lines[l]);
	    snprintf(key, sizeof(key), "%s_us", reads[i].name);
	    if (field(lines[l], key) < reads[i].least)
		return REASON("%s=%ld, below %ld: %s", key,
			      field(lines[l], key), reads[i].least, lines[l]);
	    snprintf(key, sizeof(key), "%s_temp_cdeg", reads[i].name);
	    if (strstr(lines[l], key) == NULL || field(lines[l], key) == -1)
		return REASON("%s missing: %s", key, lines[l]);
	}
    }
    if (strstr(end_line, "END samples=0 settle=- rxoff=2 ") != end_line)
	return REASON("END: %s", end_line);
    return NULL;
}

/* An interval shorter than the roles' tick, 10 ms, is the one sampled:
 * a second's run holds about a hundred readings, where a wait bounded
 * by the 50 ms tick alone gives at most twenty-two. Forty leaves room
 * for a loaded host. */
static const char *
step_short_interval(struct stub *s)
{
    struct dw1000_probe_temperature_result t;
    struct dw1000_probe_rx_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);

    nlines = 0;
    t = dw1000_probe_temperature_run(&dw, 1, 10, "T1", collect);
    if (t.samples < 40 || nlines > dw1000_probe_sampled_lines(1, 10))
	return REASON("temperature: %u lines for one second at 100 Hz",
		      nlines);

    nlines = 0;
    r = dw1000_probe_rx_run(&dw, 1, 10, "T1", collect);
    if (r.failed)
	return "rx: the receiver did not start";
    if (nlines < 40 || nlines > dw1000_probe_sampled_lines(1, 10))
	return REASON("rx: %u lines for one second at 100 Hz", nlines);
    return NULL;
}

/* An interval of 0 never advances the sampling, and one past
 * DW1000_PROBE_SAMPLE_INTERVAL_MAX_MS does not fit in microseconds:
 * every role refuses both before its SETUP line, and the line bound
 * says no TEMP line comes. The settle parameters accept the second. */
static const char *
step_interval_refused(struct stub *s)
{
    static const uint32_t bad[] = {
	0, DW1000_PROBE_SAMPLE_INTERVAL_MAX_MS + 1,
    };
    static const struct dw1000_probe_settle_params wide = {
	.interval_ms = DW1000_PROBE_SAMPLE_INTERVAL_MAX_MS + 1,
	.window_s = 4294968, .windows = 2, .threshold_cdeg = 20,
	.give_up_s = 8589936,
    };
    struct dw1000_probe_tx_result          tx;
    struct dw1000_probe_rx_result          rx;
    struct dw1000_probe_temperature_result t;
    unsigned i;

    (void)s;
    if (dw1000_probe_sampled_lines(1, DW1000_PROBE_SAMPLE_INTERVAL_MAX_MS)
	!= 2)
	return "the line bound at the longest interval is not two";
    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
	if (dw1000_probe_sampled_lines(1, bad[i]) != 0)
	    return REASON("interval %" PRIu32 ": a line bound of %zu",
			  bad[i], dw1000_probe_sampled_lines(1, bad[i]));

	nlines = 0;
	tx = dw1000_probe_tx_run(&dw, 1, 2000, 0, 0, bad[i], "T1", collect);
	if (!tx.failed || tx.refusal != DW1000_PROBE_TX_REFUSED_INTERVAL ||
	    tx.attempted != 0 || nlines != 0)
	    return REASON("tx at %" PRIu32 ": failed=%d refusal=%d"
			  " attempted=%u, %u lines", bad[i], (int)tx.failed,
			  (int)tx.refusal, (unsigned)tx.attempted, nlines);

	rx = dw1000_probe_rx_run(&dw, 1, bad[i], "T1", collect);
	if (!rx.failed || nlines != 0)
	    return REASON("rx at %" PRIu32 ": failed=%d, %u lines",
			  bad[i], (int)rx.failed, nlines);

	t = dw1000_probe_temperature_run(&dw, 1, bad[i], "T1", collect);
	if (!t.failed || t.samples != 0 || nlines != 0)
	    return REASON("temperature at %" PRIu32 ": failed=%d, %u lines",
			  bad[i], (int)t.failed, nlines);
    }

    if (!dw1000_probe_settle_params_valid(&wide))
	return "the settle parameters refuse the wide interval";
    rx = dw1000_probe_rx_settle_run(&dw, &wide, "T1", collect);
    if (!rx.failed || nlines != 0)
	return REASON("rx under the settle rule: failed=%d, %u lines",
		      (int)rx.failed, nlines);
    t = dw1000_probe_temperature_settle_run(&dw, &wide, "T1", collect);
    if (!t.failed || t.samples != 0 || nlines != 0)
	return REASON("temperature under the settle rule: failed=%d, %u "
		      "lines", (int)t.failed, nlines);
    return NULL;
}

/*----------------------------------------------------------------------*/
/* The run's radio                                                      */
/*----------------------------------------------------------------------*/

static const char *
step_radio_options(struct stub *s)
{
    static const struct {
	const char                 *arg;
	dw1000_probe_radio_option_t want;
    } cases[] = {
	{ "--channel=7",            DW1000_PROBE_RADIO_OPTION_SET  },
	{ "--channel=6",            DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--channel=5x",           DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--channel=-1",           DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--bitrate=850",          DW1000_PROBE_RADIO_OPTION_SET  },
	{ "--bitrate=1000",         DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--prf=4",                DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--preamble=1024",        DW1000_PROBE_RADIO_OPTION_SET  },
	{ "--preamble=100",         DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--pac=16",               DW1000_PROBE_RADIO_OPTION_SET  },
	{ "--pac=12",               DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--code=25",              DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--sfd=standard",         DW1000_PROBE_RADIO_OPTION_SET  },
	{ "--sfd=other",            DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--antenna-delay=70000",  DW1000_PROBE_RADIO_OPTION_BAD  },
	{ "--node=rpi-c",           DW1000_PROBE_RADIO_OPTION_NONE },
	{ "--channelx=5",           DW1000_PROBE_RADIO_OPTION_NONE },
    };
    struct dw1000_probe_radio r;
    struct dw1000_radio       out;
    const char *why;
    unsigned i;

    (void)s;
    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
	dw1000_probe_radio_default(&r, 16436, 16436);
	dw1000_probe_radio_option_t got =
	    dw1000_probe_radio_option(&r, cases[i].arg, &why);

	if (got != cases[i].want)
	    return REASON("%s gave %d, wanted %d", cases[i].arg,
			  (int)got, (int)cases[i].want);
	if (got == DW1000_PROBE_RADIO_OPTION_BAD && (why == NULL || !*why))
	    return REASON("%s refused with no reason", cases[i].arg);
    }

    /* A value over the field is the validator's to refuse, not "takes a
     * whole number". */
    {
	static const char *const over[] = { "--channel=256", "--bitrate=68000",
					    "--prf=1000", "--code=300" };
	for (i = 0; i < sizeof(over) / sizeof(over[0]); i++) {
	    dw1000_probe_radio_default(&r, 16436, 16436);
	    if (dw1000_probe_radio_option(&r, over[i], &why) !=
		DW1000_PROBE_RADIO_OPTION_BAD)
		return REASON("%s not refused", over[i]);
	    if (why == NULL || strstr(why, "takes a whole number") != NULL)
		return REASON("%s says '%s'", over[i], why ? why : "(null)");
	}
    }

    /* The defaults are a radio the driver takes. */
    dw1000_probe_radio_default(&r, 16436, 16436);
    if (!dw1000_probe_radio_resolve(&r, DW1000_TX_POWER_AUTO, &out, &why))
	return REASON("the defaults are refused: %s", why);

    /* The standard SFD by default, in this build too, which has the
     * Decawave one compiled in: that one only on --sfd=decawave. */
    if (r.sfd_decawave)
	return "the default SFD is the Decawave one";
    if (dw1000_probe_radio_option(&r, "--sfd=decawave", NULL) !=
	DW1000_PROBE_RADIO_OPTION_SET || !r.sfd_decawave)
	return "--sfd=decawave did not select the Decawave SFD";
    dw1000_probe_radio_default(&r, 16436, 16436);

    /* Antenna delays one at a time, or both. */
    dw1000_probe_radio_option(&r, "--tx-antenna-delay=100", NULL);
    if (r.tx_antenna_delay != 100 || r.rx_antenna_delay != 16436)
	return "--tx-antenna-delay moved the rx one";
    dw1000_probe_radio_option(&r, "--antenna-delay=200", NULL);
    if (r.tx_antenna_delay != 200 || r.rx_antenna_delay != 200)
	return "--antenna-delay did not set both";

    /* Code 5 is a good code and 64 MHz a good PRF, and together they are
     * refused: by the driver's rule, before anything touches a chip. */
    dw1000_probe_radio_default(&r, 16436, 16436);
    if (dw1000_probe_radio_option(&r, "--code=5", NULL) !=
	DW1000_PROBE_RADIO_OPTION_SET)
	return "--code=5 refused on its own";
    if (dw1000_probe_radio_resolve(&r, DW1000_TX_POWER_AUTO, &out, &why))
	return "code 5 at 64 MHz accepted";
    if (why == NULL || strstr(why, "combination") == NULL)
	return REASON("the refusal does not say it is the combination: %s",
		      why ? why : "(none)");
    dw1000_probe_radio_option(&r, "--prf=16", NULL);
    if (!dw1000_probe_radio_resolve(&r, DW1000_TX_POWER_AUTO, &out, &why))
	return REASON("code 5 at 16 MHz refused: %s", why);
    return NULL;
}

/* The value parsers a shell shares: what each takes and what it refuses. */
static const char *
step_value_parsers(struct stub *s)
{
    static const struct { const char *in; uint16_t want; } addr[] = {
	{ "0x1",    1      }, { "0xc939", 0xc939 }, { "0xFFFF", 0xffff },
	{ "0x10",   16     }, { "0x0",    0      }, { "0x10000", 0     },
	{ "0x",     0      }, { "1",      0      }, { "010",    0      },
	{ "65535",  0      }, { "-0x1",   0      }, { " 0x5",   0      },
	{ "+0x5",   0      }, { "0x12x",  0      }, { "",       0      },
    };
    static const struct { const char *in; uint16_t want; } cdeg[] = {
	{ "0.2",    20     }, { "1",      100    }, { "0.01",  1     },
	{ "12.34",  1234   }, { "655.35", 65535  }, { "0",     0     },
	{ "0.00",   0      }, { "656",    0      }, { ".5",    0     },
	{ "1x",     0      }, { "",       0      }, { "12.",   0     },
    };
    static const struct { const char *in; int want; } power[] = {
	{ "auto",   DW1000_TX_POWER_AUTO       },
	{ "0",      DW1000_TX_POWER_05DB(0)    },
	{ "12",     DW1000_TX_POWER_05DB(24)   },
	{ "12.5",   DW1000_TX_POWER_05DB(25)   },
	{ "30.5",   DW1000_TX_POWER_05DB(61)   },
	{ "12.3",   -1 }, { "31",   -1 }, { "30.6", -1 }, { "12.",  -1 },
	{ ".5",     -1 }, { "",     -1 }, { "-1",   -1 }, { "1x",   -1 },
    };
    unsigned i;

    (void)s;
    for (i = 0; i < sizeof(addr) / sizeof(addr[0]); i++) {
	uint16_t v = 0xdead;
	bool ok = dw1000_probe_parse_addr(addr[i].in, &v);

	if (ok != (addr[i].want != 0) || (ok && v != addr[i].want))
	    return REASON("address \"%s\": ok=%d, value %u", addr[i].in,
			  (int)ok, (unsigned)v);
    }
    for (i = 0; i < sizeof(cdeg) / sizeof(cdeg[0]); i++) {
	uint16_t v = 0xdead;
	bool ok = dw1000_probe_parse_cdeg(cdeg[i].in, &v);

	if (ok != (cdeg[i].want != 0) || (ok && v != cdeg[i].want))
	    return REASON("degrees \"%s\": ok=%d, value %u", cdeg[i].in,
			  (int)ok, (unsigned)v);
    }
    for (i = 0; i < sizeof(power) / sizeof(power[0]); i++) {
	uint8_t v = 0xee;
	bool ok = dw1000_probe_parse_power(power[i].in, &v);

	if (ok != (power[i].want >= 0) || (ok && v != power[i].want))
	    return REASON("power \"%s\": ok=%d, value %u", power[i].in,
			  (int)ok, (unsigned)v);
    }
    return NULL;
}

/* The line reads back what the chip holds, and follows a reconfigure.
 * Leaves the node configured as main() had it. */
static const char *
step_radio_line(struct stub *s)
{
    static const char want_boot[] =
	"SETUP channel=5 bitrate=6800 prf=64 preamble=128 pac=8"
	" tx_code=10 rx_code=10 sfd=standard tx_antd=16436 rx_antd=16436"
	" tx_power_db=";
    static const char want_new[] =
	"SETUP channel=2 bitrate=850 prf=16 preamble=1024 pac=32"
	" tx_code=3 rx_code=4 sfd=decawave tx_antd=16436 rx_antd=16436"
	" tx_power_db=";
    struct dw1000_probe_origin o = {
	.node = "T1", .role = DW1000_PROBE_ROLE_RX, .run = NULL,
    };
    struct dw1000_probe_radio r;
    struct dw1000_radio       boot = dw.radio, out;
    char line[DW1000_PROBE_RECORD_MAX];
    const char *why;
    static const char *const args[] = {
	"--channel=2", "--bitrate=850", "--prf=16", "--preamble=1024",
	"--pac=32", "--tx-code=3", "--rx-code=4", "--sfd=decawave",
    };
    unsigned i;
    int adj_boot;

    (void)s;
    dw1000_probe_radio_format(line, sizeof(line), &dw,
			      DW1000_PROBE_SEND_IMMEDIATE, false, 0, NULL, NULL);
    if (strncmp(line, want_boot, sizeof(want_boot) - 1) != 0)
	return REASON("boot radio: %s", line);
    /* The conditions the run reads with: the chip's configuration, after
     * the radio and before the origin. */
    if (strstr(line, " dblbuff=0 rxauto=0 send=immediate cir=0") == NULL)
	return REASON("the run's conditions: %s", line);
    dw1000_probe_radio_format(line, sizeof(line), &dw,
			      DW1000_PROBE_SEND_IMMEDIATE, false, 0, NULL, &o);
    if (strstr(line, " node=T1 role=rx run=-") == NULL)
	return REASON("no origin: %s", line);
    /* Then which code ran where: the driver's version always, the
     * application's identity `-` when it gives none. */
    if (strstr(line, " send=immediate cir=0 driver=" DW1000_VERSION_FULL
		     " app=- bitters=- firmware=- host=- sched=- governor=-"
		     " node=T1 ")
	== NULL)
	return REASON("the conditions, the build, the origin: %s", line);
    {
	const struct dw1000_probe_identity id = {
	    .app = "A", .bitters = "B", .firmware = "F", .host = "H",
	    .sched = "fifo/49",
	    .governor = "G",
	};
	dw1000_probe_radio_format(line, sizeof(line), &dw,
				  DW1000_PROBE_SEND_IMMEDIATE, false, 0, &id,
				  &o);
	if (strstr(line, " cir=0 driver=" DW1000_VERSION_FULL " app=A"
			 " bitters=B firmware=F host=H sched=fifo/49 governor=G"
			 " node=T1 role=rx run=-") == NULL)
	    return REASON("the application's identity: %s", line);
    }
    /* A padded run says so after cir=; an unpadded one, above, does not. */
    dw1000_probe_radio_format(line, sizeof(line), &dw,
			      DW1000_PROBE_SEND_IMMEDIATE, false,
			      PAYLOAD_TEST, NULL, &o);
    if (strstr(line, " send=immediate cir=0 len=100 driver=") == NULL)
	return REASON("a padded run's SETUP: %s", line);
    /* A role that sends nothing prints the absent value. */
    dw1000_probe_radio_format(line, sizeof(line), &dw,
			      DW1000_PROBE_SEND_NONE, false, 0, NULL, &o);
    if (strstr(line, " send=- cir=0 driver=") == NULL ||
	strstr(line, " node=T1 role=rx ") == NULL)
	return REASON("an rx origin, send=-: %s", line);

    /* dblbuff and rxauto are read from the configuration, send and cir
     * from the caller. Read only: the chip is not touched. */
    cfgp->dblbuff = 1;
    cfgp->rxauto  = 1;
    dw1000_probe_radio_format(line, sizeof(line), &dw,
			      DW1000_PROBE_SEND_DELAYED, true, 0, NULL, NULL);
    cfgp->dblbuff = 0;
    cfgp->rxauto  = 0;
    if (strstr(line, " dblbuff=1 rxauto=1 send=delayed cir=1") == NULL)
	return REASON("the run's other conditions: %s", line);

    adj_boot = dw.rxpacc_adj;
    dw1000_probe_radio_default(&r, 16436, 16436);
    for (i = 0; i < sizeof(args) / sizeof(args[0]); i++)
	if (dw1000_probe_radio_option(&r, args[i], &why) !=
	    DW1000_PROBE_RADIO_OPTION_SET)
	    return REASON("%s refused: %s", args[i], why ? why : "?");
    if (!dw1000_probe_radio_resolve(&r, DW1000_TX_POWER_AUTO, &out, &why))
	return REASON("refused: %s", why);

    int rc = dw1000_configure(&dw, &out);
    if (rc != 0)
	return "dw1000_configure() refused what resolve accepted";

    dw1000_probe_radio_format(line, sizeof(line), &dw,
			      DW1000_PROBE_SEND_IMMEDIATE, false, 0, NULL, NULL);
    if (strncmp(line, want_new, sizeof(want_new) - 1) != 0)
	return REASON("after reconfiguring: %s", line);
    /* What the power estimate reads: the applied PRF, and an RXPACC
     * adjustment for the applied SFD. Standard at 6.8 Mb/s was -5; the
     * Decawave SFD at 850 kb/s is sixteen symbols long, so -18. */
    if (dw.radio.prf != DW1000_PRF_16MHZ)
	return "the driver's PRF did not follow";
    if (adj_boot != -5 || dw.rxpacc_adj != -18)
	return REASON("rxpacc_adj %d (was %d), wanted -18 (was -5)",
		      dw.rxpacc_adj, adj_boot);

    /* Back as main() had it, for the steps after this one. */
    rc = dw1000_configure(&dw, &boot);
    return rc == 0 ? NULL : "could not restore the boot radio";
}

/*----------------------------------------------------------------------*/
/* A run's log reproduces it                                            */
/*----------------------------------------------------------------------*/

/* The values every role's PARAMS line carries, as repro_begin() and the
 * node set them: the radio main() configured, its antenna delays, the
 * power and `rt` changed, no rxauto, no stamp; REPRO_COMMON adds single
 * buffered, REPRO_DBLBUFF the buffering the node runs now (the twr
 * steps run both). */
#define REPRO_RADIO                                                     \
    "channel=5", "bitrate=6800", "prf=64", "preamble=128", "pac=8",     \
    "tx_code=10", "rx_code=10", "sfd=standard", "tx_antd=16436",        \
    "rx_antd=16436", "tx_power_req_db=7.5", "rxauto=0",                 \
    "rearm_stamp=0", "rt=1"
#define REPRO_COMMON  REPRO_RADIO, "dblbuff=0"
#define REPRO_DBLBUFF REPRO_RADIO, cfgp->dblbuff ? "dblbuff=1" : "dblbuff=0"

/* Each role run with values that are not the defaults: its PARAMS line
 * says each of them, its SETUP line the build, one END line closes it,
 * and every one of the three ends with the run's id. The role's own
 * values are given to the role alone, the run's params keeping the
 * defaults, so that a PARAMS line is seen to say what the role ran with.
 * Before each run the lines are cleared, so that a role that wrote none
 * is caught. */
static void
repro_clear(void)
{
    setup_line[0] = params_line[0] = end_line[0] = '\0';
    end_lines = 0;
    nlines    = 0;
}

static const char *
step_repro_twr_init(struct stub *s)
{
    struct dw1000_probe_twr_params t = *twr_params(2, false, 1);
    struct dw1000_probe_twr_init_result r;
    const char *const want[] = {
	"count=2", "warmup=1", "ss=0", "cir=0", "len=0",
	"own_addr=0xc939", "peer_addr=0x000b", "gap_us=5000",
	"listen=poll", "listen_us=300", "listen_idle_us=0",
	"frame_timeout_us=20000", "report_delay_us=2000",
	"report_delay_cir_us=4000", REPRO_DBLBUFF, NULL,
    };

    (void)repro_begin(DW1000_PROBE_ROLE_TWR_INIT, 16436);
    t.gap_us           = 5000;
    t.listen_frame     = DW1000_PROBE_TWR_FRAME_POLL;
    t.listen.listen_us = 300;
    model_rx(&init_diag, -1745, NULL);
    peer_set(s, PEER_ANSWERS, false);
    repro_clear();
    r = dw1000_probe_twr_init_run(&dw, &t, "T1", collect);
    peer_set(s, PEER_OFF, false);
    dw1000_emulation_rx_default(g_emulation, NULL);
    if (r.failed || r.attempted != 2)
	return REASON("failed=%d attempted=%u", (int)r.failed,
		      (unsigned)r.attempted);
    if (!repro_has(end_line, "attempted=2") || !repro_has(end_line, "ok=2"))
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines, "T1",
		       "twr end=init", want);
}

static const char *
step_repro_twr_resp(struct stub *s)
{
    struct dw1000_probe_twr_params t = *twr_params(4, false, 0);
    struct dw1000_probe_twr_resp_result r;
    const char *const want[] = {
	"count=4", "ss=0", "cir=0", "len=0", "own_addr=0xc939",
	"reply=wait", "reply_us=8000", "listen=report", "listen_us=500",
	"listen_idle_us=100",
	"frame_timeout_us=20000", "first_poll_timeout_us=400000",
	"poll_timeout_us=700000", "report_delay_us=2000",
	"report_delay_cir_us=4000", REPRO_DBLBUFF, NULL,
    };

    (void)repro_begin(DW1000_PROBE_ROLE_TWR_RESP, 16436);
    t.reply            = DW1000_PROBE_REPLY_WAIT;
    t.reply_us         = 8000;
    t.listen_frame     = DW1000_PROBE_TWR_FRAME_REPORT;
    t.listen.listen_us = 500;
    t.listen.idle_us   = 100;
    repro_clear();
    r = resp_twrr_run_p(s, &t, true, 5);
    if (r.failed || r.polled != 1)
	return REASON("failed=%d polled=%u", (int)r.failed,
		      (unsigned)r.polled);
    if (!repro_has(end_line, "polled=1") ||
	!repro_has(end_line, "reply_late=0"))
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines, "T1",
		       "twr end=resp", want);
}

static const char *
step_repro_tx(struct stub *s)
{
    struct dw1000_probe_tx_result r;
    static const char *const want[] = {
	"count=3", "gap_us=3000", "jitter_us=500", "interval_ms=250",
	REPRO_COMMON, NULL,
    };

    (void)s;
    (void)repro_begin(DW1000_PROBE_ROLE_TX, 16436);
    repro_clear();
    r = dw1000_probe_tx_run(&dw, 3, 3000, 500, 0, 250, "T1", collect);
    if (r.failed || r.attempted != 3)
	return REASON("failed=%d attempted=%u", (int)r.failed,
		      (unsigned)r.attempted);
    if (!repro_has(end_line, "failed=0") ||
	!repro_has(end_line, "attempted=3") ||
	strstr(end_line, " late=") != NULL || strstr(end_line, " sends=") != NULL)
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines, "T1",
		       "tx", want);
}

#if DW1000_WITH_EXTENDED_SEND
static const char *
step_repro_dsend(struct stub *s)
{
    const struct dw1000_probe_dsend_params d = { .lead_us = 3000 };
    struct dw1000_probe_tx_result r;
    static const char *const want[] = {
	"count=2", "gap_us=10000", "lead_us=3000", "io=none",
	"cpu_busy_us=0", "cpu_period_us=0", "interval_ms=1000",
	REPRO_COMMON, NULL,
    };

    (void)s;
    (void)repro_begin(DW1000_PROBE_ROLE_DSEND, 16436);
    repro_clear();
    r = dw1000_probe_dsend_run(&dw, 2, 10000, &d, 1000, "T1", collect);
    if (r.failed || r.attempted != 2)
	return REASON("failed=%d attempted=%u", (int)r.failed,
		      (unsigned)r.attempted);
    /* tx's keys, then dsend's own: the driver's counters and, in the
     * profiling build, its histogram's figures. */
    if (!repro_has(end_line, "attempted=2") ||
	!repro_has(end_line, "sends=2") || strstr(end_line, " late=") == NULL ||
	strstr(end_line, " stress_missed=0 ") == NULL ||
	strstr(end_line, " txstrt_max_us=") == NULL)
	return REASON("END: %s", end_line);
#if DW1000_WITH_PROFILING
    if (strstr(end_line, " lat_n=2 ") == NULL ||
	strstr(end_line, " lat_p50_us=-") != NULL)
	return REASON("END, the latency: %s", end_line);
#else
    if (strstr(end_line, " lat_n=- lat_over=- lat_p50_us=- ") == NULL)
	return REASON("END, no latency: %s", end_line);
#endif
    return repro_check(setup_line, params_line, end_line, end_lines, "T1",
		       "dsend", want);
}
#endif

static const char *
step_repro_rx(struct stub *s)
{
    static const struct dw1000_probe_settle_params settle = {
	.interval_ms = 100, .window_s = 1, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 4,
    };
    struct dw1000_probe_rx_result r;
    static const char *const want[] = {
	"seconds=0", "settle=1", "interval_ms=100", "settle_window_s=1",
	"settle_windows=2", "settle_threshold_cdeg=20", "settle_give_up_s=4",
	REPRO_COMMON, NULL,
    };

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    (void)repro_begin(DW1000_PROBE_ROLE_RX, 16436);
    repro_clear();
    r = dw1000_probe_rx_settle_run(&dw, &settle, "T1", collect);
    if (r.failed)
	return "the receiver did not start";
    if (!repro_has(end_line, "failed=0") ||
	!repro_has(end_line, "settle=settled"))
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines, "T1",
		       "rx", want);
}

static const char *
step_repro_temperature(struct stub *s)
{
    static const char *const want[] = {
	"seconds=0", "settle=0", "interval_ms=500", "settle_window_s=-",
	REPRO_COMMON, NULL,
    };

    (void)s;
    (void)repro_begin(DW1000_PROBE_ROLE_TEMPERATURE, 16436);
    repro_clear();
    (void)dw1000_probe_temperature_run(&dw, 0, 500, "T1", collect);
    if (!repro_has(end_line, "samples=1") || !repro_has(end_line, "settle=-"))
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines, "T1",
		       "temperature", want);
}

static const char *
step_repro_temperature_settle(struct stub *s)
{
    static const struct dw1000_probe_settle_params settle = {
	.interval_ms = 100, .window_s = 1, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 4,
    };
    static const char *const want[] = {
	"seconds=0", "settle=1", "interval_ms=100", "settle_window_s=1",
	"settle_windows=2", "settle_threshold_cdeg=20", "settle_give_up_s=4",
	REPRO_COMMON, NULL,
    };

    (void)s;
    (void)repro_begin(DW1000_PROBE_ROLE_TEMPERATURE, 16436);
    repro_clear();
    (void)dw1000_probe_temperature_settle_run(&dw, &settle, "T1", collect);
    if (!repro_has(end_line, "settle=settled"))
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines, "T1",
		       "temperature", want);
}

/* With no run described, the lines still close on the origin, `run=-`,
 * and PARAMS says what the role was given, `-` for the values only an
 * application holds. */
static const char *
step_repro_no_run(struct stub *s)
{
    (void)s;
    dw1000_probe_run_set(NULL);
    repro_clear();
    (void)dw1000_probe_temperature_run(&dw, 0, 500, "T1", collect);
    if (strstr(params_line, "PARAMS seconds=0 settle=0 interval_ms=500"
		       " settle_window_s=- settle_windows=-"
		       " settle_threshold_cdeg=- settle_give_up_s=- rxoff=-"
		       " channel=-")
	!= params_line ||
	strstr(params_line, " tx_power_req_db=- dblbuff=0 rxauto=0"
		 " rearm_stamp=0 rt=- node=T1 role=temperature run=-\n"
		 "PARAMS cmd_part=1/1 cmd=- node=T1 role=temperature run=-")
	== NULL)
	return REASON("PARAMS: %s", params_line);
    if (strstr(setup_line, " app=- bitters=- firmware=- host=- sched=-"
		 " governor=-"
		 " node=T1 role=temperature run=-") == NULL)
	return REASON("SETUP: %s", setup_line);
    if (end_lines != 1 ||
	strcmp(end_line, "END samples=1 settle=- rxoff=- node=T1"
	       " role=temperature run=-") != 0)
	return REASON("END: %s", end_line);
    return NULL;
}

/*----------------------------------------------------------------------*/
/* CIR mode                                                             */
/*----------------------------------------------------------------------*/

#if DW1000_WITH_ACCUMULATOR
/* CIR mode against the model's accumulator, whose content is the
 * default receive plan's (model_rx()): each end writes one CIR line
 * per frame of an exchange it received, the initiator RESPONSE and
 * REPORT, the responder POLL and FINAL, each with its frame's FP_INDEX
 * and RXPACC and the whole accumulator in base64, between two exchanges
 * and never inside one. The base64 is decoded here, by a decoder of the
 * test's own. */
static uint8_t cir_fill[DW1000_LEN_ACC_MEM];
static uint8_t cir_got[DW1000_LEN_ACC_MEM + 3];

/* Every octet different from its neighbours: a CIR shifted by one, or
 * zeros read off a receiver still on, cannot pass. */
static void
cir_fill_set(void)
{
    for (size_t i = 0; i < sizeof(cir_fill); i++)
	cir_fill[i] = (uint8_t)(i * 13u + 5u);
    model_cir = cir_fill;
}

static int
b64_value(char c)
{
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

/* The `data=` of a CIR line into @p out: the octets, or -1 when it is
 * not base64 or does not fit @p cap. */
static long
cir_decode(const char *line, uint8_t *out, size_t cap)
{
    const char *p = strstr(line, " data=");
    size_t      n = 0;

    if (p == NULL)
	return -1;
    for (p += 6; *p != '\0' && *p != ' '; p += 4) {
	int      v[4];
	unsigned k, octets;
	uint32_t w;

	for (k = 0; k < 4; k++) {
	    if (p[k] == '\0' || p[k] == ' ')
		return -1;
	    v[k] = p[k] == '=' ? -2 : b64_value(p[k]);
	    if (v[k] == -1 || (k < 2 && v[k] < 0))
		return -1;
	}
	octets = v[2] < 0 ? 1 : v[3] < 0 ? 2 : 3;
	w = ((uint32_t)v[0] << 18) | ((uint32_t)v[1] << 12) |
	    (v[2] >= 0 ? (uint32_t)v[2] << 6 : 0) |
	    (v[3] >= 0 ? (uint32_t)v[3] : 0);
	if (n + octets > cap)
	    return -1;
	out[n++] = (uint8_t)(w >> 16);
	if (octets > 1)
	    out[n++] = (uint8_t)(w >> 8);
	if (octets > 2)
	    out[n++] = (uint8_t)w;
    }
    return (long)n;
}

/* CIR line @p k: its keys, its origin, and the model's CIR whole. */
static const char *
cir_line_check(unsigned k, uint32_t xseq, const char *frame,
	       const struct dw1000_emulation_rx_diagnostics *diag,
	       const char *role)
{
    const char *l = cir_lines[k];
    char        want[112];
    long        n;

    snprintf(want, sizeof(want),
	     "CIR xseq=%lu frame=%s fp_index=%u rxpacc=%u len=%d data=",
	     (unsigned long)xseq, frame, (unsigned)diag->fp_index,
	     (unsigned)diag->rxpacc, DW1000_LEN_ACC_MEM);
    if (strncmp(l, want, strlen(want)) != 0)
	return REASON("CIR line %u: %.90s, want %s", k, l, want);
    snprintf(want, sizeof(want), " node=T1 role=%s run=-", role);
    if (strstr(l, want) == NULL)
	return REASON("CIR line %u, the origin: %s", k, strrchr(l, '='));
    n = cir_decode(l, cir_got, sizeof(cir_got));
    if (n != DW1000_LEN_ACC_MEM)
	return REASON("CIR line %u decodes to %ld octets", k, n);
    if (memcmp(cir_got, cir_fill, sizeof(cir_fill)) != 0)
	return REASON("CIR line %u is not the model's CIR", k);
    return NULL;
}

/* Two exchanges, four frames each, the stand-in answering: two CIR lines
 * an exchange, RESPONSE then REPORT, each written once the exchange's
 * two sends are out and before the next exchange's POLL. Double
 * buffered the driver has the receiver up again in rx_ok, where the
 * accumulator reads as zeros, so the CIR is the frame's only if the
 * probe turned it off for the read. */
static const char *
init_cir_run(struct stub *s, bool dblbuff)
{
    struct dw1000_probe_twr_params p = *twr_params(2, false, 0);
    struct dw1000_probe_twr_init_result r;
    const char *why;
    unsigned k;

    if (dblbuff && (why = node_dblbuff(true)) != NULL)
	return why;

    p.cir = true;
    cir_fill_set();
    model_rx(&init_diag, 0, model_cir);
    peer_set(s, PEER_ANSWERS, false);
    pthread_mutex_lock(&s->lock);
    s->ntx = 0;
    pthread_mutex_unlock(&s->lock);
    cir_stub     = s;
    cir_nlines   = 0;
    cir_setup[0] = '\0';
    nlines       = 0;

    r = dw1000_probe_twr_init_run(&dw, &p, "T1", collect);

    peer_set(s, PEER_OFF, false);
    cir_stub = NULL;
    model_cir = NULL;
    dw1000_emulation_rx_default(g_emulation, NULL);
    if (dblbuff && (why = node_dblbuff(false)) != NULL)
	return why;

    if (r.attempted != 2 || r.ok != 2)
	return REASON("attempted=%u ok=%u, wanted 2 and 2",
		      (unsigned)r.attempted, (unsigned)r.ok);
    if (strstr(cir_setup, " cir=1 ") == NULL)
	return REASON("SETUP: %s", cir_setup);
    if (cir_nlines != 4)
	return REASON("%u CIR lines, want 4", cir_nlines);
    for (k = 0; k < 4; k++) {
	const unsigned x = k / 2;

	if ((why = cir_line_check(k, x, k % 2 ? "report" : "response",
				  &init_diag, "twr end=init")) != NULL)
	    return why;
	if (cir_ntx[k] != 2 * (x + 1))
	    return REASON("CIR line %u written after %u sends, want %u:"
			  " after exchange %u, before the next", k,
			  cir_ntx[k], 2 * (x + 1), x);
    }
    return NULL;
}

static const char *
step_init_cir(struct stub *s)
{
    return init_cir_run(s, false);
}

static const char *
step_init_cir_dblbuff(struct stub *s)
{
    return init_cir_run(s, true);
}

/* --cir with --settle and a warm-up: the uncounted exchanges' CIRs are
 * read and dropped, so the run writes the counted ones' alone, two of
 * them, RESPONSE and REPORT, each exchange's numbered on the wire after
 * the phase and the warm-up. */
static const char *
step_init_cir_settle(struct stub *s)
{
    static const struct dw1000_probe_settle_params rule = {
	.interval_ms = 100, .window_s = 1, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 4,
    };
    struct dw1000_probe_twr_params p = *twr_params(2, false, 1);
    struct dw1000_probe_twr_init_result r;
    const char *why;

    p.cir           = true;
    p.settle        = true;
    p.settle_params = rule;
    cir_fill_set();
    model_rx(&init_diag, 0, model_cir);
    peer_set(s, PEER_ANSWERS, false);
    cir_stub     = NULL;
    cir_nlines   = 0;
    cir_setup[0] = '\0';
    nlines       = 0;

    r = dw1000_probe_twr_init_run(&dw, &p, "T1", collect);

    peer_set(s, PEER_OFF, false);
    model_cir = NULL;
    dw1000_emulation_rx_default(g_emulation, NULL);

    if (r.attempted != 2 || r.ok != 2 ||
	r.settle_init != DW1000_PROBE_SETTLE_SETTLED)
	return REASON("attempted=%u ok=%u settle_init=%s",
		      (unsigned)r.attempted, (unsigned)r.ok,
		      dw1000_probe_settle_state_name(r.settle_init));
    if (cir_nlines != 4)
	return REASON("%u CIR lines after %u settle exchanges and a warm-up,"
		      " want the counted ones' 4", cir_nlines,
		      (unsigned)r.settled_after);
    for (unsigned k = 0; k < 4; k++)
	if ((why = cir_line_check(k, r.settled_after + 1 + k / 2,
				  k % 2 ? "report" : "response",
				  &init_diag, "twr end=init")) != NULL)
	    return why;
    return NULL;
}

/* Run the responder over one POLL, the FINAL after its RESPONSE
 * carrying @p final_xseq and the queue's second frame, if any, on the
 * re-arm after that; the CIR lines in cir_lines[]. */
static struct dw1000_probe_twr_resp_result
resp_cir_run(struct stub *s, uint32_t final_xseq,
	     const struct dw1000_emulation_rx_diagnostics *fin)
{
    struct dw1000_probe_twr_params p = *twr_params(1, false, 0);
    struct dw1000_probe_twr_resp_result r;

    p.cir = true;
    cir_fill_set();
    model_rx(&init_diag, 0, model_cir);
    pthread_mutex_lock(&s->lock);
    s->peer        = PEER_OFF;
    s->ntx         = 0;
    s->final_after = true;
    s->final_xseq  = final_xseq;
    s->final_diag  = fin;
    pthread_mutex_unlock(&s->lock);
    cir_stub     = s;
    cir_nlines   = 0;
    cir_setup[0] = '\0';
    nlines       = 0;

    r = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->final_after = false;
    s->final_diag  = NULL;
    pthread_mutex_unlock(&s->lock);
    cir_stub = NULL;
    model_cir = NULL;
    dw1000_emulation_rx_default(g_emulation, NULL);
    return r;
}

/* An uncounted POLL: the CIRs of the POLL and the FINAL are read, and
 * no line is written. */
static const char *
step_resp_cir_uncounted(struct stub *s)
{
    struct dw1000_probe_twr_resp_result r;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    enqueue_poll_flags(s, 5, 0x01);
    r = resp_cir_run(s, 5, &final_diag);

    if (r.polled != 1 || r.answered != 1 || r.uncounted != 1)
	return REASON("polled=%u answered=%u uncounted=%u, wanted 1, 1, 1",
		      (unsigned)r.polled, (unsigned)r.answered,
		      (unsigned)r.uncounted);
    if (cir_nlines != 0)
	return REASON("%u CIR lines for an uncounted exchange: %s",
		      cir_nlines, cir_lines[0]);
    return NULL;
}

/* One exchange: the POLL's CIR line and the FINAL's, each with its own
 * diagnostics, written once the RESPONSE and the REPORT are out. */
static const char *
step_resp_cir(struct stub *s)
{
    const uint32_t xseq = 0x0a0b0c0du;
    struct dw1000_probe_twr_resp_result r;
    const char *why;
    unsigned k;

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    enqueue(s, "dwp", 'P', xseq, OWN_ADDR, PEER_ADDR, 12);
    r = resp_cir_run(s, xseq, &final_diag);

    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1",
		      (unsigned)r.polled, (unsigned)r.answered);
    if (strstr(cir_setup, " cir=1 ") == NULL)
	return REASON("SETUP: %s", cir_setup);
    if (cir_nlines != 2)
	return REASON("%u CIR lines, want 2", cir_nlines);
    if ((why = cir_line_check(0, xseq, "poll", &init_diag,
			      "twr end=resp")) != NULL ||
	(why = cir_line_check(1, xseq, "final", &final_diag,
			      "twr end=resp")) != NULL)
	return why;
    for (k = 0; k < 2; k++)
	if (cir_ntx[k] != 2)
	    return REASON("CIR line %u written after %u sends, want 2",
			  k, cir_ntx[k]);
    return NULL;
}

/* A third frame accepted in one exchange: the POLL, a FINAL of another
 * exchange (dropped by the wait as drop_seq, its CIR read all the
 * same: rx_ok cannot tell), and the exchange's own FINAL on the re-arm.
 * Two CIRs are kept whole, the third is printed as a lost one. */
static const char *
step_resp_cir_lost(struct stub *s)
{
    const uint32_t xseq  = 0x01020304u;
    const uint32_t other = 0x00000004u;
    struct dw1000_probe_twr_resp_result r;
    const char *why;
    char want[112];

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    pthread_mutex_unlock(&s->lock);
    enqueue(s, "dwp", 'P', xseq, OWN_ADDR, PEER_ADDR, 12);
    enqueue(s, "dwp", 'F', xseq, OWN_ADDR, PEER_ADDR, 12);
    r = resp_cir_run(s, other, NULL);

    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1",
		      (unsigned)r.polled, (unsigned)r.answered);
    if (cir_nlines != 3)
	return REASON("%u CIR lines, want 3", cir_nlines);
    if ((why = cir_line_check(0, xseq, "poll", &init_diag,
			      "twr end=resp")) != NULL ||
	(why = cir_line_check(1, other, "final", &init_diag,
			      "twr end=resp")) != NULL)
	return why;
    snprintf(want, sizeof(want),
	     "CIR xseq=%lu frame=final fp_index=%u rxpacc=%u len=0 data=-"
	     " node=T1 role=twr end=resp run=-", (unsigned long)xseq,
	     (unsigned)init_diag.fp_index, (unsigned)init_diag.rxpacc);
    if (strcmp(cir_lines[2], want) != 0)
	return REASON("the lost CIR: %s", cir_lines[2]);
    return NULL;
}

/* Single-sided in CIR mode the responder pauses report_delay_cir_us
 * before REPORT, not report_delay_us: the RESPONSE's request and the
 * REPORT's, on the host's clock as the medium dates them, are at least
 * that far apart. Set to 30 ms against 2 ms, so a lower bound alone
 * tells them apart; the slack is for the two clocks, the medium's and
 * the node's. */
static const char *
step_resp_cir_ss_report_delay(struct stub *s)
{
    const uint32_t xseq = 5;
    struct dw1000_probe_twr_params p = *twr_params(1, true, 0);
    struct dw1000_probe_twr_resp_result r;
    uint64_t at[2] = { 0, 0 };
    char     type[2] = { 0, 0 };
    unsigned ntx;

    p.cir                 = true;
    p.report_delay_us     = 2000U;
    p.report_delay_cir_us = 30000U;
    /* The longer pause lengthens the attempt: a wait that still takes
     * the default gap with 3 POLLs lost. */
    p.poll_timeout_us     = 1000000U;
    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    s->peer   = PEER_OFF;
    s->ntx    = 0;
    pthread_mutex_unlock(&s->lock);
    model_rx(&init_diag, 0, NULL);
    enqueue(s, "dwp", 'P', xseq, OWN_ADDR, PEER_ADDR, 12);
    cir_nlines = 0;
    nlines     = 0;

    r = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);

    pthread_mutex_lock(&s->lock);
    s->queued = s->sent = 0;
    ntx = s->ntx;
    if (ntx >= 2) {
	at[0]   = s->tx_at[0];
	at[1]   = s->tx_at[1];
	type[0] = (char)s->tx_hdr[0][3];
	type[1] = (char)s->tx_hdr[1][3];
    }
    pthread_mutex_unlock(&s->lock);
    dw1000_emulation_rx_default(g_emulation, NULL);

    if (r.polled != 1 || r.answered != 1)
	return REASON("polled=%u answered=%u, wanted 1 and 1",
		      (unsigned)r.polled, (unsigned)r.answered);
    if (ntx != 2 || type[0] != 'R' || type[1] != 'T')
	return REASON("%u sends (%c, %c), want RESPONSE then REPORT", ntx,
		      type[0] ? type[0] : '-', type[1] ? type[1] : '-');
    if (at[1] - at[0] < 25000u)
	return REASON("REPORT %" PRIu64 " us after RESPONSE, want at least"
		      " the 30 ms report_delay_cir_us", at[1] - at[0]);
    return NULL;
}
#else
/* Without the accumulator a run in CIR mode is refused, at either end,
 * before anything is sent or emitted. */
static const char *
step_cir_refused(struct stub *s)
{
    struct dw1000_probe_twr_params p = *twr_params(1, false, 0);
    struct dw1000_probe_twr_init_result ri;
    struct dw1000_probe_twr_resp_result rr;
    unsigned ntx;

    p.cir = true;
    pthread_mutex_lock(&s->lock);
    s->ntx = 0;
    pthread_mutex_unlock(&s->lock);
    nlines = 0;
    ri = dw1000_probe_twr_init_run(&dw, &p, "T1", collect);
    rr = dw1000_probe_twr_resp_run(&dw, &p, "T1", collect);
    pthread_mutex_lock(&s->lock);
    ntx = s->ntx;
    pthread_mutex_unlock(&s->lock);

    if (!ri.failed || !rr.failed)
	return REASON("initiator failed=%d, responder failed=%d, want both",
		      ri.failed, rr.failed);
    if (nlines != 0 || ntx != 0)
	return REASON("%u lines emitted, %u sends, want none", nlines, ntx);
    return NULL;
}
#endif

/*----------------------------------------------------------------------*/
/* Bring-up                                                             */
/*----------------------------------------------------------------------*/

static bool
stub_start(struct stub *s, const char *path, pthread_t *thread)
{
    struct sockaddr_un addr;

    memset(s, 0, sizeof(*s));
    s->fd    = -1;
    s->clock = STUB_CLOCK_START;
    pthread_mutex_init(&s->lock, NULL);

    if ((size_t)snprintf(s->path, sizeof(s->path), "%s", path) >=
	sizeof(s->path))
	return false;

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    memcpy(addr.sun_path, s->path, strlen(s->path));

    if ((s->fd = socket(AF_UNIX, SOCK_DGRAM, 0)) < 0)
	return false;
    if (bind(s->fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
	return false;

    return pthread_create(thread, NULL, stub_medium, s) == 0;
}

/*----------------------------------------------------------------------*/
/* The twr steps, single and double buffered                            */
/*----------------------------------------------------------------------*/

/* The steps that run the twr roles, run once single buffered and once
 * double buffered, as the Unix probe runs by default; twr_pass is the
 * suffix that names the second run's lines apart. Not here: the steps
 * that choose the buffering themselves (step_resp_listen_unwatched(),
 * the initiator's two CIR steps), and those that run no role. */
static const char *twr_pass = "";

static void
twr_step(const char *what, const char *why)
{
    char name[160];

    snprintf(name, sizeof(name), "%s%s", what, twr_pass);
    step(name, why);
}

static void
twr_steps(struct stub *s)
{
    twr_step("a run nobody answers ends", step_silence(s));
    twr_step("and says what it heard",    step_account(s));
    twr_step("a header short of its CRC", step_short_header(s));
    twr_step("a single-buffered responder answers after a foreign frame",
	     step_resp_after_foreign(s));
    twr_step("responder: a 32-bit xseq",  step_resp_xseq_wide(s));
    twr_step("responder: hears the POLL after a rejected frame",
	     step_resp_after_rejected(s));
    twr_step("responder: hears the next POLL after a rejected FINAL",
	     step_resp_after_rejected_final(s));
    twr_step("responder: keeps its run through a POLL lost",
	     step_resp_lost_polls(s, 1));
    twr_step("responder: keeps its run through 3 POLLs lost in a row",
	     step_resp_lost_polls(s, 3));
    twr_step("responder: TWRR line, FINAL heard",
	     WATCHED(1, step_resp_twrr_full(s)));
    twr_step("responder: REPORT carries the die read after the last one",
	     WATCHED(2, step_resp_die_carried(s)));
    twr_step("responder: TWRR line, FINAL withheld",
	     step_resp_twrr_no_final(s));
    twr_step("responder: TWRR line, single-sided", step_resp_twrr_ss(s));
    twr_step("responder: an uncounted POLL, served, no TWRR line",
	     step_resp_uncounted(s));
    twr_step("responder: each outcome its END key", step_resp_outcomes(s));
    twr_step("responder: a FINAL from another source",
	     step_resp_foreign_src(s));
#if defined(DW1000_PROBE_TEST_SPI_LOG)
    twr_step("responder: the receiver window before REPORT",
	     step_resp_listen(s));
    twr_step("initiator: --listen=poll, the receiver window before POLL",
	     step_init_listen(s));
    twr_step("initiator: an error reported in the idle after the listen",
	     step_init_listen_idle_error(s));
#endif
    twr_step("responder: the three reply modes", step_resp_reply(s));
    twr_step("responder: a lead already past is counted late",
	     step_resp_reply_late(s));
    twr_step("responder: the reply time's range", step_resp_reply_range(s));
    twr_step("initiator: the reply mode REPORT brought",
	     step_init_reply(s));
    twr_step("every line on the console numbered and checked",
	     step_console_numbered(s));
    twr_step("initiator: four frames",
	     WATCHED(1, step_init_resolves(s)));
    twr_step("initiator: --settle, both dies, then the run",
	     step_init_settle(s));
    twr_step("initiator: interval offset", step_init_interval(s));
    twr_step("initiator: --len pads POLL and FINAL",
	     step_init_payload(s));
    twr_step("responder: --len pads RESPONSE and REPORT",
	     step_resp_payload(s));
    twr_step("initiator: a RESPONSE from another source",
	     step_init_foreign_src(s));
    twr_step("the reception account partitions rx_frames",
	     step_init_account(s));
    twr_step("initiator: a frame for another node while REPORT is awaited",
	     step_init_report_wait_dst(s));
    twr_step("initiator: negative warm-up", step_init_negative_warmup(s));
    twr_step("twr: equal addresses", step_equal_addresses(s));
    twr_step("initiator: single-sided",   step_init_ss(s));
    twr_step("initiator: REPORT lost",    step_init_no_report(s));
    twr_step("initiator: no die in REPORT", step_init_no_die(s));
    twr_step("initiator: a REPORT with no PMSC_STATE", step_init_no_pmsc(s));
    twr_step("initiator: no t_rf in REPORT", step_init_no_t_rf(s));
    twr_step("initiator: a distance past int32_t",
	     step_init_bad_distance(s));
    twr_step("initiator: nobody answers", step_init_nobody(s));
    twr_step("initiator: END counts the uncounted exchanges",
	     step_init_uncounted_end(s));
#if defined(DW1000_EMULATION_TEST_HOOKS)
    twr_step("a frame completed, its edge held, before STATS is counted",
	     step_stats_takes_held_frame(s));
#endif
}

static void
twr_repro_steps(struct stub *s)
{
    twr_step("reproducible from its log: twr init", step_repro_twr_init(s));
    twr_step("reproducible from its log: twr resp", step_repro_twr_resp(s));
}

static void
twr_cir_steps(struct stub *s)
{
#if DW1000_WITH_ACCUMULATOR
    twr_step("responder: CIR lines of POLL and FINAL", step_resp_cir(s));
    twr_step("responder: no CIR line for an uncounted POLL",
	     step_resp_cir_uncounted(s));
    twr_step("responder: a third CIR is printed lost",
	     step_resp_cir_lost(s));
    twr_step("responder: single-sided CIR pauses report_delay_cir_us",
	     step_resp_cir_ss_report_delay(s));
#else
    twr_step("CIR mode refused without the accumulator",
	     step_cir_refused(s));
#endif
}

/* The twr steps again, the node double buffered and the stub delivering
 * by time; then the node single buffered, as the other steps want it. */
static void
twr_steps_dblbuff(struct stub *s)
{
    const char *why;

    if ((why = node_dblbuff(true)) != NULL) {
	step("the node restarted double buffered", why);
	return;
    }
    pthread_mutex_lock(&s->lock);
    s->timed = true;
    pthread_mutex_unlock(&s->lock);
    twr_pass = " (double buffered)";

    twr_steps(s);
    twr_repro_steps(s);
    twr_cir_steps(s);

    twr_pass = "";
    pthread_mutex_lock(&s->lock);
    s->timed = false;
    pthread_mutex_unlock(&s->lock);
    if ((why = node_dblbuff(false)) != NULL)
	step("the node restarted single buffered", why);
}

int
main(void)
{
    char dir[128];
    char sockpath[sizeof(((struct sockaddr_un *)0)->sun_path)];
    struct stub  stub;
    pthread_t    stub_thread;
    rsvc_t      *rsvc;
    struct dw1000_emulation *emulation;
    struct stat  st;

    static struct dw1000_ioline ioline_irq   = { .line = DW1000_IOLINE_IRQ };
    static struct dw1000_ioline ioline_reset = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t  spi;

    static dw1000_config_t config = {
	.spi              = &spi,
	.irq              = &ioline_irq,
	.reset            = &ioline_reset,
	.wakeup           = NULL,
	.leds             = 0,
	.lde_loading      = 1,
	.dblbuff          = 0,
	.rxauto           = 0,   /* the probe's timeout and error callbacks
				  * re-arm */
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	/* The probe's callbacks, as an application registers them, tx_done
	 * through the wrapper above. Single buffered its rx_ok captures and
	 * does not re-arm outside the tx role's io=rearm, so putting the
	 * receiver back up after a frame is the role's own job here, and a
	 * test that re-armed in its place would hide a role that does not. */
	.cb.tx_done       = cb_tx_done,
	.cb.rx_ok         = dw1000_probe_cb_rx_ok,
	.cb.rx_error      = dw1000_probe_cb_rx_error,
	.cb.rx_timeout    = dw1000_probe_cb_rx_timeout,
    };
    cfgp = &config;

    /* The probe's own radio, minus what the model does not need. */
    struct dw1000_radio radio = {
	.channel  = 5,
	.prf      = DW1000_PRF_64MHZ,
	.rx_pac   = DW1000_PAC8,
	.tx_plen  = DW1000_PLEN_128,
	.tx_pcode = 10,
	.rx_pcode = 10,
	.bitrate  = DW1000_BITRATE_6800KBPS,
	.tx_power = DW1000_TX_POWER_AUTO,
	.proprietary.sfd = 0,
    };

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(60);

    if (!make_socket_dir("probe", dir, sizeof(dir), sockpath, sizeof(sockpath))) {
	fprintf(stderr, "exchange: cannot make a socket directory\n");
	return 1;
    }
    if (!stub_start(&stub, sockpath, &stub_thread)) {
	fprintf(stderr, "exchange: cannot start the stub medium: %s\n",
		strerror(errno));
	return 1;
    }
    if ((rsvc = rsvc_open(sockpath, (char *)"probe", NULL)) == NULL) {
	fprintf(stderr, "exchange: rsvc_open failed\n");
	return 1;
    }

    emulation = dw1000_emulation_create(rsvc, line_cb, NULL);
    g_emulation = emulation;
    die_watch_emulation = emulation;
    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0) {
	fprintf(stderr, "exchange: dw1000_initialise failed\n");
	return 1;
    }
    if (dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "exchange: dw1000_configure failed\n");
	return 1;
    }

    step("the reset line silences the chip while held",
	 step_reset_check());
#if defined(DW1000_EMULATION_TEST_HOOKS)
    step("a reset line that does not reach the chip is caught",
	 step_reset_check_unwired());
#endif
    twr_steps(&stub);
    step("the gap rule leaves room for 3 POLLs lost, at its bound",
	 step_gap_rule());
    step("a rejection counts under its first reason",
	 step_reject_reason());
    step("twr parameters: each refusal", step_twr_params_valid(&stub));
#if defined(DW1000_PROBE_TEST_SPI_LOG)
    step("responder: a POLL heard in the listen is unwatched",
	 step_resp_listen_unwatched(&stub));
#endif
    step("initiator: a count past 65535", step_init_count_wide());
    step("tx sends and is told",      step_tx(&stub));
    step("tx jitter, within its slot", step_tx_jitter(&stub));
    step("tx --len pads its frame",   step_tx_len(&stub));
    step("tx behind its slot",        step_tx_behind(&stub));
    step("a tx run behind its slots still samples",
	 step_tx_behind_samples(&stub));
    step("a completion whose edge was lost is taken before the next send",
	 step_tx_edge_lost(&stub));
    step("a sample due at a slot is taken after its send",
	 step_tx_sample_after_send(&stub));
    step("an overdue slot takes the last completion before its send",
	 step_tx_overdue_completes(&stub));
    step("a send behind a frame on the air is refused as busy",
	 step_tx_on_air(&stub));
    step("dsend, and late",           step_dsend(&stub));
    step("dsend samples between sends", step_dsend_samples_between_sends(&stub));
    step("dsend under load", WATCHED(2, step_dsend_load(&stub)));
    step("dsend --io samples only clear of the next slot",
	 WATCHED(4, step_dsend_io_guard(&stub)));
    step("rx counts, and rejections", step_rx(&stub));
    step("rx counts an overrun apart, and hears after it",
	 step_rx_overrun(&stub));
    step("rx reads each TEMP with the receiver down, then on again",
	 WATCHED(3, step_rx_temp_receiver_on(&stub)));
    step("rx ends when settled",      step_rx_settle(&stub));
    step("temperature samples", WATCHED(2, step_temperature(&stub)));
    step("temperature ends when settled",
	 step_temperature_settle(&stub));
    {
	/* Its reads come early by design: the watch must see them, and
	 * they are left out of the whole test's. */
	const struct die_watch all = die_watch_all;
	const char *why = step_temperature_rxoff(&stub);

	if (why == NULL && die_watch_all.bad == all.bad)
	    why = "the watch saw no early read of --rxoff";
	die_watch_all = all;
	step("temperature --rxoff reads after each delay, receiver idle",
	     why);
    }
    step("an interval below the tick is honoured",
	 step_short_interval(&stub));
    step("an interval out of range is refused",
	 step_interval_refused(&stub));
    step("radio options and refusals",step_radio_options(&stub));
    step("value parsers",             step_value_parsers(&stub));
    step("SETUP line follows the chip",step_radio_line(&stub));
    twr_repro_steps(&stub);
    step("reproducible from its log: tx", step_repro_tx(&stub));
#if DW1000_WITH_EXTENDED_SEND
    step("reproducible from its log: dsend", step_repro_dsend(&stub));
#endif
    step("reproducible from its log: rx --settle", step_repro_rx(&stub));
    step("reproducible from its log: temperature",
	 step_repro_temperature(&stub));
    step("reproducible from its log: temperature --settle",
	 step_repro_temperature_settle(&stub));
    step("no run described: the lines say so", step_repro_no_run(&stub));
#if DW1000_WITH_ACCUMULATOR
    step("initiator: CIR lines between exchanges", step_init_cir(&stub));
    step("initiator: no CIR line for the settle phase or the warm-up",
	 step_init_cir_settle(&stub));
    step("initiator: CIR lines, double buffered",
	 step_init_cir_dblbuff(&stub));
#endif
    twr_cir_steps(&stub);
    twr_steps_dblbuff(&stub);

    dw1000_txrx_off(&dw);
    dw1000_emulation_stop(emulation);
    rsvc_close(rsvc);
    pthread_join(stub_thread, NULL);
    dw1000_emulation_destroy(emulation);
    rsvc_free(rsvc);
    close(stub.fd);

    unlink(sockpath);
    step("every twr END accounts for each exchange, single and double"
	 " buffered", end_watch_verdict());
    step("every die value read with the chip idle, 1 ms after the receiver"
	 " stopped", die_watch_verdict(&die_watch_all, 1, reason,
				       sizeof(reason)));
    step("cleanup", (rmdir(dir) == 0 && stat(dir, &st) < 0 && errno == ENOENT)
		    ? NULL
		    : REASON("the socket directory %s is still there", dir));

    return failures == 0 ? 0 : 1;
}

// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
