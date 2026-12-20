/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_EXCHANGE_H
#define DW1000_PROBE_EXCHANGE_H

/**
 * @file    exchange.h
 * @brief   The two-node ranging exchange: twr init / twr resp.
 *
 * Chip mechanism, not host or bench: the wire frame, the four-frame
 * state machine and the two roles live here, driven through
 * <dw1000/dw1000.h> and the host primitives in <dw1000/probe/osal.h>.
 * Nothing here prints to an operator: dw1000_emit() is called
 * only for lines that are safe to emit (SETUP and READY, before anything
 * is in flight, and in CIR mode the CIR lines, between exchanges),
 * everything else goes to the caller's @p emit_line, and
 * nothing here knows a shell, a console or an argv. An
 * application reports what these return however it reports anything
 * else.
 *
 * A role owns the chip while it runs, here and in <dw1000/probe/solo.h>:
 * it waits on the interrupt latch (dw1000_wait()) and runs
 * dw1000_process_events() itself, the interrupts masked around it, so
 * the probe's radio callbacks (<dw1000/probe/callbacks.h>), which the
 * application registers, run on the thread that called the role,
 * inside it. Nothing else touches the chip meanwhile, and nothing
 * else calls dw1000_process_events(): the application's interrupt
 * handler only calls dw1000_wake().
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/listen.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/settle.h>

/*===========================================================================*/
/* Results                                                                   */
/*===========================================================================*/

/**
 * @brief What one twr init run produced.
 *
 * The roles print nothing to an operator; these counts are what an
 * application reports, in whatever form it reports anything.
 */
struct dw1000_probe_twr_init_result {
    uint32_t attempted;     /**< counted exchanges only; warm-up and
                                 settle excluded                      */
    uint32_t ok;            /**< of @p attempted, how many records
                                 have DW1000_PROBE_STATUS_OK: the
                                 STATS line's `ok=`                   */
    bool     failed;        /**< the parameters were refused (invalid):
                                 nothing was sent or emitted          */
    uint32_t settled_after; /**< exchanges the settle phase ran; 0
                                 without dw1000_probe_twr_params::settle */
    dw1000_probe_settle_state_t settle_init; /**< this die's verdict:
                                 SETTLED or GAVE_UP, SAMPLING without
                                 the settle phase                     */
    dw1000_probe_settle_state_t settle_resp; /**< the responder's, from
                                 its REPORTs                          */
    uint32_t uncounted;     /**< exchanges not counted: the settle
                                 phase's and the warm-up's, each run
                                 and written as no line              */
    uint32_t uncounted_ok;  /**< of @p uncounted, how many records had
                                 DW1000_PROBE_STATUS_OK               */
    uint32_t uncounted_no_response; /**< of @p uncounted, how many had
                                 DW1000_PROBE_STATUS_NO_RESPONSE: a
                                 POLL sent and no RESPONSE heard     */
};

/**
 * @brief What one twr resp run produced.
 */
struct dw1000_probe_twr_resp_result {
    uint32_t polled;        /**< POLLs answered with a RESPONSE attempt,
                                 the initiator's uncounted ones included.
                                 Each has one outcome: @p answered,
                                 @p report_failed, @p reply_late,
                                 @p response_failed or @p no_final, the
                                 five adding up to @p polled           */
    uint32_t answered;      /**< of @p polled, how many REPORTs left     */
    uint32_t report_failed; /**< REPORT sends the driver did not confirm:
                                 counted so that "the initiator did not
                                 hear it" and "it never left" are told
                                 apart, the initiator's record saying
                                 `no-report` either way                  */
    uint32_t reply_late;    /**< `lead` replies the chip refused as too
                                 late (DW1000_TX_ERR_TOO_LATE): each is
                                 an exchange with no RESPONSE, its TWRR
                                 line `sent=none`, the initiator's
                                 record `no-response`                    */
    uint32_t uncounted;     /**< of @p polled, the POLLs that said their
                                 exchange is uncounted (the initiator's
                                 settle phase and warm-up): served, no
                                 TWRR or CIR line                        */
    uint32_t response_failed; /**< RESPONSE sends that did not leave
                                 (not started, or no completion within
                                 the settle window): no REPORT           */
    uint32_t no_final;      /**< four-frame, a RESPONSE left and no
                                 FINAL came within frame_timeout_us: no
                                 REPORT. 0 single-sided                  */
    uint32_t uncounted_answered; /**< of @p uncounted, how many REPORTs
                                 left: the counted exchanges' loss is
                                 (@p polled - @p uncounted) - (@p answered
                                 - @p uncounted_answered)                */
    bool     failed;        /**< the parameters were refused (invalid):
                                 nothing was sent or emitted          */
};

/*===========================================================================*/
/* Parameters                                                                */
/*===========================================================================*/

/**
 * @brief A frame of the exchange, as `--listen` names it.
 *
 * Which of them can take a listen before it, the exchange's timing
 * unchanged, is dw1000_probe_twr_params_valid()'s: POLL and REPORT.
 */
typedef enum {
    DW1000_PROBE_TWR_FRAME_NONE = 0,   /**< no frame: no listen          */
    DW1000_PROBE_TWR_FRAME_POLL,       /**< `poll`, the initiator's      */
    DW1000_PROBE_TWR_FRAME_RESPONSE,   /**< `response`, the responder's  */
    DW1000_PROBE_TWR_FRAME_FINAL,      /**< `final`, the initiator's     */
    DW1000_PROBE_TWR_FRAME_REPORT,     /**< `report`, the responder's    */
    DW1000_PROBE_TWR_FRAME__COUNT
} dw1000_probe_twr_frame_t;

/**
 * @brief The frames' names, indexed by dw1000_probe_twr_frame_t: `-`
 *        for none, then `poll` `response` `final` `report`, then NULL.
 */
extern const char *const
    dw1000_probe_twr_frame_names[DW1000_PROBE_TWR_FRAME__COUNT + 1];

/**
 * @brief What a twr init or twr resp run is asked to do.
 *
 * The timings are the harness's and the radio's, not the exchange's: a
 * bench with a different head start wants a different first budget, and
 * the test suite cuts the two POLL budgets to milliseconds, which is the
 * only way a gate can prove a wait ends without waiting out the wait.
 */
struct dw1000_probe_twr_params {
    long     count;       /**< twr init: counted exchanges; twr resp: the
                               most POLLs to answer, warm-up included     */
    bool     ss;          /**< single-sided exchange (three frames); the
                               other end must agree                       */
    long     warmup;      /**< twr init: exchanges run first and never
                               counted; ignored by twr resp               */
    uint16_t own_addr;    /**< this node's address                        */
    uint16_t peer_addr;   /**< twr init: the responder's address, which
                               must differ from own_addr; ignored by
                               twr resp, which answers whoever polls it   */

    uint32_t frame_timeout_us;
                          /**< default per-frame wait: ample at bench
                               ranges (brief's own figure). A constant,
                               not a magic number, because it is a
                               deliberate budget, not a measured one.
                               Passed straight to dw1000_rx_set_timeout(),
                               whose unit is "UWB microseconds"
                               (~1.0256 standard us, per the DW1000 UM),
                               close enough to a plain microsecond at
                               this magnitude that no conversion is
                               applied. At most 65535, the chip's 16-bit
                               field                                      */
    uint32_t gap_us;      /**< gap between exchanges: a short pause so the
                               initiator does not hammer the channel back
                               to back, counted from the end of an
                               exchange; in CIR mode the CIR lines are
                               written inside it. The responder waits
                               @p poll_timeout_us for each POLL after the
                               first, so the gap plus the most an
                               attempt can take must fit in it four
                               times, three POLLs lost in a row
                               (DW1000_PROBE_TWR_POLLS_LOST_MAX):
                               dw1000_probe_twr_params_valid() states
                               that bound and refuses a gap past it       */
    uint32_t first_poll_timeout_us;
                          /**< how long a responder waits for the FIRST
                               POLL of a run. Generous, because the gap it
                               has to cover is the harness's and not the
                               radio's: the responder is started first,
                               and the initiator follows after a fixed
                               head start the harness states rather than
                               detects (12 s on this bench). It cannot
                               detect it, because the READY line a poller
                               would look for does not reach the log until
                               the session ends; see
                               dw1000_probe_ready_format() in
                               <dw1000/probe/record.h>. Sixty seconds
                               covers that head start with room to spare,
                               and still ends a run that nobody ever
                               answered                                   */
    uint32_t poll_timeout_us;
                          /**< the same for every POLL after the first, by
                               which time the initiator is known to be
                               running: between two of its POLLs there is
                               at most its gap and the longest an attempt
                               can take (see @p gap_us and
                               dw1000_probe_twr_params_valid(), which
                               refuses a gap that this wait cannot
                               cover), some 0.2 s with the defaults. A
                               POLL lost (rejected by the chip, or not
                               heard) stretches the wait by one such
                               period, and the gap is bounded so that
                               DW1000_PROBE_TWR_POLLS_LOST_MAX lost in a
                               row still leave the run going, four
                               periods below the ten seconds; the
                               check covers the initiator's gap only
                               when the responder is given it too. What
                               it buys is that an initiator which stops
                               mid-run leaves a short tail of
                               no-poll records and a STATS line, instead
                               of a responder that never returns          */
    uint32_t report_delay_us;
                          /**< the responder's pause before REPORT. REPORT
                               carries the responder's instants and takes
                               none, so its timing is free, and this pause
                               is what buys the initiator's receiver the
                               time to come up: after FINAL the chip has
                               it up already (WAIT4RESP), after RESPONSE
                               in a single-sided exchange the initiator
                               arms it by hand, which a board takes the
                               better part of a millisecond to do. Two
                               milliseconds covers both with room, and
                               costs the exchange nothing it measures.
                               A single-sided run in CIR mode takes
                               @p report_delay_cir_us instead          */
    uint32_t report_delay_cir_us;
                          /**< the pause before REPORT, used instead of
                               @p report_delay_us by both ends (the
                               responder's pause, the initiator's
                               deadline for REPORT) when the run is
                               single-sided and in CIR mode: the
                               initiator then reads the RESPONSE's CIR
                               (about 1.7 ms of SPI on a Pi) before it
                               arms its receiver for REPORT, which the
                               shorter pause leaves almost no room for.
                               Four milliseconds covers the read and the
                               arming; that margin is unconfirmed on a
                               Pi. The longer pause applies only when
                               both ends run in CIR mode (`--cir` at
                               each): a responder without it pauses
                               @p report_delay_us                         */
    bool     cir;         /**< CIR mode: the channel impulse response of
                               every frame of an exchange this node
                               receives (initiator: RESPONSE and REPORT;
                               responder: POLL and FINAL), read in rx_ok
                               and written as a `CIR` line between
                               exchanges, the uncounted ones' (settle
                               phase, warm-up) read and dropped, straight to
                               dw1000_emit(). About 1.7 ms of SPI a read
                               on a Pi at 20 MHz, inside the exchange, so
                               the reply delays grow and a CIR run is not
                               comparable with a run without; the SETUP
                               line's `cir=` tells them apart. @p gap_us
                               must cover the write, at both ends. Needs
                               the driver's accumulator read
                               (DW1000_WITH_ACCUMULATOR): without it the
                               parameters are refused                     */
    uint8_t  len;         /**< the PSDU length, in octets, CRC included,
                               a frame this end sends is padded to when
                               it is shorter: 0 sends each at its own
                               length, otherwise
                               DW1000_PROBE_LEN_MIN to
                               DW1000_PROBE_LEN_MAX (`--len`). A frame
                               already that long goes out unchanged (a
                               REPORT, 62 octets, is not cut by a smaller
                               setting). The pad is zeros after the
                               frame's own fields, and the receiving end
                               ignores it. Each end pads what it sends:
                               the initiator its POLL and FINAL, the
                               responder its RESPONSE and REPORT. The
                               exchange completes whatever
                               the two ends are given; for every frame of
                               it to have one length, give both the same
                               value                                      */
    dw1000_probe_reply_t reply;
                          /**< twr resp: how RESPONSE is timed against
                               the POLL it answers (the initiator ignores
                               it, and learns the responder's from
                               REPORT). DW1000_PROBE_REPLY_IMMEDIATE sends
                               it at once; DW1000_PROBE_REPLY_LEAD as a
                               delayed send, DX_TIME the POLL's RX
                               timestamp plus @p reply_us;
                               DW1000_PROBE_REPLY_WAIT at once, once the
                               host has waited @p reply_us from the rx_ok
                               that took the POLL (its host time: no SPI
                               is added to the path). Single- and
                               double-sided alike; FINAL is the
                               initiator's and is not affected          */
    uint32_t reply_us;    /**< the reply time of `lead` and `wait`, in
                               microseconds; 0 for `immediate`. Its range
                               is dw1000_probe_twr_reply_range()'s      */
    uint8_t  listen_frame;
                          /**< the frame @p listen comes before, a
                               dw1000_probe_twr_frame_t: none, POLL
                               (twr init) or REPORT (twr resp); each end
                               acts on the frame it sends and ignores
                               the other's. RESPONSE and FINAL are
                               refused: each answers the frame its
                               receiver just took, after the reply time
                               the exchange measures                      */
    struct dw1000_probe_listen listen;
                          /**< the history before @p listen_frame: the
                               receiver on @p listen.listen_us, then
                               taken down @p listen.idle_us before the
                               frame's send, the radio idle for them; 0
                               idle leaves the send's own idle to take
                               it down. The frame keeps its time: REPORT
                               its pause after the exchange
                               (@p report_delay_us), the receiver coming
                               up at the pause's end less the two; POLL
                               the end of @p gap_us, which holds the
                               two, the first POLL after them. A frame
                               the receiver takes in the window is not
                               expected: it is dropped and counted in
                               the STATS line's `drop_unwatched`. The
                               two together at most @p report_delay_us
                               (REPORT) or @p gap_us (POLL) less
                               DW1000_PROBE_TWR_LISTEN_MARGIN_US; 0 0
                               with no frame                              */
    bool     settle;      /**< twr init: before the warm-up, exchanges
                               uncounted until both dies have settled
                               under @p settle_params, or the rule has
                               given up (dw1000_probe_twr_init_run());
                               ignored by twr resp                        */
    struct dw1000_probe_settle_params settle_params;
                          /**< the rule, its interval the one each die's
                               series is sampled at; valid
                               (dw1000_probe_settle_params_valid()) when
                               @p settle                                  */
};

/** @brief What a listen and its idle leave of the time before their
 *         frame (dw1000_probe_twr_params::listen) at least, in
 *         microseconds: the host's time to take the receiver down and
 *         write the frame and its control words after the window. */
#define DW1000_PROBE_TWR_LISTEN_MARGIN_US 100U

/** @brief The default pause before REPORT,
 *         dw1000_probe_twr_params::report_delay_us, in microseconds. */
#define DW1000_PROBE_TWR_REPORT_DELAY_US 2000U

/** @brief What a twr resp host takes from the rx_ok that took a POLL to
 *         the start of its RESPONSE, the send included: a bound, not a measurement. A Raspberry Pi answers
 *         a POLL in 0.92 ms, the nRF52 boards in 1.49 ms (frame_send()
 *         in exchange.c); two milliseconds covers both. A reply time is
 *         at least one frame's airtime plus this, and at most the frame
 *         timeout less both (dw1000_probe_twr_reply_range()). */
#define DW1000_PROBE_TWR_REPLY_SETUP_US 2000U

/** @brief The defaults: one counted exchange, double-sided, five warm-up
 *         exchanges, and the timings the bench runs with. The addresses
 *         are 0: the caller sets them. */
#define DW1000_PROBE_TWR_PARAMS_DEFAULT                                 \
    { .count = 1, .ss = false, .warmup = 5,                             \
      .own_addr = 0, .peer_addr = 0,                                    \
      .frame_timeout_us      = 20000U,                                  \
      .gap_us                = 20000U,                                  \
      .first_poll_timeout_us = 60000000U,                               \
      .poll_timeout_us       = 10000000U,                               \
      .report_delay_us       = DW1000_PROBE_TWR_REPORT_DELAY_US,        \
      .report_delay_cir_us   = 4000U,                                   \
      .cir                   = false,                                   \
      .len                   = 0,                                       \
      .reply                 = DW1000_PROBE_REPLY_IMMEDIATE,            \
      .reply_us              = 0,                                       \
      .listen_frame          = DW1000_PROBE_TWR_FRAME_NONE,             \
      .listen                = { 0, 0 },                                \
      .settle                = false,                                   \
      .settle_params         = DW1000_PROBE_SETTLE_PARAMS_DEFAULT }

/**
 * @brief Whether @p params describe a run that can be made.
 *
 * Refused: a count below 1; a negative warm-up (the run's total is
 * warm-up plus count, and a negative warm-up would overflow the
 * saturation of that sum); any timing of 0; a frame timeout above 65535
 * (the chip's 16-bit field); a gap the responder's wait for the next
 * POLL cannot cover with DW1000_PROBE_TWR_POLLS_LOST_MAX POLLs lost in
 * a row, N, that is a @p gap_us for which (N + 1) * (gap_us + attempt)
 * reaches @p poll_timeout_us (the attempt bounded as two transmit
 * completions of the probe's settle window, POLL and FINAL, two frame
 * timeouts, RESPONSE and REPORT, and the pause before REPORT that the
 * run uses; each POLL lost costs the responder one gap and one attempt
 * more); CIR mode in a build without the
 * driver's accumulator read; and a @p len other than 0 outside
 * DW1000_PROBE_LEN_MIN to DW1000_PROBE_LEN_MAX (REPORT, 62 octets, is
 * padded only by a length above it); a
 * @p reply out of range; a @p listen_frame out of range, RESPONSE or
 * FINAL, a listen of 0 with a frame or a listen or idle without one, and
 * a listen and idle together above @p report_delay_us (REPORT) or
 * @p gap_us (POLL) less DW1000_PROBE_TWR_LISTEN_MARGIN_US;
 * a @p settle with settle values that cannot settle
 * (dw1000_probe_settle_params_valid());
 * and a @p reply_us other than 0 for `immediate`,
 * or, for `lead` and `wait`, below DW1000_PROBE_TWR_REPLY_SETUP_US or
 * above @p frame_timeout_us less it (the bounds with no airtime, which
 * dw1000_probe_twr_reply_range() adds once the radio is known). The
 * addresses are not compared: only the initiator has a peer, and
 * dw1000_probe_twr_init_run() refuses equal ones.
 */
bool dw1000_probe_twr_params_valid(
    const struct dw1000_probe_twr_params *params);

/**
 * The POLLs in a row a responder can lose (rejected by the chip, or
 * not heard) and still hear the next one before its wait for it,
 * @p poll_timeout_us, runs out: the bound dw1000_probe_twr_params_valid()
 * puts on @p gap_us.
 */
#define DW1000_PROBE_TWR_POLLS_LOST_MAX 3u

/**
 * @brief The longest @p gap_us dw1000_probe_twr_params_valid() takes
 *        with @p params's other fields: (@p poll_timeout_us - 1 us)
 *        / (DW1000_PROBE_TWR_POLLS_LOST_MAX + 1), rounded down, less
 *        the longest an attempt can take; 0 when no gap fits.
 *        The pause before REPORT counts, so `ss` with `cir` gives less.
 */
uint32_t dw1000_probe_twr_gap_max_us(
    const struct dw1000_probe_twr_params *params);

/**
 * @brief The reply times dw1000_probe_twr_params_valid() takes for
 *        `lead` and `wait`, the bounds with no airtime:
 *
 *     floor   = DW1000_PROBE_TWR_REPLY_SETUP_US
 *     ceiling = frame_timeout_us - DW1000_PROBE_TWR_REPLY_SETUP_US
 *
 * dw1000_probe_twr_reply_range() narrows both by the frame's airtime
 * once the radio is known.
 *
 * @param[out] floor_us    may be NULL
 * @param[out] ceiling_us  may be NULL; 0 when the frame timeout is
 *                         no more than the setup
 */
void dw1000_probe_twr_reply_limits(
    const struct dw1000_probe_twr_params *params,
    uint32_t *floor_us, uint32_t *ceiling_us);

/**
 * @brief The reply times twr resp can honour on this radio, and whether
 *        @p params's is one.
 *
 *     floor   = airtime + DW1000_PROBE_TWR_REPLY_SETUP_US
 *     ceiling = frame_timeout_us - airtime - DW1000_PROBE_TWR_REPLY_SETUP_US
 *
 * airtime is one whole frame's (dw1000_tx_get_frame_airtime(), rounded
 * up to the microsecond) at this end's length: @p len, or a bare
 * header and its CRC. The floor is what passes between POLL's RX
 * timestamp and RESPONSE's: POLL's tail after its RMARKER, the host's
 * setup, and RESPONSE's preamble before its own, which together are one
 * frame's airtime when both ends pad alike. The ceiling keeps RESPONSE,
 * the host's overshoot of a `wait` included, inside the frame timeout
 * the initiator waits for it with: it learns the reply time only from
 * REPORT, too late to wait longer, so the bound is the responder's own
 * @p frame_timeout_us, the two ends' being the same unless told
 * otherwise. Valid once the radio is configured.
 *
 * @param[out] floor_us    may be NULL
 * @param[out] ceiling_us  may be NULL; below @p floor_us when no reply
 *                         time fits
 * @return true for `immediate`, or a @p reply_us within the two
 */
bool dw1000_probe_twr_reply_range(dw1000_t *dw,
                                  const struct dw1000_probe_twr_params *params,
                                  uint32_t *floor_us, uint32_t *ceiling_us);

/*===========================================================================*/
/* Roles                                                                     */
/*===========================================================================*/

/*
 * THE EXCHANGE, and which end records it. Four frames (single-sided,
 * `ss`, is three: it skips FINAL):
 *
 *     POLL      initiator -> responder    t_sp / t_rp
 *     RESPONSE  responder -> initiator    t_sr / t_rr
 *     FINAL     initiator -> responder    t_sf / t_rf
 *     REPORT    responder -> initiator    t_rp, t_sr, t_rf, the
 *                                         responder's die and powers
 *
 * The INITIATOR records: it holds its own three instants and receives the
 * responder's three in REPORT, so the `TWR` line per attempt and the
 * closing `STATS` line are its. The responder answers, and emits the
 * `READY` line before listening, one `TWRR` line per POLL it heard (what
 * it heard and sent of that exchange, joined to the initiator's record
 * by `xseq`) and a `STATS` line of its own at the end. The lines of a
 * run go to @p emit_line, never to dw1000_emit()
 * directly: dw1000_emit() is never called inside an exchange (see
 * <dw1000/probe/osal.h>), between its frames, where a write that
 * blocked would land in the measurement. In CIR mode
 * (dw1000_probe_twr_params::cir) each end also writes one `CIR` line per
 * frame of the exchange it received, and those do go to dw1000_emit()
 * directly, between exchanges, each being some 5.4 KB. Where that
 * buffering lives, and how big it is, is a host memory-budget decision
 * this library does not make, which is why @p emit_line is a callback
 * rather than a library-owned buffer. Both roles also emit their `SETUP`
 * and `PARAMS` lines (dw1000_probe_setup_emit()) directly, first, before
 * anything is in flight, and hand @p emit_line their `END` line last
 * (<dw1000/probe/run.h>).
 */

/**
 * @brief Responder role: answer up to @p count exchanges.
 *
 * Emits `SETUP`, `PARAMS` and `READY` directly, READY carrying the reply
 * mode (dw1000_probe_ready_reply_format()), then answers each POLL with a
 * RESPONSE, timed as @p reply says, and, once FINAL is in (or at once,
 * single-sided), a REPORT after a fixed pause; and hands @p emit_line
 * one `TWRR` line per counted POLL
 * it heard, once that exchange is over, then its closing `STATS` line,
 * `of=` being the POLLs it answered and `ok=` the REPORTs that left:
 * the responder records no status, so its `ok=` is not a count of
 * `status=ok` records; then its `END` line.
 *
 * IT DOES RETURN. The wait for a POLL is bounded, long until the first
 * POLL arrives (tens of seconds, a harness's head start) and short after
 * it, and a wait that ends with nothing ends the run: before any POLL it
 * means nobody came, after one that the initiator has finished. So
 * @p count is a ceiling, and the run can end before it. It is a
 * ceiling on every POLL answered, the initiator's settle phase and
 * warm-up included, which a responder cannot tell from the rest: a
 * count below the initiator's count plus its warm-up leaves the
 * initiator's last exchanges unanswered, and under the initiator's
 * `--settle` the settle phase's length is not known in advance (at the
 * default rule, at most 15 minutes of exchanges, one every gap and
 * attempt).
 *
 * A POLL whose flags octet says its exchange is uncounted (the
 * initiator's settle phase and warm-up) is served as any other, and
 * written as no line, `TWRR` or `CIR`: thousands of them would crowd
 * the counted ones out of a host's buffer, and the counted ones are
 * those the two ends' accounts are joined on. END's `uncounted=`
 * counts them, and `uncounted_answered=` those of them whose REPORT
 * left.
 *
 * Every POLL heard has one outcome, counted on END: `answered=`,
 * `report_failed=`, `reply_late=`, `response_failed=` (the RESPONSE did
 * not leave) or `no_final=` (it left and no FINAL came). The five add
 * up to `polled=`.
 *
 * @param dw         the driver instance
 * @param params     valid (dw1000_probe_twr_params_valid()); @p count is
 *                   the most POLLs to answer, warm-up included, @p ss
 *                   must agree with the initiator, @p warmup
 *                   is not used, and the responder answers whoever
 *                   polls it, whatever @p peer_addr holds. Invalid, or
 *                   a reply time outside dw1000_probe_twr_reply_range():
 *                   dw1000_probe_twr_resp_result::failed, nothing
 *                   emitted
 * @param node_name  the origin `node=` every emitted line carries
 * @param emit_line  called with each `TWRR` line and the closing `STATS`
 *                   line (never NULL)
 */
struct dw1000_probe_twr_resp_result
dw1000_probe_twr_resp_run(dw1000_t *dw,
                          const struct dw1000_probe_twr_params *params,
                          const char *node_name,
                          void (*emit_line)(const char *line));

/**
 * @brief Initiator role: run @p warmup uncounted exchanges, then
 * @p count counted ones, and record each counted one.
 *
 * Emits `SETUP` and `PARAMS` directly, then hands @p emit_line one `TWR`
 * line per counted attempt, the closing `STATS` line, `of=` being the
 * counted attempts and `ok=` those whose record has status `ok`, and
 * its `END` line. Warm-up attempts are run and not recorded.
 *
 * With @p settle, a settle phase comes first, before the warm-up:
 * exchanges like every other, uncounted and not recorded, run until
 * both dies have settled under @p settle_params or the rule has given
 * up (struct dw1000_probe_settle_pair). This die's series is its own
 * reading of each attempt, a millisecond after its receiver stopped;
 * the responder's is the one each REPORT brings, read after the
 * exchange before. Each closed window of
 * either is a `SETTLE` line, `die=init` or `die=resp`, its `elapsed=`
 * from the phase's start; at the default rule at most 32 a die. The
 * warm-up and the counted exchanges follow whatever the verdict, and
 * `END` carries it, `settle_init=` and `settle_resp=`, with
 * `settle_exchanges=` the phase's length. `END`'s `uncounted=` counts
 * the exchanges not counted, the phase's and the warm-up's, and
 * `uncounted_ok=` and `uncounted_no_response=` those of them whose
 * record had status `ok` and `no-response`: no line records them
 * otherwise. The `STATS` line's frame
 * account starts after the phase, so that it covers the warm-up and
 * the counted exchanges, as a run without the phase does. The phase's
 * exchanges are numbered on the wire before the warm-up's.
 *
 * Every uncounted exchange's POLL, the phase's and the warm-up's, says
 * so (a flags octet after its header, bit 0), so that the responder
 * writes no line for it; this end writes no `CIR` line for it either.
 *
 * @param dw         the driver instance
 * @param params     valid (dw1000_probe_twr_params_valid()); @p warmup
 *                   exchanges run first and never counted, to get the
 *                   link (and the chip) into steady state;
 *                   @p own_addr must differ from @p peer_addr. Invalid
 *                   or equal addresses:
 *                   dw1000_probe_twr_init_result::failed, nothing sent or
 *                   emitted
 * @param node_name  the origin `node=` every emitted line carries
 * @param emit_line  called once per finished line (never NULL)
 */
struct dw1000_probe_twr_init_result
dw1000_probe_twr_init_run(dw1000_t *dw,
                          const struct dw1000_probe_twr_params *params,
                          const char *node_name,
                          void (*emit_line)(const char *line));

/** @} */

#endif
