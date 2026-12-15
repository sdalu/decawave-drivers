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
#include <dw1000/probe/record.h>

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
    uint32_t attempted;     /**< counted exchanges only; warm-up excluded */
    uint32_t ok;            /**< of @p attempted, how many records
                                 have DW1000_PROBE_STATUS_OK: the
                                 STATS line's `ok=`                   */
    bool     failed;        /**< the parameters were refused (invalid):
                                 nothing was sent or emitted          */
};

/**
 * @brief What one twr resp run produced.
 */
struct dw1000_probe_twr_resp_result {
    uint32_t polled;        /**< POLLs answered with a RESPONSE attempt,
                                 the initiator's warm-up included        */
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
    bool     failed;        /**< the parameters were refused (invalid):
                                 nothing was sent or emitted          */
};

/*===========================================================================*/
/* Parameters                                                                */
/*===========================================================================*/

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
                               attempt can take must stay below it:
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
                               cover), some 0.2 s with the defaults, so
                               two seconds is an order of margin; the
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
                               responder: POLL and FINAL; the warm-up's
                               included), read in rx_ok and written as a
                               `CIR` line between exchanges, straight to
                               dw1000_emit(). About 1.7 ms of SPI a read
                               on a Pi at 20 MHz, inside the exchange, so
                               the reply delays grow and a CIR run is not
                               comparable with a run without; the SETUP
                               line's `cir=` tells them apart. @p gap_us
                               must cover the write, at both ends. Needs
                               the driver's accumulator read
                               (DW1000_WITH_ACCUMULATOR): without it the
                               parameters are refused                     */
    uint8_t  payload;     /**< the PSDU length, in octets, CRC included,
                               a frame this end sends is padded to when
                               it is shorter: 0 sends each at its own
                               length, otherwise
                               DW1000_PROBE_TWR_PAYLOAD_MIN to
                               DW1000_PROBE_TWR_PAYLOAD_MAX. A frame
                               already that long goes out unchanged (a
                               REPORT, 60 octets, is not cut by a smaller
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
    uint32_t w4r_us;      /**< twr init, four-frame: how long after the end
                               of FINAL the receiver comes up for REPORT,
                               in microseconds; 0 leaves ACK_RESP_T alone
                               (the receiver comes up at once). Written
                               to W4R_TIM (ACK_TIM kept) before FINAL and
                               put back to 0 once the exchange is over, so
                               POLL's WAIT4RESP is not delayed; the
                               conversion is dw1000_probe_twr_w4r_units().
                               At most DW1000_PROBE_TWR_W4R_MAX_US, the
                               20-bit field. Ignored single-sided, which
                               sends no FINAL; ignored by twr resp        */
    uint32_t pre_rx_us;   /**< twr resp: the receiver is enabled this many
                               microseconds before REPORT's TXSTRT and
                               taken down just before the send, so that
                               the chip has been listening, not idle,
                               when REPORT goes out (the history the
                               double-buffered path has). The wait for
                               REPORT's time (@p report_delay_us) is the
                               same; the receiver comes up at its end
                               less this. 0 writes nothing new. At most
                               @p report_delay_us less
                               DW1000_PROBE_TWR_PRE_RX_MARGIN_US. A frame
                               the receiver takes in the window is not
                               expected: it is dropped and counted in
                               the STATS line's `drop_unwatched`.
                               Ignored by twr init                        */
    uint32_t pre_rx_gap_us; /**< twr resp, with @p pre_rx_us: the receiver
                               is taken down this many microseconds
                               before REPORT's TXSTRT, and the radio
                               idles for them, so that REPORT goes out
                               after an idle of this length, not
                               straight after the listen. The receiver
                               comes up @p pre_rx_us before that, that
                               is @p pre_rx_us plus this before
                               TXSTRT. 0 writes nothing new: the window
                               then ends in the send's own idle. 0
                               when @p pre_rx_us is; @p pre_rx_us plus
                               this at most @p report_delay_us less
                               DW1000_PROBE_TWR_PRE_RX_MARGIN_US.
                               Ignored by twr init                        */
};

/** @brief What @p pre_rx_us leaves of @p report_delay_us at least, in
 *         microseconds: the host's time to take the receiver down and
 *         write REPORT's frame and control words after the window. */
#define DW1000_PROBE_TWR_PRE_RX_MARGIN_US 100U

/** @brief The longest @p w4r_us: the most microseconds whose W4R_TIM
 *         (dw1000_probe_twr_w4r_units()) still fits the field's 20 bits
 *         (1048575 units). */
#define DW1000_PROBE_TWR_W4R_MAX_US 1075462U

/**
 * @brief W4R_TIM for @p us microseconds: one unit is 128 system clock
 *        cycles of 124.8 MHz, 1.0256 us (UM 7.2.28), so
 *        units = us * 124.8 / 128 = us * 39 / 40, rounded to the nearest,
 *        halves up. Exact for any @p us up to
 *        DW1000_PROBE_TWR_W4R_MAX_US; above it the result no longer fits
 *        the 20-bit field.
 */
uint32_t dw1000_probe_twr_w4r_units(uint32_t us);

/** @brief What a twr resp host takes from the rx_ok that took a POLL to
 *         the start of its RESPONSE, the die read and the send
 *         included: a bound, not a measurement. A Raspberry Pi answers
 *         a POLL in 0.92 ms, the nRF52 boards in 1.49 ms (frame_send()
 *         in exchange.c); two milliseconds covers both. A reply time is
 *         at least one frame's airtime plus this, and at most the frame
 *         timeout less both (dw1000_probe_twr_reply_range()). */
#define DW1000_PROBE_TWR_REPLY_SETUP_US 2000U

/** @brief The shortest padded PSDU: the shortest frame either exchange
 *         sends (POLL, RESPONSE and FINAL: a 12-octet header and the
 *         2-octet CRC). A smaller setting would pad nothing. REPORT, 60
 *         octets, is padded only by a setting above it. */
#define DW1000_PROBE_TWR_PAYLOAD_MIN 14
/** @brief The longest padded PSDU: a standard frame's 127 octets, the
 *         most a chip without the proprietary long-frame mode takes. */
#define DW1000_PROBE_TWR_PAYLOAD_MAX 127

/** @brief The defaults: one counted exchange, double-sided, five warm-up
 *         exchanges, and the timings the bench runs with. The addresses
 *         are 0: the caller sets them. */
#define DW1000_PROBE_TWR_PARAMS_DEFAULT                                 \
    { .count = 1, .ss = false, .warmup = 5,                             \
      .own_addr = 0, .peer_addr = 0,                                    \
      .frame_timeout_us      = 20000U,                                  \
      .gap_us                = 20000U,                                  \
      .first_poll_timeout_us = 60000000U,                               \
      .poll_timeout_us       = 2000000U,                                \
      .report_delay_us       = 2000U,                                   \
      .report_delay_cir_us   = 4000U,                                   \
      .cir                   = false,                                   \
      .payload               = 0,                                       \
      .reply                 = DW1000_PROBE_REPLY_IMMEDIATE,            \
      .reply_us              = 0,                                       \
      .w4r_us                = 0,                                       \
      .pre_rx_us             = 0,                                       \
      .pre_rx_gap_us         = 0 }

/**
 * @brief Whether @p params describe a run that can be made.
 *
 * Refused: a count below 1; a negative warm-up (the run's total is
 * warm-up plus count, and a negative warm-up would overflow the
 * saturation of that sum); any timing of 0; a frame timeout above 65535
 * (the chip's 16-bit field); a gap the responder's wait for the next
 * POLL cannot cover, that is a @p gap_us that, added to the longest an
 * attempt can take, reaches @p poll_timeout_us (the attempt bounded as
 * two transmit completions of the probe's settle window, POLL and
 * FINAL, two frame timeouts, RESPONSE and REPORT, and the pause before
 * REPORT that the run uses); CIR mode in a build without the
 * driver's accumulator read; and a @p payload other than 0 outside
 * DW1000_PROBE_TWR_PAYLOAD_MIN to DW1000_PROBE_TWR_PAYLOAD_MAX; a
 * @p reply out of range; a @p w4r_us above DW1000_PROBE_TWR_W4R_MAX_US;
 * a @p pre_rx_us above @p report_delay_us less
 * DW1000_PROBE_TWR_PRE_RX_MARGIN_US, and a @p pre_rx_gap_us other than 0
 * without a @p pre_rx_us, or one that takes the two over that bound;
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
 * @brief The reply times twr resp can honour on this radio, and whether
 *        @p params's is one.
 *
 *     floor   = airtime + DW1000_PROBE_TWR_REPLY_SETUP_US
 *     ceiling = frame_timeout_us - airtime - DW1000_PROBE_TWR_REPLY_SETUP_US
 *
 * airtime is one whole frame's (dw1000_tx_get_frame_airtime(), rounded
 * up to the microsecond) at this end's length: @p payload, or a bare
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
 * line (dw1000_probe_radio_emit()) directly, first, before anything is in
 * flight.
 */

/**
 * @brief Responder role: answer up to @p count exchanges.
 *
 * Emits `SETUP` and `READY` directly, READY carrying the reply mode
 * (dw1000_probe_ready_reply_format()), then answers each POLL with a
 * RESPONSE, timed as @p reply says, and, once FINAL is in (or at once,
 * single-sided), a REPORT after a fixed pause; and hands @p emit_line
 * one `TWRR` line per POLL
 * it heard, once that exchange is over, then its closing `STATS` line,
 * `of=` being the POLLs it answered and `ok=` the REPORTs that left:
 * the responder records no status, so its `ok=` is not a count of
 * `status=ok` records.
 *
 * IT DOES RETURN. The wait for a POLL is bounded, long until the first
 * POLL arrives (tens of seconds, a harness's head start) and short after
 * it, and a wait that ends with nothing ends the run: before any POLL it
 * means nobody came, after one that the initiator has finished. So
 * @p count is a ceiling, and the run can end before it. It is a
 * ceiling on every POLL answered, the initiator's warm-up included,
 * which a responder cannot tell from the rest: a count below the
 * initiator's count plus its warm-up leaves the initiator's last
 * exchanges unanswered.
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
 * Emits `SETUP` directly, then hands @p emit_line one `TWR` line per
 * counted attempt and the closing `STATS` line, `of=` being the counted
 * attempts and `ok=` those whose record has status `ok`. Warm-up
 * attempts are run and not recorded.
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
