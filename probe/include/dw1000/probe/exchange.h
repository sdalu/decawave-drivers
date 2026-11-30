/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __DW1000_PROBE_EXCHANGE_H__
#define __DW1000_PROBE_EXCHANGE_H__

/**
 * @file    exchange.h
 * @brief   The two-node ranging exchange: twr_init / twr_resp.
 *
 * Chip mechanism, not host or bench: the wire frame, the four-frame
 * state machine and the two roles live here, driven through
 * <dw1000/dw1000.h> and the host primitives in <dw1000/probe/osal.h>.
 * Nothing here prints to an operator: dw1000_emit() is called
 * only for lines that are safe to emit (SETUP and READY, before anything
 * is in flight), everything else goes to the caller's @p emit_line, and
 * nothing here knows a shell, a console or an argv. An
 * application reports what these return however it reports anything
 * else.
 *
 * A role owns the chip while it runs, here and in <dw1000/probe/solo.h>:
 * it waits on the interrupt latch (dw1000_wait()) and runs
 * dw1000_process_events() itself, the interrupts masked around it, so
 * the application's radio callbacks run on the thread that called the
 * role, inside it. Nothing else touches the chip meanwhile, and nothing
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

/*===========================================================================*/
/* Results                                                                   */
/*===========================================================================*/

/**
 * @brief What one twr_init run produced.
 *
 * The roles print nothing to an operator; these counts are what an
 * application reports, in whatever form it reports anything.
 */
struct dw1000_probe_twr_init_result {
    uint32_t attempted;     /**< counted exchanges only; warm-up excluded */
    uint32_t resolved;      /**< of @p attempted, how many reached
                                 DW1000_PROBE_STATUS_OK               */
    bool     failed;        /**< the arguments were refused (a negative
                                 warm-up): nothing was sent or emitted */
};

/**
 * @brief What one twr_resp run produced.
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
};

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
 * directly: dw1000_emit() may be called only between runs (see
 * <dw1000/probe/osal.h>), never between the frames of an exchange, where
 * a write that blocked would land in the measurement. Where that
 * buffering lives, and how big it is, is a host memory-budget decision
 * this library does not make, which is why @p emit_line is a callback
 * rather than a library-owned buffer. Both roles also emit their `SETUP`
 * line (dw1000_probe_radio_emit()) directly, first, before anything is in
 * flight.
 */

/**
 * @brief Responder role: answer up to @p count exchanges.
 *
 * Emits `SETUP` and `READY` directly, then answers each POLL with a
 * RESPONSE and, once FINAL is in (or at once, single-sided), a REPORT
 * after a fixed pause; and hands @p emit_line one `TWRR` line per POLL
 * it heard, once that exchange is over, then its closing `STATS` line,
 * `of=` being the POLLs it answered and `completed=` the REPORTs that
 * left.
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
 * @param count      the most POLLs to answer, warm-up included
 * @param ss         true for the single-sided exchange; the
 *                   initiator must agree
 * @param own_addr   this node's address
 * @param peer_addr  unused: RESPONSE answers whoever sent the POLL; kept
 *                   for signature symmetry with dw1000_probe_twr_init_run()
 * @param node_name  the origin `node=` every emitted line carries
 * @param emit_line  called with each `TWRR` line and the closing `STATS`
 *                   line (never NULL)
 */
struct dw1000_probe_twr_resp_result
dw1000_probe_twr_resp_run(dw1000_t *dw, long count, bool ss,
                          uint16_t own_addr, uint16_t peer_addr,
                          const char *node_name,
                          void (*emit_line)(const char *line));

/**
 * @brief Initiator role: run @p warmup uncounted exchanges, then
 * @p count counted ones, and record each counted one.
 *
 * Emits `SETUP` directly, then hands @p emit_line one `TWR` line per
 * counted attempt and the closing `STATS` line, `of=` being the counted
 * attempts and `completed=` those that resolved. Warm-up attempts are
 * run and not recorded.
 *
 * @param warmup     exchanges run first and never counted, to get the
 *                   link (and the chip) into steady state; not negative
 *                   (refused: dw1000_probe_twr_init_result::failed, nothing
 *                   sent or emitted)
 * @param node_name  the origin `node=` every emitted line carries
 * @param emit_line  called once per finished line (never NULL)
 */
struct dw1000_probe_twr_init_result
dw1000_probe_twr_init_run(dw1000_t *dw, long count, bool ss, long warmup,
                          uint16_t own_addr, uint16_t peer_addr,
                          const char *node_name,
                          void (*emit_line)(const char *line));

/*===========================================================================*/
/* Capture: filled by the application's radio event callbacks              */
/*===========================================================================*/

/**
 * @brief Capture one received frame for the exchange roles.
 *
 * Called by the APPLICATION's rx_ok callback (the one registered as
 * dw1000_config_t.cb.rx_ok), before the receiver is re-armed, inside
 * dw1000_process_events(), which only the running role calls, on its
 * own thread: the capture needs no lock. Reads the frame data, its
 * RMARKER time and its power estimate off the chip; a restart is free
 * to disturb all three (this driver runs without cfg->dblbuff, so
 * nothing latches them the way double buffered mode would), which is
 * why this must run before dw1000_rx_start().
 *
 * The application's callback owns everything else about handling an
 * rx_ok (counting it for its own purposes, re-arming the receiver
 * outside the exchange roles); this call is only the part the exchange
 * roles need. Single buffered, those roles re-arm the receiver
 * themselves after a frame they drop, so the callback need not.
 *
 * @param dw      the driver instance the frame arrived on
 * @param length  the callback's own length parameter (already read by
 *                dw1000_process_events(); no separate
 *                dw1000_rx_get_frame_length() call needed)
 */
void dw1000_probe_rx_capture(dw1000_t *dw, size_t length);

/**
 * @brief Note one transmit completion, for the exchange roles' settle
 * wait on their own transmits, and for the tx role's completion count
 * (<dw1000/probe/solo.h>).
 *
 * Called by the application's tx_done callback (dw1000_config_t.cb.
 * tx_done), on the role's thread as dw1000_probe_rx_capture() above
 * is.
 */
void dw1000_probe_tx_capture(void);

/**
 * @brief Note one frame the chip rejected (bad CRC, bad PHR, SFD
 * timeout), for the rx role's account (<dw1000/probe/solo.h>).
 *
 * Called by the application's rx_error callback (dw1000_config_t.cb.
 * rx_error), on the role's thread as the two above are, and
 * before it re-arms the receiver. It is what lets a listener tell
 * "corrupt frames arriving" from "nothing arriving". The callback
 * calls it once per rejection and not for a receiver overrun (both
 * buffers held, good frames lost), which the application counts
 * apart.
 */
void dw1000_probe_rx_error_capture(void);

/** @} */

#endif
