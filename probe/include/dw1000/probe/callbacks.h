/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_CALLBACKS_H
#define DW1000_PROBE_CALLBACKS_H

/**
 * @file    callbacks.h
 * @brief   The probe's four radio event callbacks.
 *
 * The application registers exactly these four in dw1000_config_t.cb,
 * each in the slot of its name, and nothing else of the probe's:
 *
 * @code
 *     .cb.tx_done    = dw1000_probe_cb_tx_done,
 *     .cb.rx_ok      = dw1000_probe_cb_rx_ok,
 *     .cb.rx_timeout = dw1000_probe_cb_rx_timeout,
 *     .cb.rx_error   = dw1000_probe_cb_rx_error,
 * @endcode
 *
 * They feed the capture every role reads (the frames the exchange
 * roles parse, the counts the tx and rx roles report) and re-arm the
 * receiver as the running role needs. They run inside
 * dw1000_process_events(), which only the running role calls, on its
 * own thread (<dw1000/probe/exchange.h>): they need no lock, and they
 * must not be called from anywhere else.
 *
 * Each captures before it re-arms, never the other way round: single
 * buffered (dw1000_config_t.dblbuff off), a restart is free to disturb
 * the very registers the capture reads.
 *
 * What they re-arm:
 *  - tx_done: under the dsend role's DW1000_PROBE_IO_REARM
 *    (<dw1000/probe/solo.h>), when the completion came without a frame
 *    (RXFCG clear); one that came with a frame is re-armed by rx_ok.
 *  - rx_ok: under the same, and single buffered only; double buffered
 *    the driver has the receiver up again already. Every other role
 *    re-arms after a frame itself, single buffered, where it needs to.
 *    In CIR mode (dw1000_probe_twr_params::cir) it reads the
 *    accumulator of each frame the exchange accepts, which reads as
 *    zeros while the receiver is on: a receiver the driver had up
 *    again is turned off for the read and put back up after it, so
 *    that it stands as it would have without the read.
 *  - rx_timeout and rx_error: always.
 *
 * What they count: every frame delivered (with its data, RMARKER time,
 * power estimates, clock offset estimates and receive diagnostics, read
 * off the chip inside rx_ok, where they are still this frame's), every
 * transmit completion, every frame the chip rejected (bad CRC, bad PHR,
 * SFD timeout), and apart from those every receiver overrun (RXOVRR:
 * both buffers held, good frames lost) and every receive timeout. The
 * rejections are what let a
 * listener tell "corrupt frames arriving" from "nothing arriving"; an
 * overrun is not one of them. Each role reports what its own run
 * counted in its result.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/record.h>

/**
 * @brief dw1000_config_t.cb.tx_done: count the completion, then re-arm
 *        under io=rearm when it came without a frame.
 */
void dw1000_probe_cb_tx_done(dw1000_t *dw, uint32_t status);

/**
 * @brief dw1000_config_t.cb.rx_ok: capture the frame, read its CIR in
 *        CIR mode, then re-arm under io=rearm when single buffered.
 *
 * @param length  the driver's frame length, CRC included (already read
 *                by dw1000_process_events(); no separate
 *                dw1000_rx_get_frame_length() call needed)
 */
void dw1000_probe_cb_rx_ok(dw1000_t *dw, uint32_t status, size_t length,
                           bool ranging);

/**
 * @brief dw1000_config_t.cb.rx_timeout: count the timeout, then re-arm.
 */
void dw1000_probe_cb_rx_timeout(dw1000_t *dw, uint32_t status);

/**
 * @brief dw1000_config_t.cb.rx_error: count a receiver overrun (RXOVRR
 *        in @p status) or else a rejection, then re-arm.
 */
void dw1000_probe_cb_rx_error(dw1000_t *dw, uint32_t status);

/**
 * @brief Why the chip rejected a reception, from the status word the
 *        rx_error callback is handed: the first of its error bits in
 *        the order a frame meets them (dw1000_probe_reject_t), and
 *        DW1000_PROBE_REJECT_CUT for a word with none, the only other
 *        word the driver hands rx_error. Not for an overrun (RXOVRR),
 *        which the callback counts apart.
 */
dw1000_probe_reject_t dw1000_probe_reject_reason(uint32_t status);

/** @} */

#endif
