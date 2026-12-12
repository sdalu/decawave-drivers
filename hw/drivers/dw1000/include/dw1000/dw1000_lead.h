/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Measure the lead a delayed embedded-timestamp send needs
 *
 * A lead has three terms (see @p dw1000_tx_set_default_delay()): the
 * preamble and SFD airtime, the host's own latency from the system-time
 * read that dates a send to its TXSTRT, and an allowance for what no
 * measurement sees. This measures the second on the host it runs on and
 * adds up the three into a @p dw1000_tx_lead_t (<dw1000/dw1000_send.h>),
 * which the send component checks, sets and reports without it.
 *
 * Every trial is a @p dw1000_tx_extended_send() like any other, stopped
 * by @p dw1000_txrx_off() before its preamble is due, and timed with
 * @p dw1000_get_system_time() and the timestamp the send embeds in the
 * caller's frame, less the antenna delay the driver configured
 * (@p dw->config->tx_antenna_delay). It sets @p dw->tx_trials while the
 * trials run, the one thing the send path knows of it: a send made then
 * is left out of the late counters and the latency sample. No send needs
 * it, which is why it is a source list of its own,
 * @p DW1000_SOURCES_LEAD, left out of @p DW1000_SOURCES the way
 * <dw1000/dw1000_state.h> is: a host that wants it names it.
 */

#ifndef DW1000_LEAD_H
#define DW1000_LEAD_H

#include <stddef.h>
#include <stdint.h>

#include "dw1000/osal.h"
#include "dw1000.h"
#include "dw1000_send.h"

#ifdef __cplusplus
extern "C" {
#endif

#if DW1000_WITH_EXTENDED_SEND

/**
 * @brief Trials @p dw1000_tx_measure_lead() is meant to run
 * @note  Enough for a 99th percentile to be a sample rather than the
 *        maximum, few enough to take a fraction of a second.
 */
#define DW1000_TX_LEAD_TRIALS_DEFAULT				100

/**
 * @brief Lead of a measurement trial beyond the airtime, microseconds
 * @note  A trial programs this much more than the preamble and SFD
 *        airtime, so it is never late, and it is stopped well inside
 *        it, so nothing is transmitted.
 */
#define DW1000_TX_LEAD_TRIAL_GUARD_US				5000

/**
 * @brief The allowance of a measured lead, microseconds
 * @note  Covers the transmitter's power-up after TXSTRT and a preemption
 *        the trials did not meet. A host that needs another defines it
 *        before including this file, and builds the driver with the same
 *        value.
 */
#if !defined(DW1000_TX_LEAD_ALLOWANCE_US)
#define DW1000_TX_LEAD_ALLOWANCE_US				50
#endif

/**
 * @brief Summarise host-term samples
 *
 * @details Fills the host fields and @p trials of @p lead from
 *          @p samples, leaving @p airtime alone. The work behind
 *          @p dw1000_tx_measure_lead(), public so that it can be checked
 *          on samples chosen for it.
 *
 * @note  @p samples is sorted in place, ascending, by insertion: meant
 *        for the few hundred samples of a measurement.
 *
 * @param samples  host-term samples, ticks
 * @param n        how many; with 0 the host fields are set to 0
 * @param lead     where the summary goes
 */
void dw1000_tx_lead_stats(uint32_t *samples, size_t n,
			  dw1000_tx_lead_t *lead);

/**
 * @brief Measure the lead a delayed embedded-timestamp send needs here
 *
 * @details Runs @p trials delayed embedded-timestamp sends of an 8 byte
 *          frame through @p dw1000_tx_extended_send(), each programmed
 *          @p DW1000_TX_LEAD_TRIAL_GUARD_US beyond the preamble airtime,
 *          so it is never late, and stopped by @p dw1000_txrx_off() long
 *          before its preamble is due, unless the host is held up past
 *          the guard after TXSTRT (see the return values). One sample
 *          of the host term is the time from the read that dated the
 *          send, recovered from the timestamp the send embedded, to a
 *          system-time read made as soon as the send returns. The lead
 *          is then the airtime, plus the host term's 99th percentile,
 *          plus @p DW1000_TX_LEAD_ALLOWANCE_US; its retry follows
 *          @p dw1000_tx_retry_lead(). Not the median, at which half the
 *          sends would be late, nor the maximum, one interrupt that
 *          will not recur at every send.
 *
 * @note  That second read comes after the send's own too-late check,
 *        one small register read past TXSTRT, so a sample is longer
 *        than the host term by that much: on the safe side.
 * @note  Call it once the radio is configured (the airtime depends on
 *        the preamble), before the host processes interrupts or
 *        listens: each trial ends in @p dw1000_txrx_off(), dropping any
 *        pending event and leaving the receiver off.
 * @note  The trials are not sends: the counters of
 *        @p dw1000_tx_get_late_counters() are left as they were found.
 * @note  @p dw1000_tx_lead_set_default() then makes it the default of
 *        every delayed send.
 *
 * @param dw       driver context
 * @param samples  room for @p trials samples; holds them on return,
 *                 sorted ascending
 * @param trials   how many trials to run, usually
 *                 @p DW1000_TX_LEAD_TRIALS_DEFAULT
 * @param tx_mode  the timestamp encoding the host sends with
 *                 (@p DW1000_TX_DELAYED_EMBED_TIMESTAMP_* size and
 *                 endianness); every other flag is ignored
 * @param lead     where the measurement goes
 *
 * @retval  0    measured
 * @retval <0    one of @ref TxError, as @p dw1000_tx_extended_send()
 *               reports it: @p DW1000_TX_ERR_MODE for an unusable
 *               encoding, @p DW1000_TX_ERR_BUSY for a transmitter not
 *               free, @p DW1000_TX_ERR_TOO_LATE for a host held up past
 *               the guard during a trial (run it again; held up after
 *               TXSTRT, the trial may have started transmitting);
 *               @p DW1000_TX_ERR_SPI for a transfer the port reports
 *               failed during the trials (DW1000_SPI_ERROR), or a
 *               trial's SYS_TIME reading that cannot be one: any of its
 *               nine low-order bits set, all ones among them (UM §7.2.8:
 *               they are always zero), or the read after the send not
 *               between the dating read and the read after the TRXOFF
 *               (zeros, a failed read per the OSAL);
 *               @p DW1000_TX_ERR_LEAD for no trial asked for, no room
 *               for the samples, or a sum that would not fit a lead,
 *               the first two before anything reaches the chip.
 *               @p lead is then unspecified.
 */
int dw1000_tx_measure_lead(dw1000_t *dw, uint32_t *samples, size_t trials,
			   int tx_mode, dw1000_tx_lead_t *lead);

#endif

#ifdef __cplusplus
}
#endif

#endif
