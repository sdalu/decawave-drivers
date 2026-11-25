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
 * read that dates a send to its TXSTRT, and an allowance of the host's
 * choosing. This measures the second on the host it runs on and
 * reports the first beside it.
 *
 * It is a client of the driver and nothing more: every trial is a
 * @p dw1000_tx_extended_send() like any other, stopped by
 * @p dw1000_txrx_off() before its preamble is due, and timed with
 * @p dw1000_get_system_time() and the timestamp the send embeds in the
 * caller's frame. The send path knows nothing of it and no send needs
 * it, which is why it is a source list of its own,
 * @p DW1000_SOURCES_LEAD, left out of @p DW1000_SOURCES the way
 * <dw1000/dw1000_state.h> is: a host that wants it names it.
 */

#ifndef __DW1000_LEAD_H__
#define __DW1000_LEAD_H__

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
 * @brief The terms of a delayed-send lead, as measured
 *
 * @details All in @p DW1000_TIME_CLOCK_HZ ticks. The host fields are
 *          the distribution of the time from the system-time read that
 *          dates a send to the first read after the send returns, over
 *          @p trials trials; percentiles are nearest-rank. With
 *          @p trials at 0 they are 0 and mean nothing.
 */
typedef struct {
    uint32_t airtime;   /**< preamble and SFD,
			     @p dw1000_tx_get_preamble_airtime()  */
    uint32_t host_min;  /**< shortest host term                   */
    uint32_t host_p50;  /**< median host term                     */
    uint32_t host_p99;  /**< 99th percentile of the host term     */
    uint32_t host_max;  /**< longest host term                    */
    size_t   trials;    /**< samples behind the four above        */
} dw1000_tx_lead_t;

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
 *          before its preamble is due: no trial transmits. One sample
 *          of the host term is the time from the read that dated the
 *          send, recovered from the timestamp the send embedded, to a
 *          system-time read made as soon as the send returns.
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
 * @note  The lead to use is then @p airtime plus @p host_p99 plus an
 *        allowance of the host's choosing (see
 *        @p dw1000_tx_set_default_delay()).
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
 *               TXSTRT, the trial may have started transmitting).
 *               @p lead is then unspecified.
 */
int dw1000_tx_measure_lead(dw1000_t *dw, uint32_t *samples, size_t trials,
			   int tx_mode, dw1000_tx_lead_t *lead);

#endif

#ifdef __cplusplus
}
#endif

#endif
