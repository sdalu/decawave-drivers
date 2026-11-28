/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A trial is a send exactly as a host makes one, through the public
 * API. Two things here are the driver's own: dw->tx_trials, set while
 * the trials run, which dw1000_tx_extended_vsendv() honours by leaving
 * them out of the late counters and the latency sample, since they are
 * not sends; and dw->config->tx_antenna_delay, which the timestamp a
 * trial embeds holds and which is taken back to recover its dating read.
 */

#include <stdbool.h>

#include "dw1000/osal.h"
#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"
#include "dw1000/dw1000_lead.h"

#if DW1000_WITH_EXTENDED_SEND

/* Nearest rank: the smallest sample with at least q percent of the n
 * samples at or below it. n is at least 1. */
static inline size_t
_dw1000_tx_lead_rank(size_t n, unsigned q)
{
    const size_t rank = (n * q + 99) / 100;
    return (rank == 0) ? 0 : (rank - 1);
}

void
dw1000_tx_lead_stats(uint32_t *samples, size_t n, dw1000_tx_lead_t *lead)
{
    lead->trials = n;
    if (n == 0) {
	lead->host_min = lead->host_p50 = 0;
	lead->host_p99 = lead->host_max = 0;
	return;
    }

    // Insertion sort: a few hundred samples, once, and no library call
    // a freestanding port might lack
    for (size_t i = 1 ; i < n ; i++) {
	const uint32_t v = samples[i];
	size_t         j = i;
	for ( ; (j > 0) && (samples[j - 1] > v) ; j--)
	    samples[j] = samples[j - 1];
	samples[j] = v;
    }

    lead->host_min = samples[0];
    lead->host_p50 = samples[_dw1000_tx_lead_rank(n, 50)];
    lead->host_p99 = samples[_dw1000_tx_lead_rank(n, 99)];
    lead->host_max = samples[n - 1];
}

int
dw1000_tx_measure_lead(dw1000_t *dw, uint32_t *samples, size_t trials,
		       int tx_mode, dw1000_tx_lead_t *lead)
{
    // No trial measures nothing: the lead would be the airtime and the
    // allowance alone, reported as measured, and every send made with
    // it refused as too late
    if ((trials == 0) || (samples == NULL))
	return DW1000_TX_ERR_LEAD;

    const uint64_t mask    = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const uint32_t guard   =
	(uint32_t)DW1000_USEC_TO_CLOCK(DW1000_TX_LEAD_TRIAL_GUARD_US);
    const uint32_t airtime = dw1000_tx_get_preamble_airtime(dw);
    // Never late: the preamble is due a whole guard after the dating
    // read, which leaves the trial that long to be stopped
    const uint32_t delay   = airtime + guard;
    // Only the timestamp encoding is the caller's: a response expected,
    // or a CRC left out, would change what the trial is. The lead is
    // the trial's own, and its retry is disabled: a trial the chip
    // finds too late is a measurement to run again, not a send to save.
    const int      mode    = DW1000_TX_DELAYED_START                    |
			     DW1000_TX_DELAYED_EMBED_TIMESTAMP          |
			     DW1000_TX_DELAYED_DELAY                    |
			     DW1000_TX_DELAYED_RETRY_DELAY              |
			     (tx_mode &
			      (DW1000_TX_DELAYED_EMBED_TIMESTAMP_ENDIAN_MASK |
			       DW1000_TX_DELAYED_EMBED_TIMESTAMP_SIZE_MASK));
    const size_t   size    =
	((mode & DW1000_TX_DELAYED_EMBED_TIMESTAMP_SIZE_MASK)
	 == DW1000_TX_DELAYED_EMBED_TIMESTAMP_64BIT) ? 8 : 5;
    const bool     little  =
	((mode & DW1000_TX_DELAYED_EMBED_TIMESTAMP_ENDIAN_MASK)
	 == DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN);
    // The trials are not sends: the send path neither counts them nor
    // samples their latency
    dw->tx_trials = 1;
    int rc = 0;

    for (size_t i = 0 ; i < trials ; i++) {
	uint8_t frame[8] = { 0 };  // room for a 64-bit timestamp

	// A send as a host makes one, an unusable encoding refused by it
	rc = dw1000_tx_extended_send(dw, frame, sizeof(frame), mode,
				     (size_t)0, delay, (uint32_t)0);
	const uint64_t t1 = dw1000_get_system_time(dw);

	// A refusal started nothing, and what the transmitter may be
	// doing then is not the trial's to stop: a send of the host's own
	// still pending is what DW1000_TX_ERR_BUSY reports
	if (rc < 0)
	    break;

	// And stopped long before its preamble is due. The read after the
	// TRXOFF bounds when the TRXOFF happened.
	dw1000_txrx_off(dw);
	const uint64_t t2 = dw1000_get_system_time(dw);

	// The send left its timestamp in the frame: DX_TIME plus the
	// antenna delay, DX_TIME being the dating read plus the delay,
	// rounded up to what the chip honours (less than 512 ticks, 8 ns).
	// Taking both back gives the dating read, that rounding late.
	uint64_t stamp = 0;
	for (size_t k = 0 ; k < size ; k++)
	    stamp |= (uint64_t)frame[little ? k : (size - 1 - k)] << (8 * k);
	const uint64_t t0 =
	    (stamp - dw->config->tx_antenna_delay - delay) & mask;

	// t0 plus the guard is exactly when the preamble was due: stopped
	// before that, the transmitter never started and nothing went on
	// the air. Past it the host was held up too long, as it is when
	// the chip refuses the trial's time, and the answer is the same.
	if (((t2 - t0) & mask) >= guard) {
	    rc = DW1000_TX_ERR_TOO_LATE;
	    break;
	}

	// Below the guard, so it fits
	samples[i] = (uint32_t)((t1 - t0) & mask);
    }

    dw->tx_trials = 0;
    if (rc < 0)
	return rc;

    dw1000_tx_lead_stats(samples, trials, lead);

    // Truncated to ticks, as dw1000_tx_lead_fixed() converts
    const uint64_t allowance =
	((uint64_t)DW1000_TX_LEAD_ALLOWANCE_US * DW1000_TIME_CLOCK_HZ) / 1000000;
    // Fits 32 bits: every sample is below the trial guard, a few
    // milliseconds, and the airtime and the allowance are of that order
    // too, where 2^32 ticks are 67 ms
    const uint64_t sum = (uint64_t)airtime + lead->host_p99 + allowance;

    lead->source    = DW1000_TX_LEAD_MEASURED;
    lead->airtime   = airtime;
    lead->allowance = (uint32_t)allowance;
    lead->lead      = (uint32_t)sum;
    lead->retry     = dw1000_tx_retry_lead(lead->lead);
    // Held to what a fixed lead is held to, as dw1000_tx_lead_fixed()
    // does: a lead above the airtime, a retry not below it
    return dw1000_tx_lead_check(dw, lead);
}

#endif
