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

/* The allowance is narrowed to 32 bits of ticks, which hold 67 ms: a
 * larger one would wrap into a short lead. */
#if ((DW1000_TX_LEAD_ALLOWANCE_US) * DW1000_TIME_CLOCK_HZ) / 1000000 > \
    0xFFFFFFFFull
#error "DW1000_TX_LEAD_ALLOWANCE_US does not fit 32 bits of ticks"
#endif

/* Nearest rank: the smallest sample with at least q percent of the n
 * samples at or below it. n is at least 1. By hundreds and the rest, as
 * n * q wraps a 32-bit size_t from 43 million samples. */
static inline size_t
_dw1000_tx_lead_rank(size_t n, unsigned q)
{
    const size_t rank = (n / 100) * q + ((n % 100) * q + 99) / 100;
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
#if DW1000_HOST_CLOCK
    // Half the 40-bit period, in host microseconds: a trial the host
    // clock times below it is timed right by the chip's clock too
    const dw1000_time_t half_us =
	(((uint64_t)1 << (DW1000_TIME_CLOCK_BITS - 1)) * 1000000u)
	/ DW1000_TIME_CLOCK_HZ;
#endif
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
    DW1000_SPI_ERROR_CLEAR(dw->config->spi);

    for (size_t i = 0 ; i < trials ; i++) {
	uint8_t frame[8] = { 0 };  // room for a 64-bit timestamp
#if DW1000_HOST_CLOCK
	const dw1000_time_t h0 = dw1000_now();
#endif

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
#if DW1000_HOST_CLOCK
	const dw1000_time_t h2 = dw1000_now();
#endif

	// The send left its timestamp in the frame: DX_TIME plus the
	// antenna delay, DX_TIME being the dating read plus the delay,
	// rounded up to what the chip honours (less than 512 ticks, 8 ns).
	// Taking both back gives the dating read, that rounding late.
	uint64_t stamp = 0;
	for (size_t k = 0 ; k < size ; k++)
	    stamp |= (uint64_t)frame[little ? k : (size - 1 - k)] << (8 * k);
	const uint64_t t0 =
	    (stamp - dw->config->tx_antenna_delay - delay) & mask;

	// UM §7.2.8: SYS_TIME counts in units of 512, "the nine low-order
	// bits of this register are thus always zero": a read with any of
	// them set, all ones from a bus returning all ones among them,
	// cannot be a counter value. And t1 was read between the dating
	// read and t2, modulo the wrap: one that is not (zeros, a failed
	// read per the OSAL) is no reading either. Tested before the late
	// test, which an all-ones t2 would otherwise fail. A t2 read as
	// zeros beside a sound t1 is not caught here, 0 being a counter
	// value: it fails the late test, run again.
	if ((t1 & 0x1FF) || (t2 & 0x1FF) ||
	    (((t1 - t0) & mask) > ((t2 - t0) & mask))) {
	    rc = DW1000_TX_ERR_SPI;
	    break;
	}

	// t0 plus the guard is exactly when the preamble was due: stopped
	// before that, the transmitter never started and nothing went on
	// the air. Past it the host was held up too long, as it is when
	// the chip refuses the trial's time, and the answer is the same.
	// The chip's clock wraps: a host held up a whole period of it,
	// about 17 s, would find t2 back inside the guard. The host clock,
	// read before the dating read and after t2, does not wrap, and
	// says when that may be. Without one nothing does: a host held up
	// that long is taken for one stopped in time.
	bool late = (((t2 - t0) & mask) >= guard);
#if DW1000_HOST_CLOCK
	late = late || ((h2 - h0) >= half_us);
#endif
	if (late) {
	    rc = DW1000_TX_ERR_TOO_LATE;
	    break;
	}

	// Below the guard, so it fits
	samples[i] = (uint32_t)((t1 - t0) & mask);
    }

    dw->tx_trials = 0;
    // A transfer the port reports failed (DW1000_SPI_ERROR) during the
    // trials: whatever they measured or refused rests on it
    if (DW1000_SPI_ERROR(dw->config->spi))
	return DW1000_TX_ERR_SPI;
    if (rc < 0)
	return rc;

    dw1000_tx_lead_stats(samples, trials, lead);

    // Truncated to ticks, as dw1000_tx_lead_fixed() converts
    const uint64_t allowance =
	((uint64_t)DW1000_TX_LEAD_ALLOWANCE_US * DW1000_TIME_CLOCK_HZ) / 1000000;
    // Every sample is below the trial guard, a few milliseconds, and the
    // airtime is of that order too, but an allowance near the 67 ms that
    // 2^32 ticks hold would wrap the sum into a short lead
    const uint64_t sum = (uint64_t)airtime + lead->host_p99 + allowance;
    if (sum > UINT32_MAX)
	return DW1000_TX_ERR_LEAD;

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
