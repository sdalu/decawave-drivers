/*
 * Copyright (c) 2018-2024
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The lead and latency lines: the send code's values as text.
 *
 * Part of DW1000_SOURCES_SEND in dw1000.cmake, beside dw1000_send.c,
 * which formats nothing itself. Declared in <dw1000/dw1000_send.h>.
 */

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"

#if DW1000_WITH_EXTENDED_SEND
#include <stdio.h>

// Ticks to microseconds, truncated: the conversion of the lead lines.
// Exact in integers: below 2^32 ticks, times a million, stays inside
// 64 bits.
static unsigned long
_dw1000_tx_lead_ticks_to_usec(uint32_t ticks)
{
    return (unsigned long)(((uint64_t)ticks * 1000000) / DW1000_TIME_CLOCK_HZ);
}

int
dw1000_tx_lead_format_terms(char *buf, size_t len,
			    const dw1000_tx_lead_t *lead)
{
    if (lead->source != DW1000_TX_LEAD_MEASURED) {
	if (len > 0)
	    buf[0] = '\0';
	return 0;
    }
    return snprintf(buf, len,
	"Delayed send lead: airtime %lu us, host p50/p99/max %lu/%lu/%lu us,"
	" allowance %lu us, lead %lu us (N=%lu)",
	_dw1000_tx_lead_ticks_to_usec(lead->airtime),
	_dw1000_tx_lead_ticks_to_usec(lead->host_p50),
	_dw1000_tx_lead_ticks_to_usec(lead->host_p99),
	_dw1000_tx_lead_ticks_to_usec(lead->host_max),
	_dw1000_tx_lead_ticks_to_usec(lead->allowance),
	_dw1000_tx_lead_ticks_to_usec(lead->lead),
	(unsigned long)lead->trials);
}

int
dw1000_tx_lead_format_summary(char *buf, size_t len,
			      const dw1000_tx_lead_t *lead)
{
    const char *source = (lead->source == DW1000_TX_LEAD_MEASURED)
	? "measured" : "fixed";

    if (lead->retry == 0)
	return snprintf(buf, len,
	    "Delayed send lead: %s, initial %lu us (%lu ticks), retry off",
	    source, _dw1000_tx_lead_ticks_to_usec(lead->lead),
	    (unsigned long)lead->lead);
    return snprintf(buf, len,
	"Delayed send lead: %s, initial %lu us (%lu ticks), retry %lu us"
	" (%lu ticks)", source,
	_dw1000_tx_lead_ticks_to_usec(lead->lead), (unsigned long)lead->lead,
	_dw1000_tx_lead_ticks_to_usec(lead->retry),
	(unsigned long)lead->retry);
}

#if DW1000_WITH_PROFILING
// Ticks to microseconds, rounded up. Exact in integers: a tick count
// below 2^44 times a million stays inside 64 bits.
static unsigned long
_dw1000_ticks_to_usec_ceil(uint64_t ticks)
{
    return (unsigned long)((ticks * 1000000 + DW1000_TIME_CLOCK_HZ - 1)
			   / DW1000_TIME_CLOCK_HZ);
}

// The bucket holding the sample of the given rank (1 based), as its
// upper edge, never above the exact max; the max itself when the rank
// lies in the overflow
static unsigned long
_dw1000_tx_latency_rank_usec(const dw1000_tx_latency_t *lat, uint32_t rank)
{
    uint32_t seen = 0;
    for (size_t b = 0 ; b < DW1000_TX_LATENCY_BUCKETS ; b++) {
	seen += lat->bucket[b];
	if (seen >= rank) {
	    uint64_t edge = (uint64_t)(b + 1) << DW1000_TX_LATENCY_SHIFT;
	    if (edge > lat->max)
		edge = lat->max;
	    return _dw1000_ticks_to_usec_ceil(edge);
	}
    }
    return _dw1000_ticks_to_usec_ceil(lat->max);
}

// The figures of the latency line shared by both formats: the range
// the buckets cover, rounded to the nearest microsecond, and p50, p95,
// p99 and max. Without a sample the percentiles are left alone and
// false comes back.
static bool
_dw1000_tx_latency_figures(const dw1000_tx_latency_t *lat,
			   unsigned long *range, unsigned long pct[4])
{
    const uint64_t ticks =
	(uint64_t)DW1000_TX_LATENCY_BUCKETS << DW1000_TX_LATENCY_SHIFT;

    *range = (unsigned long)((ticks * 1000000 + DW1000_TIME_CLOCK_HZ / 2)
			     / DW1000_TIME_CLOCK_HZ);
    if (lat->samples == 0)
	return false;

    // The rank of percentile p is ceil(p * N / 100)
    const uint64_t n = lat->samples;
    pct[0] = _dw1000_tx_latency_rank_usec(lat, (uint32_t)((n * 50 + 99) / 100));
    pct[1] = _dw1000_tx_latency_rank_usec(lat, (uint32_t)((n * 95 + 99) / 100));
    pct[2] = _dw1000_tx_latency_rank_usec(lat, (uint32_t)((n * 99 + 99) / 100));
    pct[3] = _dw1000_ticks_to_usec_ceil(lat->max);
    return true;
}

int
dw1000_tx_latency_format(char *buf, size_t len,
			 const dw1000_tx_latency_t *lat,
			 const dw1000_tx_late_counters_t *late)
{
    unsigned long range, pct[4];

    if (!_dw1000_tx_latency_figures(lat, &range, pct))
	return snprintf(buf, len,
	    "Delayed send latency: host p50/p95/p99/max -/-/-/- us"
	    " (N=0, over %lu us: %lu), sends %lu, late first %lu,"
	    " late retry %lu",
	    range, (unsigned long)lat->overflow,
	    (unsigned long)late->sends, (unsigned long)late->late_first,
	    (unsigned long)late->late_retry);

    return snprintf(buf, len,
	"Delayed send latency: host p50/p95/p99/max %lu/%lu/%lu/%lu us"
	" (N=%lu, over %lu us: %lu), sends %lu, late first %lu,"
	" late retry %lu",
	pct[0], pct[1], pct[2], pct[3],
	(unsigned long)lat->samples, range, (unsigned long)lat->overflow,
	(unsigned long)late->sends, (unsigned long)late->late_first,
	(unsigned long)late->late_retry);
}

#if DW1000_WITH_PROFILING_TXSTRT
int
dw1000_tx_latency_to_txstrt_format(char *buf, size_t len,
				   const dw1000_tx_latency_t *lat)
{
    unsigned long range, pct[4];

    if (!_dw1000_tx_latency_figures(lat, &range, pct))
	return snprintf(buf, len,
	    "Delayed send latency: to TXSTRT p50/p95/p99/max -/-/-/- us"
	    " (N=0, over %lu us: %lu)",
	    range, (unsigned long)lat->overflow);

    return snprintf(buf, len,
	"Delayed send latency: to TXSTRT p50/p95/p99/max %lu/%lu/%lu/%lu us"
	" (N=%lu, over %lu us: %lu)",
	pct[0], pct[1], pct[2], pct[3],
	(unsigned long)lat->samples, range, (unsigned long)lat->overflow);
}
#endif
#endif

#endif
