/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_SPITIME_H
#define DW1000_PROBE_SPITIME_H

/**
 * @file    spitime.h
 * @brief   The spitime role: the host time of each low-level driver
 *          operation, on the node it runs on.
 *
 * One node, no partner. Per operation, @p count samples of one driver
 * call each, timed on the port's cycle clock (DW1000_CYCLE_CLOCK) or,
 * without one, on dw1000_now(). What the chip needs between two samples
 * (a send's completion, a TRXOFF) is done outside the time. Per
 * operation one `SPIOP` line: the octets the call puts on the SPI bus,
 * header included, and the count, median, 99th percentile, minimum and
 * maximum in nanoseconds. The operations and their octets are in
 * probe/DESIGN.md, "The spitime role".
 *
 * Chip mechanism, under the contract of <dw1000/probe/solo.h>: driven
 * through <dw1000/dw1000.h> and <dw1000/probe/osal.h>, fed by the
 * probe's radio callbacks, every line but `SETUP` handed to the
 * caller's @p emit_line.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stdint.h>

#include <dw1000/dw1000.h>

/** @brief The most samples per operation: the samples of one operation
 *         are held in a static buffer of this many. */
#define DW1000_PROBE_SPITIME_COUNT_MAX 1000u

/** @brief The octets of the frame the frame operations read and send
 *         (rxframe, txframe, dxstamp), the CRC included for rxframe. */
#define DW1000_PROBE_SPITIME_FRAME_LEN 36u

/**
 * @brief What a run does, and what the banner says.
 */
struct dw1000_probe_spitime_params {
    uint32_t    count;      /**< samples per operation, 1 to
                                 DW1000_PROBE_SPITIME_COUNT_MAX            */
    const char *app;        /**< the application's build identity, one
                                 word (`probe-unix`); NULL prints `-`      */
    const char *firmware;   /**< the firmware's commit, one word, when the
                                 application has one; NULL prints `-`      */
};

/** @brief What one run produced. */
struct dw1000_probe_spitime_result {
    bool     failed;        /**< @p count out of range: refused before the
                                 SETUP line, nothing emitted               */
    uint32_t ops;           /**< operations timed, one SPIOP line each     */
    uint32_t kept;          /**< samples kept, all operations              */
    uint32_t dropped;       /**< samples dropped: the call refused (a send
                                 busy or too late), or a path whose octets
                                 differ from the operation's first sample  */
};

/**
 * @brief Time every operation @p p->count times.
 *
 * Emits `SETUP`, then a `SPITIME` banner (`count=`, `clock_hz=`, the
 * driver's version, @p p->app and @p p->firmware), then one `SPIOP` line
 * per operation, in a fixed order. A dropped sample is not retried:
 * `count=` on its line is the samples kept.
 */
struct dw1000_probe_spitime_result
dw1000_probe_spitime_run(dw1000_t *dw,
                         const struct dw1000_probe_spitime_params *p,
                         const char *node_name,
                         void (*emit_line)(const char *line));

/** @} */

#endif
