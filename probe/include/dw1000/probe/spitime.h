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
 * call each, timed on the host (the port's cycle clock,
 * DW1000_CYCLE_CLOCK, or without one dw1000_now()) or on the chip's own
 * SYS_TIME (dw1000_probe_spitime_clock). The first operation, `empty`,
 * times nothing: the clock's own cost, whose median every other sample
 * is net of, floored at 0.
 * What the chip needs between two samples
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
 *         are held in a static buffer of this many, 8 bytes each. A
 *         build may raise it (the Unix probe: 100000). */
#if !defined(DW1000_PROBE_SPITIME_COUNT_MAX)
#define DW1000_PROBE_SPITIME_COUNT_MAX 1000u
#endif

/** @brief 1 when a build keeps the diagnostic run's metrics
 *         (dw1000_probe_spitime_params::counters): three more static
 *         buffers of DW1000_PROBE_SPITIME_COUNT_MAX samples, 8 bytes
 *         each. The Unix probe and the suite set it; 0 by default, so
 *         that a board's build keeps its RAM, and @p counters is then
 *         ignored. */
#if !defined(DW1000_PROBE_SPITIME_EXTRAS)
#define DW1000_PROBE_SPITIME_EXTRAS 0
#endif

/** @brief The octets of the frame the frame operations read and send
 *         (rxframe, txframe, dxstamp), the CRC included for rxframe. */
#define DW1000_PROBE_SPITIME_FRAME_LEN 36u

/** @brief How long a run waits for a frame before its operations, in us:
 *         the shells' default for @p frame_wait_us. */
#define DW1000_PROBE_SPITIME_FRAME_WAIT_US 2000000u

/** @brief How long a pass operation waits for its event, a frame or a
 *         completion, in us, unless @p event_wait_us says otherwise: a
 *         sender at a 10 ms gap sends 100 frames meanwhile. */
#define DW1000_PROBE_SPITIME_EVENT_WAIT_US 1000000u

/**
 * @brief Which clock a run times with.
 *
 * HOST is the port's cycle clock, or dw1000_now(). CHIP is SYS_TIME
 * read before and after the call, the 40-bit difference at 63.8976 GHz,
 * its step the register's (the low 9 bits read 0: 512 ticks, about
 * 8 ns). With either, each sample but `empty`'s is net of the `empty`
 * line's median, floored at 0.
 */
enum dw1000_probe_spitime_clock {
    DW1000_PROBE_SPITIME_CLOCK_HOST = 0, /**< the host's: `clock=host`   */
    DW1000_PROBE_SPITIME_CLOCK_CHIP,     /**< SYS_TIME: `clock=chip`     */
};

/**
 * @brief What a run does, and what the banner says.
 */
struct dw1000_probe_spitime_params {
    uint32_t    count;      /**< samples per operation, 1 to
                                 DW1000_PROBE_SPITIME_COUNT_MAX            */
    enum dw1000_probe_spitime_clock clock; /**< the clock, host by default */
    uint32_t    frame_wait_us; /**< how long the receiver waits for one
                                 frame, two double buffered, before the
                                 operations, any sender's:
                                 the reads of power and rxframe take their
                                 whole path only after one; 0 waits none */
    uint32_t    event_wait_us; /**< how long a pass operation waits for
                                 its event, a frame or a completion; 0
                                 for DW1000_PROBE_SPITIME_EVENT_WAIT_US */
    const char *opt;        /**< the build's optimisation, one word
                                 (`-O2`); NULL prints `-`                  */
    const char *sched;      /**< the scheduling, one word: `rt` for a
                                 real-time policy, `other`; NULL prints `-` */
    const char *governor;   /**< the CPU frequency governor, one word;
                                 NULL prints `-`                           */
    const char *app;        /**< the application's build identity, one
                                 word (`probe-unix`); NULL prints `-`      */
    const char *firmware;   /**< the firmware's commit, one word, when the
                                 application has one; NULL prints `-`      */
    bool        counters;   /**< a diagnostic run, never the headline one:
                                 per call, the host's instructions and
                                 cycles (dw1000_counters_open()), read
                                 just outside the clock reads, and with
                                 DW1000_WITH_PROFILING_SPI the time inside
                                 SPI transfers, its span opened and closed
                                 just inside them. The counters' reads
                                 are system calls on Linux and perturb
                                 the caches. Needs
                                 DW1000_PROBE_SPITIME_EXTRAS               */
};

/** @brief What one run produced. */
struct dw1000_probe_spitime_result {
    bool     failed;        /**< @p count out of range, or a @p clock that
                                 is neither: refused before the
                                 SETUP line, nothing emitted               */
    bool     framed;        /**< a frame was received before the
                                 operations, two double buffered
                                 (`frame=1`)                                */
    uint32_t ops;           /**< operations timed, one SPIOP line or more
                                 each (one per path)                       */
    uint32_t kept;          /**< samples kept, all operations              */
    uint32_t mismatched;    /**< samples whose counted octets differ from
                                 the source model (DW1000_WITH_SPI_COUNT):
                                 kept, and the run is in error              */
    uint32_t gave_up;       /**< pass operations given up after three
                                 waits in a row with no event (no sender):
                                 their remaining samples refused           */
    uint32_t dropped;       /**< samples dropped: the call refused (a send
                                 busy or too late), or a ninth path        */
};

/**
 * @brief Time every operation @p p->count times.
 *
 * Emits `SETUP`, then a `SPITIME` banner (`count=`, `clock=`,
 * `clock_hz=`, `-` for the chip's, `clock_kind=`, `frame=`, @p p->opt,
 * @p p->sched, @p p->governor, `counters=`, the driver's version,
 * @p p->app and @p p->firmware), then per operation, in a fixed order
 * (the event pass's last, on the host clock only, but for the two
 * end-of-frame latencies, which take the chip's whatever the run's
 * clock), one `SPIOP`
 * line per path its samples took, the most taken first (`path=0`). A
 * refused sample is not retried: `count=` on a line is its path's
 * samples, `refused=` the operation's refusals.
 */
struct dw1000_probe_spitime_result
dw1000_probe_spitime_run(dw1000_t *dw,
                         const struct dw1000_probe_spitime_params *p,
                         const char *node_name,
                         void (*emit_line)(const char *line));

/** @} */

#endif
