/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_RXCLEAR_H
#define DW1000_PROBE_RXCLEAR_H

/**
 * @file    rxclear.h
 * @brief   The rxclear role: what a status clear does to a frame that
 *          completed after its receiver enable, both buffers held.
 *
 * One node, double buffered with RXAUTR clear, and a sender on the air
 * (any node's tx role): a measurement of the chip, not a verdict. Seven
 * parts, each DW1000_PROBE_RXCLEAR_TRIALS trials of one to three
 * frames, one `RXCLEAR part=` line each:
 *
 * | Part            | A trial                                              |
 * |-----------------|------------------------------------------------------|
 * | `full`          | B lands, the receiver enabled again without reading B, C lands (both buffers held, the chip idle); the event pass's clear of every good-frame bit, the host pointer toggled onto C |
 * | `narrow`        | the same, the clear leaving out the four bits that swing with the buffer (RXDFR, RXFCG, LDEDONE, RXFCE) |
 * | `release`       | B's buffer toggled off with its swinging bits set, C's cleared in full with the receiver off, the host back on B's; IRQS and the pin read, RXFCG alone unmasked |
 * | `release_rxoff` | the same, B's buffer cleared in full, receiver off, before the first toggle |
 * | `clear_up`      | `release`, then a full clear in that state and IRQS and the pin read again |
 * | `decode`        | SYS_STATUS polled until RXDFR, SYS_TIME read at once, against the frame's end on the air |
 * | `off`           | the off dw1000_txrx_off() writes, with both buffers held, then an enable and a frame D waited for: an overrun says both are still held |
 *
 * Driven on the registers, the driver's state untouched, through its
 * internal accessors (_dw1000_reg_read32(), _dw1000_reg_write32(), ...),
 * and the IRQ pin through the port's _dw1000_ioline_get(). The chip is
 * left as dw1000_txrx_off() leaves it, SYS_MASK put back from the
 * driver's copy.
 *
 * Chip mechanism, under the contract of <dw1000/probe/solo.h>: every
 * line but `SETUP` and `PARAMS` handed to the caller's @p emit_line. The
 * lines and their keys are in probe/README.md, "The rxclear role".
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stdint.h>

#include <dw1000/dw1000.h>

/** @brief The trials of each part. */
#define DW1000_PROBE_RXCLEAR_TRIALS 10u

/** @brief The wait for each frame, in microseconds: with no frame by
 *         then the trial, or with none at all in the first trial the
 *         run, ends. */
#define DW1000_PROBE_RXCLEAR_WAIT_US 50000u

/** @brief The parts a run that measures writes, one line each. */
#define DW1000_PROBE_RXCLEAR_PARTS 7u

/** @brief Why a run measured nothing. */
enum dw1000_probe_rxclear_skip {
    DW1000_PROBE_RXCLEAR_SKIP_NONE = 0,  /**< it measured               */
    DW1000_PROBE_RXCLEAR_SKIP_SINGLE,    /**< single buffered           */
    DW1000_PROBE_RXCLEAR_SKIP_RXAUTO,    /**< RXAUTR set                */
    DW1000_PROBE_RXCLEAR_SKIP_NO_FRAMES, /**< no frame in the first
                                              trial's wait: no sender   */
};

/** @brief What one run found. */
struct dw1000_probe_rxclear_result {
    enum dw1000_probe_rxclear_skip skip; /**< why nothing was measured */
    uint32_t parts;     /**< `part=` lines written: 0, or
                             DW1000_PROBE_RXCLEAR_PARTS                 */
    uint32_t landed;    /**< trials in which the part's frames landed,
                             every part                                 */
};

/**
 * @brief Run the seven parts.
 *
 * Emits `SETUP` and `PARAMS`, then one `RXCLEAR part=` line per part;
 * or, when it cannot measure, one `RXCLEAR` line with `reason=` and
 * `result=skip`; then `END`. Blocks for the trials: at most
 * DW1000_PROBE_RXCLEAR_PARTS times DW1000_PROBE_RXCLEAR_TRIALS trials of
 * up to three DW1000_PROBE_RXCLEAR_WAIT_US waits.
 *
 * @param dw         the driver, initialised and configured
 * @param node_name  the `node=` of every line
 * @param emit_line  where the lines go
 */
struct dw1000_probe_rxclear_result
dw1000_probe_rxclear_run(dw1000_t *dw, const char *node_name,
                         void (*emit_line)(const char *line));

/** @brief The `reason=` word of @p skip: `-`, `single`, `rxauto`,
 *         `no-frames`. */
const char *dw1000_probe_rxclear_skip_name(enum dw1000_probe_rxclear_skip skip);

/** @} */

#endif
