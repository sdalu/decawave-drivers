/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_CHECK_H
#define DW1000_PROBE_CHECK_H

/**
 * @file    check.h
 * @brief   The check role: can this node be measured? Its wiring and
 *          bus checked, one line per check, then a verdict; nothing
 *          sent unless asked.
 *
 * One node, no partner, no frame on the air but `spi_tx`'s, and those
 * only with @p air. Ten checks, in this order:
 *
 * | Check      | What it proves                                         |
 * |------------|--------------------------------------------------------|
 * | `reset`    | the reset line reaches the chip (dw1000_hardreset_check()) |
 * | `spi_read` | DEV_ID reads 0xDECA0130, @p reads times, at the high speed |
 * | `spi_write`| EUI and DX_TIME take patterns and give them back       |
 * | `spi_long` | USR_SFD, 41 octets, the same                           |
 * | `speeds`   | the three above at the low speed, then at the high one |
 * | `spi_rx`   | DEV_ID reads 0xDECA0130, @p reads times, the receiver on |
 * | `spi_tx`   | the same between sends, DW1000_PROBE_CHECK_TX_READS a frame; skipped without @p air |
 * | `irq`      | the IRQ line follows SYS_MASK (_dw1000_ioline_get()) |
 * | `clock`    | SYS_TIME runs at its nominal rate against the host's   |
 * | `tempvbat` | the die temperature and the supply in the probe's bounds |
 *
 * The verdict is `ok` when no check failed, `fail` otherwise. A check
 * skipped (no reset line, no IRQ line the port reads, CPLOCK clear,
 * `spi_tx` without @p air) does not fail it.
 *
 * `reset` re-initialises the chip, as a host's bring-up does:
 * dw1000_init(), dw1000_hardreset_check(), dw1000_initialise(),
 * dw1000_configure() with the radio the driver held. What the host had
 * written beyond those two calls (an EUI, a PAN id) is gone after it.
 * Every register the other checks write is restored, SYS_MASK from the
 * driver's copy. `spi_rx` leaves the receive timeout as it found it: a
 * timeout, like a rejection or a frame, is taken by the probe's
 * callbacks and the receiver put back up. The receiver is left off.
 *
 * The register checks, the speed switch and the line read use the
 * driver's internal accessors (_dw1000_reg_read(), _dw1000_reg_write(),
 * _dw1000_spi_low_speed(), _dw1000_spi_high_speed(),
 * _dw1000_ioline_get()): the driver has no public call for them.
 *
 * Chip mechanism, under the contract of <dw1000/probe/solo.h>: driven
 * through <dw1000/dw1000.h> and <dw1000/probe/osal.h>, every line but
 * `SETUP` and `PARAMS` handed to the caller's @p emit_line. The lines
 * and their keys are in probe/README.md, "The check role".
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stdint.h>

#include <dw1000/dw1000.h>

/** @brief DEV_ID reads of `spi_read` unless the host says otherwise; the
 *         `speeds` check makes a tenth of them at each speed. */
#define DW1000_PROBE_CHECK_READS_DEFAULT 10000u

/** @brief The most DEV_ID reads a run accepts. */
#define DW1000_PROBE_CHECK_READS_MAX 10000000u

/** @brief `clock` fails beyond this many ppm off the nominal rate. */
#define DW1000_PROBE_CHECK_CLOCK_PPM_MAX 1000

/** @brief `tempvbat`'s bounds: the probe's sanity bounds, wide of any
 *         working node, not the datasheet's limits. */
#define DW1000_PROBE_CHECK_TEMP_MIN_CDEG (-4000)
#define DW1000_PROBE_CHECK_TEMP_MAX_CDEG   8500
#define DW1000_PROBE_CHECK_VBAT_MIN_MV     2500
#define DW1000_PROBE_CHECK_VBAT_MAX_MV     3800

/** @brief The checks a run makes, `spi_tx` counted when it skips. */
#define DW1000_PROBE_CHECK_CHECKS 10u

/** @brief `spi_tx`'s DEV_ID reads after each send, before its completion
 *         is waited for: 10000 reads are 313 frames. */
#define DW1000_PROBE_CHECK_TX_READS 32u

/** @brief `spi_tx`'s frame on the air, its CRC included. */
#define DW1000_PROBE_CHECK_TX_OCTETS 12u

/**
 * @brief What a run does.
 */
struct dw1000_probe_check_params {
    uint32_t reads;     /**< DEV_ID reads of `spi_read`, `spi_rx` and
                             `spi_tx` each, 1 to
                             DW1000_PROBE_CHECK_READS_MAX                */
    bool     air;       /**< `spi_tx` sends; false: it skips, and the run
                             puts nothing on the air                     */
};

/** @brief What one run found. */
struct dw1000_probe_check_result {
    bool     refused;   /**< @p reads out of range: nothing done, nothing
                             emitted                                     */
    uint32_t checks;    /**< checks made: DW1000_PROBE_CHECK_CHECKS       */
    uint32_t ok;        /**< of them, passed                             */
    uint32_t failed;    /**< of them, failed: the verdict is `fail` when
                             this is not 0                               */
    uint32_t skipped;   /**< of them, not possible here (no reset line, no
                             IRQ line the port reads, CPLOCK clear) or
                             not asked for (`spi_tx` without @p air)     */
};

/**
 * @brief Run the ten checks.
 *
 * Emits `SETUP` and `PARAMS`, one `CHECK check=` line per check (six
 * for `speeds`, one per register check and speed), then the
 * `CHECK result=` line, the verdict; then `END`, the same counts.
 * Sends nothing without @p air; with it, `spi_tx` sends a frame every
 * DW1000_PROBE_CHECK_TX_READS of its reads.
 *
 * Blocks for the reset (about 10 ms), the clock check (10 ms) and the
 * DEV_ID reads (2.2 @p reads of them, at the bus's speeds; 3.2 with
 * @p air, and each frame's airtime and completion).
 *
 * @param dw         the driver, initialised and configured
 * @param p          the run's parameters
 * @param node_name  the `node=` of every line
 * @param emit_line  where the lines go
 */
struct dw1000_probe_check_result
dw1000_probe_check_run(dw1000_t *dw, const struct dw1000_probe_check_params *p,
                       const char *node_name,
                       void (*emit_line)(const char *line));

/** @} */

#endif
