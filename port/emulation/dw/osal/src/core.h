/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The core's contract: the chip's state machine as a passive object.
 * Its caller serialises every call; no core function blocks, reads a
 * clock or takes a lock. An input is a call with the instant it happens
 * at; an output is queued in the core for the caller to take.
 */

#ifndef DW1000_EMULATION_CORE_H
#define DW1000_EMULATION_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dw1000/emulation.h"


/* Device time: ticks on one timeline, 64 bits and unmasked, so that
 * which lap of the 40-bit counter is meant stays known. Each input reads
 * it once and passes it down: one transition sees one instant.
 */
typedef uint64_t emu_time_t;

/* model.h; the first member of struct dw1000_emulation (node.h). */
struct emu_core;

/* A frame going out: the TX packet as the transmitter builds it, and its
 * length on the wire (DW1000_DRIVER_PKTLEN_TX of the frame's length).
 */
struct emu_tx {
    struct dw1000_driver_iopkt pkt;
    size_t                     len;
};

/* A frame coming in. `stamp` is in host order; `frame` holds `len`
 * bytes, the FCS included.
 */
struct emu_rx {
    uint64_t       stamp;
    bool           ranging;
    size_t         len;
    const uint8_t *frame;
};

/*-- Inputs ------------------------------------------------------------*/

/* Register tables and the power-on reset, before any other call. */
void emu_core_init(struct emu_core *c);

/* RSTn released: registers, state, deadlines and plans as after a
 * power-on.
 */
void emu_core_reset(struct emu_core *c, emu_time_t now);

/* RSTn held low (@p held) or let go; the release does not reset. */
void emu_core_reset_line(struct emu_core *c, emu_time_t now, bool held);

/* The IRQ line's level: IRQS as last computed, or the level
 * dw1000_emulation_irq_stuck() holds it at. */
bool emu_core_irq_level(const struct emu_core *c);

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* dw1000_emulation_reset_ignore_hold(): a held RSTn silences no SPI. */
void emu_core_reset_hold_ignore(struct emu_core *c, bool ignore);

/* dw1000_emulation_spi_fault(): the damage to the host's reads, or
 * none for NULL. */
void emu_core_spi_fault(struct emu_core *c,
                        const struct dw1000_emulation_spi_fault *f);

/* dw1000_emulation_irq_stuck(): the line held at @p level, or -1 for
 * the model's. */
void emu_core_irq_stuck(struct emu_core *c, int level);

/* dw1000_emulation_rx_resets_exposed(): the count. */
unsigned emu_core_rx_resets_exposed(const struct emu_core *c);
#endif

/* A host SPI write of @p datalen bytes at @p offset in register file
 * @p reg: the register, the command it carries, the start and IRQS, as
 * one transition. Lost while RSTn is held low.
 */
void emu_core_spi_write(struct emu_core *c, emu_time_t now, uint8_t reg,
                        size_t offset, uint8_t *data, size_t datalen);

/* A host SPI read into @p data: SYS_TIME is @p now masked to 40 bits,
 * HPDWARN and TXPUTE are worked out at @p now. All 0xff while RSTn is
 * held low. Queues nothing.
 */
void emu_core_spi_read(struct emu_core *c, emu_time_t now, uint8_t reg,
                       size_t offset, uint8_t *data, size_t datalen);

/* Whether a frame of @p len bytes, the FCS included, fits RX_BUFFER: 2
 * to DW1000_LEN_RX_BUFFER. emu_core_rx() takes only one that does.
 */
bool emu_core_rx_len_ok(size_t len);

/* A frame from the medium, its length already checked. */
void emu_core_rx(struct emu_core *c, emu_time_t now,
                 const struct emu_rx *rx);

/* The medium's TX_DONE for send @p seq, @p stamp its TX_STAMP. Applied
 * only in state TX to the send named by @p seq; otherwise a warning and
 * no change.
 */
void emu_core_tx_done(struct emu_core *c, emu_time_t now,
                      uint64_t stamp, uint32_t seq);

/* The medium is unreachable: every deadline disarmed, state IDLE. */
void emu_core_medium_lost(struct emu_core *c, emu_time_t now);

/* Whether the receiver is up (RX or RX_WAIT) at @p now; in @p on_ago how
 * long since it last turned on, and in @p off_ago since it last stopped,
 * UINT64_MAX before it ever has: what dw1000_emulation_rx_state()
 * reports. */
bool emu_core_rx_state(const struct emu_core *c, emu_time_t now,
		       uint64_t *on_ago, uint64_t *off_ago);

/* Fire every slot due at or before @p now, earliest first, a tie to the
 * lower slot, each disarmed before its action runs. The outputs are
 * queued (struct emu_out) for the caller to take.
 */
void emu_core_advance(struct emu_core *c, emu_time_t now);

/*-- Knobs (dw1000_emulation_*, <dw1000/emulation.h>) ------------------*/

void emu_core_rx_plan_default(struct emu_core *c,
                              const struct dw1000_emulation_rx_plan *plan);
/* Fatal with E_RX_QUEUE_MAX plans already waiting. */
void emu_core_rx_plan_next(struct emu_core *c,
                           const struct dw1000_emulation_rx_plan *plan);
void emu_core_drop_next_start(struct emu_core *c);
void emu_core_drop_next_rx_enable(struct emu_core *c);
unsigned emu_core_rf_writes_in_send(const struct emu_core *c);

/*-- Outputs -----------------------------------------------------------*/

/* The earliest armed deadline into @p at; false when none is armed. */
bool emu_core_next_deadline(const struct emu_core *c, emu_time_t *at);

/* Rising edges of IRQS raised and not yet taken, and the take of one. */
unsigned emu_core_irq_edges(const struct emu_core *c);
bool emu_core_take_irq_edge(struct emu_core *c);

/* The frame queued for the medium into @p tx, false when none is: at
 * most one is queued. The core then waits in TX for
 * emu_core_tx_done().
 */
bool emu_core_take_tx(struct emu_core *c, struct emu_tx *tx);

/* The receiver enables (RX_CONFIG) owed to the medium, host or delayed,
 * and none afterwards.
 */
unsigned emu_core_take_rx_on(struct emu_core *c);

#endif
