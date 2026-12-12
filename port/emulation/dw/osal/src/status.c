/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's status and interrupt line: the chip's flags of
 * its last reception and what a host read of SYS_STATUS shows of them,
 * the HPDWARN and TXPUTE conditions, IRQS and its rising edge. The edge
 * is counted here; the runtime delivers it (rt_live.c).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "model.h"


/* The swinging bits of SYS_STATUS: the four of UM table 7, the ones the
 * passthrough mask (reg.c) leaves out of the write that reaches both sets.
 * All four live in byte 1 of the register, which is what lets a host
 * read or write be patched a byte at a time below.
 */
#define E_MSK_SYS_STATUS_SWING						\
    (DW1000_FLG_SYS_STATUS_LDEDONE | DW1000_FLG_SYS_STATUS_RXDFR |	\
     DW1000_FLG_SYS_STATUS_RXFCG   | DW1000_FLG_SYS_STATUS_RXFCE)

#define E_SYS_STATUS_SWING_BYTE	1

_Static_assert((E_MSK_SYS_STATUS_SWING & ~(0xffu << (8 * E_SYS_STATUS_SWING_BYTE))) == 0,
	       "the swinging bits are confined to one byte of SYS_STATUS");


/*-- The chip's flags of its last reception ----------------------------*/

/* DW1000.md, "With the buffer pointers aligned, the swinging status bits
 * are the chip's flags, not the buffer's" (measured on rpi-c and
 * rpi-d, double buffered with RXAUTR clear). One of its three
 * observations is modelled here, the third: with the two pointers on
 * one buffer the host reads the chip's own flags. Of the other two, the
 * clear that takes with the receiver off is what the register sets
 * already did, and the clear that does not take with the receiver on is
 * not modelled (port/emulation/README.md, "Still not modelled"); what
 * a released set keeps until the enable into it is
 * (e_status_enable_set_locked()),
 * and the clear written with both buffers held is
 * (e_status_write_both_held_locked()).
 *
 * The record is set where a reception completes, cleared on every
 * receiver turn-on, and read at the host's own access: a status write,
 * a TRXOFF and an HRBPT all leave it alone. It is deliberately not put
 * into either register set. Writing it into storage would make the
 * chip's flags part of a buffer's latch, which is the very thing the
 * measurement says they are not. IRQS stays the storage's: with the
 * pointers aligned it is up while the host's set holds an unmasked bit
 * (e_status_enable_set_locked()).
 */
void e_rx_live_set_locked(struct emu_core *c, uint32_t sys_status) {
    c->rx_live = sys_status & E_MSK_SYS_STATUS_SWING;
}

void e_rx_live_clear_locked(struct emu_core *c) {
    c->rx_live = 0;
}

/* What a host read of SYS_STATUS shows in those bits.
 *
 * With the pointers on one buffer and nothing outstanding they are the
 * record, whatever the set the host is on holds; the rest of the word,
 * and every access with the pointers apart, is the storage as before.
 * Patched in the bytes on their way out rather than in the storage
 * itself, for the reason above. @p offset and @p length are the host's,
 * so a read of part of the register is covered too.
 *
 * "Nothing outstanding" is what the measured case is: the IC parked on
 * the buffer a toggle has just released, no frame waiting to be read.
 * The other way the two pointers come together is the wrap-around of UM
 * 4.3.5, both buffers held by the host and the IC back where it started
 * (`pending` 2); there the set the host is on is that buffer's own latch
 * and must read as such, or the frame waiting in it could never be seen.
 */
void e_status_live_view_locked(struct emu_core *c, size_t offset,
			       uint8_t *data, size_t length) {
    if (!c->dblbuff || (c->rbp_host != c->rbp_ic) || (c->pending != 0))
	return;
    if ((offset > E_SYS_STATUS_SWING_BYTE) ||
	((offset + length) <= E_SYS_STATUS_SWING_BYTE))
	return;

    const uint8_t mask = (uint8_t)(E_MSK_SYS_STATUS_SWING >>
				   (8 * E_SYS_STATUS_SWING_BYTE));
    const uint8_t live = (uint8_t)(c->rx_live >>
				   (8 * E_SYS_STATUS_SWING_BYTE));
    uint8_t      *byte = &data[E_SYS_STATUS_SWING_BYTE - offset];

    *byte = (uint8_t)((*byte & ~mask) | (live & mask));
}


/* What a host write of SYS_STATUS does to the swinging bits with both
 * buffers held: double buffered, RXAUTR clear, a frame B read into the
 * host's buffer, the receiver enabled again without a toggle, and frame C
 * landed in the other one, which leaves the pointers together (`pending`
 * 2, UM 4.3.5) and the chip idle. Measured (DW1000.md, "With both buffers
 * held, a status clear of the swinging bits wipes the newer frame's"): a
 * write-one-to-clear of LDEDONE RXDFR RXFCG RXFCE leaves the host's set
 * as it was, and clears those bits in the other set, C's, which the host
 * finds empty once it toggles onto it. Done here by taking the swinging
 * bits out of the write @p data, the host's set then untouched, and
 * clearing them in the other set's storage. Nothing else is modelled
 * outside that state: there the write goes to the host's set as before.
 */
void e_status_write_both_held_locked(struct emu_core *c, size_t offset,
				     uint8_t *data, size_t length) {
    if (!c->dblbuff || (c->rbp_host != c->rbp_ic) ||
	((c->pending != 2) && (c->pending != 0)) || !E_IS_STATE(c, IDLE))
	return;
    if ((offset > E_SYS_STATUS_SWING_BYTE) ||
	((offset + length) <= E_SYS_STATUS_SWING_BYTE))
	return;

    const uint8_t mask  = (uint8_t)(E_MSK_SYS_STATUS_SWING >>
				    (8 * E_SYS_STATUS_SWING_BYTE));
    uint8_t      *byte  = &data[E_SYS_STATUS_SWING_BYTE - offset];
    const int     other = (c->rbp_host + 1) % 2;

    /* Both held: the clear goes to the other set, the newer frame's.
     * Nothing pending: it goes nowhere, the host's set keeping its bits
     * (DW1000.md, "A released buffer keeps its swinging status bits past
     * the toggle": a full clear there left IRQS and the pin up). */
    if (c->pending == 2)
	E_REG_KEY(c, SYS_STATUS)->data[other][E_SYS_STATUS_SWING_BYTE] &=
	    (uint8_t)~(*byte & mask);
    *byte &= (uint8_t)~mask;
}


/* A receiver enable drops the swinging bits of the buffer it is into,
 * the one the IC pointer is on; HRBPT drops nothing. Measured, double
 * buffered with RXAUTR clear (DW1000.md, "A released buffer keeps its
 * swinging status bits past the toggle"): a set left by HRBPT with its
 * bits still set holds IRQS and the line up when the host comes back
 * onto it with the pointers aligned and the receiver off, and an enable
 * leaves the bits of the buffer the IC is not on as they were. Which
 * leaves the enable into that buffer as where they go.
 *
 * Two cases are left alone, neither measured: both buffers held, where
 * the IC's buffer still carries a frame the host has not read, and
 * RXAUTR set. In both the next frame into the buffer overwrites them.
 * Called at a receiver turn-on (e_rx_arm_timeouts_locked()). Single
 * buffered, the host's enable is e_status_host_enable_locked()'s.
 */
void e_status_enable_set_locked(struct emu_core *c) {
    if (!c->dblbuff || (c->pending >= 2))
	return;
    if (DW1000_GET_FLG(E_REG_IC_READ32_KEY(c, SYS_CFG), SYS_CFG_RXAUTR))
	return;

    const uint8_t mask = (uint8_t)(E_MSK_SYS_STATUS_SWING >>
				   (8 * E_SYS_STATUS_SWING_BYTE));

    E_REG_KEY(c, SYS_STATUS)->data[c->rbp_ic][E_SYS_STATUS_SWING_BYTE] &=
	(uint8_t)~mask;
}

/* Single buffered, the host's receiver enable drops the frame's flags
 * from the one set: RXDFR, RXFCG, RXFCE and LDEDONE are each
 * "automatically cleared by the RX enable" (UM 7.2.17, pp. 82-83). The
 * host's RXENAB, immediate or delayed, when it turns the receiver on.
 *
 * The chip's own turn-ons are left alone: WAIT4RESP's, the RXAUTR
 * re-enable, the one after an automatic ACK. For these four bits the
 * manual says "the RX enable", where for RXPRD, RXPHE and the other
 * single bits it says "the next receiver enable, including those caused
 * by the RXAUTR auto-re-enable"; which turn-ons "the RX enable" covers
 * it does not say. Double buffered, e_status_enable_set_locked().
 */
void e_status_host_enable_locked(struct emu_core *c) {
    if (c->dblbuff)
	return;

    const uint8_t mask = (uint8_t)(E_MSK_SYS_STATUS_SWING >>
				   (8 * E_SYS_STATUS_SWING_BYTE));

    E_REG_KEY(c, SYS_STATUS)->data[0][E_SYS_STATUS_SWING_BYTE] &=
	(uint8_t)~mask;
}


/* The transmitter power-up time.
 *
 * UM 3.3 puts it at "a few microseconds" and gives no number; it is what
 * separates a delayed send that goes out cleanly from one that raises
 * TXPUTE, its preamble truncated while the transmitter comes up. Five
 * microseconds is this model's choice, not the manual's.
 */
#define E_TX_POWERUP_TICKS	((uint64_t)DW1000_USEC_TO_CLOCK(5))


/*-- HPDWARN and TXPUTE ------------------------------------------------*/

/* Both are conditions, not events, and the model must not latch them.
 *
 * UM 7.2.17 on HPDWARN: "READ ONLY. It will clear when the delayed TX/RX
 * is cancelled or when the delay remaining is no longer greater than
 * half a period of the system clock." And on TXPUTE: "READ ONLY. It will
 * clear as soon as the DW1000 begins to send preamble, (or if the DW1000
 * is returned to idle)."
 *
 * So neither is set once and left; each is recomputed from how far the
 * armed operation still is from starting, which is what makes a
 * cancelled operation clear HPDWARN by itself (TRXOFF disarms, nothing
 * is pending, the bit reads zero), and what makes a marginal delay stop
 * warning once the counter has caught up with it.
 *
 * That the deadline is carried at 64 bits is what makes this expressible:
 * "more than half a period away" is a real distance here, where at 40
 * bits it would be indistinguishable from "just behind us".
 *
 * Called before anything reads SYS_STATUS, with the instant its entry
 * point read.
 */
void e_status_derived_locked(struct emu_core *c, emu_time_t now) {
    uint64_t sys_stat = E_REG_IC_READ40_KEY(c, SYS_STATUS);
    bool     hpdwarn  = false;
    bool     txpute   = false;
    int64_t  togo     = 0;
    bool     pending  = false;

    if (E_IS_STATE(c, TX_WAIT) && c->deadline[E_DEADLINE_TX].armed) {
	togo    = (int64_t)(c->tx_start - now);
	pending = true;
    } else if (E_IS_STATE(c, RX_WAIT) && c->deadline[E_DEADLINE_RX].armed) {
	togo    = (int64_t)(c->deadline[E_DEADLINE_RX].at - now);
	pending = true;
    }

    if (pending) {
	// "more than half a period of the system clock away"
	hpdwarn = togo > (int64_t)(1ull << (DW1000_TIME_CLOCK_BITS - 1));

	/* The transmitter is powering up: past the command, not yet at
	 * the start of preamble, and with less than the power-up time to
	 * go. The manual notes a host is unlikely ever to catch this,
	 * the window being a few symbol times; it is just as narrow here.
	 */
	txpute = E_IS_STATE(c, TX_WAIT) && !hpdwarn &&
	         (togo > 0) && ((uint64_t)togo < E_TX_POWERUP_TICKS);
    }

    if (hpdwarn) DW1000_SET_FLG(sys_stat, SYS_STATUS_HPDWARN);
    else         DW1000_CLR_FLG(sys_stat, SYS_STATUS_HPDWARN);
    if (txpute)  DW1000_SET_FLG(sys_stat, SYS_STATUS_TXPUTE);
    else         DW1000_CLR_FLG(sys_stat, SYS_STATUS_TXPUTE);

    E_REG_IC_WRITE40_KEY(c, sys_stat, SYS_STATUS);
}


/* Recompute IRQS at @p now and count the rising edge in out.irq_edges,
 * for e_out_send() to deliver. Nothing here leaves the core.
 */
void e_irq_update_locked(struct emu_core *c, emu_time_t now) {
    // HPDWARN and TXPUTE are conditions; settle them before reading.
    e_status_derived_locked(c, now);

    /* Re-compute IRQS.
     *
     * From the HOST's set, not the IC's. UM 7.2.17 defines IRQS over the
     * status bits as the host sees them ("whenever a status bit ... is
     * activated and the corresponding bit in [SYS_MASK] is enabled"),
     * and four of those bits are per-buffer. Taking them from the IC's
     * set means that with both buffers full, the second frame's RXFCG
     * sits in the set the host is on while the IC has already swung back
     * to the other, so IRQS reads zero and the edge never comes: the
     * frame is stranded until a third one arrives. That is also why the
     * whole mask/clear/unmask/HRBPT dance of UM 4.3.3 exists: the line
     * follows the bits the host can see.
     */
    uint32_t sys_status = E_REG_HOST_READ32_KEY(c, SYS_STATUS);
    uint32_t sys_mask   = E_REG_IC_READ32_KEY(c, SYS_MASK);
    bool     irqs       = (sys_status & sys_mask) != 0;

    /* Written back as byte 0 alone. The whole word came from the host's
     * set and this is IC-side write, so writing it all back would push
     * that set's per-buffer bits into the other one. Byte 0 is entirely
     * passthrough (it holds no per-buffer bit), so one write reaches
     * both sets and disturbs nothing.
     */
    uint8_t byte0 = (uint8_t)sys_status;
    if (irqs) { byte0 |=  (uint8_t)DW1000_FLG_SYS_STATUS_IRQS; }
    else      { byte0 &= ~(uint8_t)DW1000_FLG_SYS_STATUS_IRQS; }
    E_REG_IC_WRITE_KEY(c, &byte0, 1, SYS_STATUS);

    // The line is level-sensitive on the chip; what a host sees is the
    // edge, so only the low-to-high transition is counted.
    if (!c->irq && irqs)
	c->out.irq_edges++;
    c->irq = irqs;
}
