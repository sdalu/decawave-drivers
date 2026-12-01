/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's status and interrupt line: the chip's flags of
 * its last reception and what a host read of SYS_STATUS shows of them,
 * the HPDWARN and TXPUTE conditions, IRQS and its rising edge, and the
 * IRQ thread that delivers each edge to the line callback.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>
#include <time.h>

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
 * not modelled at all (port/emulation/README.md, "Still not modelled").
 *
 * The record is set where a reception completes, cleared on every
 * receiver turn-on, and read at the host's own access: a status write,
 * a TRXOFF and an HRBPT all leave it alone. It is deliberately not put
 * into either register set. Writing it into storage would make the
 * chip's flags part of a buffer's latch, which is the very thing the
 * measurement says they are not, and would carry them into IRQS, whose
 * behaviour with the pointers aligned nothing measured.
 *
 * The mutex must be held for all three.
 */
void e_rx_live_set_locked(struct dw1000_emulation *e, uint32_t sys_status) {
    E_ASSERT_LOCKED(e);
    e->rx_live = sys_status & E_MSK_SYS_STATUS_SWING;
}

void e_rx_live_clear_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    e->rx_live = 0;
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
void e_status_live_view_locked(struct dw1000_emulation *e, size_t offset,
			       uint8_t *data, size_t length) {
    E_ASSERT_LOCKED(e);
    if (!e->dblbuff || (e->rbp_host != e->rbp_ic) || (e->pending != 0))
	return;
    if ((offset > E_SYS_STATUS_SWING_BYTE) ||
	((offset + length) <= E_SYS_STATUS_SWING_BYTE))
	return;

    const uint8_t mask = (uint8_t)(E_MSK_SYS_STATUS_SWING >>
				   (8 * E_SYS_STATUS_SWING_BYTE));
    const uint8_t live = (uint8_t)(e->rx_live >>
				   (8 * E_SYS_STATUS_SWING_BYTE));
    uint8_t      *byte = &data[E_SYS_STATUS_SWING_BYTE - offset];

    *byte = (uint8_t)((*byte & ~mask) | (live & mask));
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
 * point read. The mutex must be held.
 */
void e_status_derived_locked(struct dw1000_emulation *e, emu_time_t now) {
    E_ASSERT_LOCKED(e);
    uint64_t sys_stat = E_REG_IC_READ40_KEY(e, SYS_STATUS);
    bool     hpdwarn  = false;
    bool     txpute   = false;
    int64_t  togo     = 0;
    bool     pending  = false;

    if (E_IS_STATE(e, TX_WAIT) && e->deadline[E_DEADLINE_TX].armed) {
	togo    = (int64_t)(e->tx_start - now);
	pending = true;
    } else if (E_IS_STATE(e, RX_WAIT) && e->deadline[E_DEADLINE_RX].armed) {
	togo    = (int64_t)(e->deadline[E_DEADLINE_RX].at - now);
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
	txpute = E_IS_STATE(e, TX_WAIT) && !hpdwarn &&
	         (togo > 0) && ((uint64_t)togo < E_TX_POWERUP_TICKS);
    }

    if (hpdwarn) DW1000_SET_FLG(sys_stat, SYS_STATUS_HPDWARN);
    else         DW1000_CLR_FLG(sys_stat, SYS_STATUS_HPDWARN);
    if (txpute)  DW1000_SET_FLG(sys_stat, SYS_STATUS_TXPUTE);
    else         DW1000_CLR_FLG(sys_stat, SYS_STATUS_TXPUTE);

    E_REG_IC_WRITE40_KEY(e, sys_stat, SYS_STATUS);
}


/* dw1000_emulation_irq_drain(), bounded by @p until (CLOCK_REALTIME). */
bool e_irq_drain_until(struct dw1000_emulation *e,
		       const struct timespec *until) {
    bool drained;

    pthread_mutex_lock(&e->irq_mutex);
    while (!e->irq_stop && (e->irq_busy || (e->irq_pending > 0))) {
	if (pthread_cond_timedwait(&e->irq_drained, &e->irq_mutex,
				   until) == ETIMEDOUT)
	    break;
    }
    drained = e->irq_stop || (!e->irq_busy && (e->irq_pending == 0));
    pthread_mutex_unlock(&e->irq_mutex);

    return drained;
}

bool dw1000_emulation_irq_drain(struct dw1000_emulation *e,
				uint32_t timeout_ms) {
    struct timespec until;

    e_until_ms(timeout_ms, &until);
    return e_irq_drain_until(e, &until);
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_irq_hold(struct dw1000_emulation *e, bool hold) {
    pthread_mutex_lock(&e->irq_mutex);
    e->irq_held = hold;
    if (!hold)
	pthread_cond_signal(&e->irq_cond);
    pthread_mutex_unlock(&e->irq_mutex);
}
#endif


/* Recompute IRQS at @p now and count the rising edge in out.irq_edges,
 * for e_out_drain() to deliver. The model's mutex must be held; nothing
 * here leaves the model.
 */
void e_irq_update_locked(struct dw1000_emulation *e, emu_time_t now) {
    E_ASSERT_LOCKED(e);
    // HPDWARN and TXPUTE are conditions; settle them before reading.
    e_status_derived_locked(e, now);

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
    uint32_t sys_status = E_REG_HOST_READ32_KEY(e, SYS_STATUS);
    uint32_t sys_mask   = E_REG_IC_READ32_KEY(e, SYS_MASK);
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
    E_REG_IC_WRITE_KEY(e, &byte0, 1, SYS_STATUS);

    // The line is level-sensitive on the chip; what a host sees is the
    // edge, so only the low-to-high transition is counted.
    if (!e->irq && irqs)
	e->out.irq_edges++;
    e->irq = irqs;
}

/* Drive the line: @p edges for the IRQ thread, from e_out_drain(). The
 * model's mutex must NOT be held. An edge raised once
 * dw1000_emulation_stop() has begun is dropped, nobody being left to
 * deliver it.
 */
void e_irq_fire(struct dw1000_emulation *e, unsigned edges) {
    E_ASSERT_UNLOCKED(e);
    if ((e->line_cb == NULL) || (edges == 0))
	return;

    pthread_mutex_lock(&e->irq_mutex);
    if (!e->irq_stop) {
	e->irq_pending += edges;
	pthread_cond_signal(&e->irq_cond);
    }
    pthread_mutex_unlock(&e->irq_mutex);
}

/* The IRQ thread: one line_cb call per edge counted, in order, never two
 * at once, and none with a lock held, so that the callback may call the
 * driver. Edges still counted at stop are dropped.
 */
void *e_irq_thread(void *args) {
    struct dw1000_emulation *e = args;

    pthread_mutex_lock(&e->irq_mutex);
    for (;;) {
	while (!e->irq_stop && ((e->irq_pending == 0) || e->irq_held))
	    pthread_cond_wait(&e->irq_cond, &e->irq_mutex);
	if (e->irq_stop)
	    break;
	e->irq_pending--;
	e->irq_busy = true;
	pthread_mutex_unlock(&e->irq_mutex);

	EMU_DEBUG("posting interrupt");
	e->line_cb(DW1000_IOLINE_IRQ, e->line_args);

	pthread_mutex_lock(&e->irq_mutex);
	e->irq_busy = false;
	if (e->irq_pending == 0)
	    pthread_cond_broadcast(&e->irq_drained);
    }
    e->irq_pending = 0;
    pthread_cond_broadcast(&e->irq_drained);
    pthread_mutex_unlock(&e->irq_mutex);

    return NULL;
}
