/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The driver against the model, at every public exit the test calls.
 *
 * Included by a test after check.h, fixture.h and the driver's headers,
 * it wraps the public calls that move the transceiver in a macro of
 * their own name: the call runs, then, unless it was made from inside
 * another wrapped call (a callback of dw1000_process_events()), the
 * driver's view is compared with the model's, read straight from its
 * core (node.h, model.h): no SPI transfer, so neither the SPI counts
 * nor a fault knob counting reads see the check.
 *
 *   (i)   dw->state IDLE: the chip is not receiving (model state RX
 *         or RX_WAIT)
 *   (ii)  dw->state RX: the chip receiving, or a receive event
 *         standing (a receive bit in either swinging set, or the
 *         chip's own record, rx_live)
 *   (iii) SYS_MASK as the chip holds it: dw->sys_mask, less the
 *         swinging group while dw->rx_irq_held
 *         (_dw1000_irq_mask_write())
 *
 * A violation prints one "invariant:" line with the call, its line
 * and the values, and fails the step it falls in: step() is wrapped
 * too. Two kinds of exit are not compared, and inv_except[] lists the
 * steps whose violations the test itself causes:
 *
 *   - a dw1000_initialise() that refused: it has written nothing, the
 *     chip being the context's that initialised it before
 *   - a call inside another wrapped call: the callbacks of
 *     dw1000_process_events() run in the middle of its pass
 */

#ifndef DW1000_TESTS_EMULATION_INVARIANT_H
#define DW1000_TESTS_EMULATION_INVARIANT_H

#include <inttypes.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_reg.h"
#include "dw1000/osal.h"
#include "node.h"

/* The receive bits of SYS_STATUS: a frame, an error or a timeout the
 * driver has yet to take. */
#define INV_RX_EVENTS							\
    (DW1000_FLG_SYS_STATUS_RXDFR  | DW1000_FLG_SYS_STATUS_RXFCG  |	\
     DW1000_FLG_SYS_STATUS_RXFCE  | DW1000_FLG_SYS_STATUS_RXPHE  |	\
     DW1000_FLG_SYS_STATUS_RXRFSL | DW1000_FLG_SYS_STATUS_RXRFTO |	\
     DW1000_FLG_SYS_STATUS_LDEERR | DW1000_FLG_SYS_STATUS_RXOVRR |	\
     DW1000_FLG_SYS_STATUS_RXPTO  | DW1000_FLG_SYS_STATUS_RXSFDTO)

/* SYS_MASK's swinging group (UM table 7), as the driver drops it. */
#define INV_MASK_SWING							\
    (DW1000_FLG_SYS_MASK_MRXDFR | DW1000_FLG_SYS_MASK_MRXFCG |		\
     DW1000_FLG_SYS_MASK_MRXFCE | DW1000_FLG_SYS_MASK_MLDEDONE)

/* The three invariants, as bits of inv_kinds and inv_except[]. */
#define INV_I			(1u << 0)
#define INV_II			(1u << 1)
#define INV_III			(1u << 2)

static unsigned inv_depth;       /* wrapped calls in progress */
static unsigned inv_violations;  /* since the last step() */
static unsigned inv_kinds;       /* which invariants they broke */

/* The steps that break an invariant by hand, and which. */
static const struct {
    const char *step;
    unsigned    kinds;
} inv_except[] = {
    /* The step writes SYS_MASK itself, MTXFRB alone, to see TXFRB
     * raise the line. */
    { "tx delayed, TXFRB interrupt", INV_III },
    /* The wire's server swallows the RX_CONFIG, or is gone: the node
     * drops the enable the driver made. */
    { "unanswered call",             INV_II  },
    { "late reply is dropped",       INV_II  },
    { "medium vanishes",             INV_II  },
    /* dw1000_emulation_drop_next_rx_enable(): the chip loses the
     * enable the driver made, which is what these steps recover
     * from. */
    { "an owed receiver reset finds the receiver down", INV_II },
    { "rxauto: a polled PHY header error's reset finds the receiver down",
      INV_II },
    { "rxauto: a polled RXPTO's reset finds the receiver down", INV_II },
    /* The model does not take the soft reset dw1000_initialise()
     * runs: the delayed receive the step armed before it is still
     * waiting in the model. */
    { "a soft reset resets the driver's bookkeeping of the chip", INV_I },
};

static uint32_t
inv_le32(const uint8_t *b)
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
	   ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static void
inv_check(dw1000_t *dw, const char *call, int line)
{
    struct dw1000_emulation *e;
    struct emu_core         *c;
    bool                     live;
    int                      cstate;
    uint32_t                 mask, ic, host, rx_live;
    uint8_t                  b[4];

    if ((dw == NULL) || (dw->config == NULL) || (dw->config->spi == NULL) ||
	((e = dw->config->spi->emulation) == NULL))
	return;
    c    = &e->core;
    live = (strcmp(e->rt->name, "live") == 0);

    /* The live runtime's threads change the core under this lock. */
    if (live)
	pthread_mutex_lock(&e->lock);
    cstate  = c->state;
    mask    = inv_le32(c->reg_SYS_MASK);
    e_reg_read(c, DW1000_REG_SYS_STATUS, 0, b, 4, true);
    ic      = inv_le32(b);
    e_reg_read(c, DW1000_REG_SYS_STATUS, 0, b, 4, false);
    host    = inv_le32(b);
    rx_live = c->rx_live;
    if (live)
	pthread_mutex_unlock(&e->lock);

    const bool receiving = (cstate == E_STATE_RX) ||
			   (cstate == E_STATE_RX_WAIT);
    const bool standing  = ((ic | host | rx_live) & INV_RX_EVENTS) != 0;
    const uint32_t want  = dw->rx_irq_held
			 ? (dw->sys_mask & ~(uint32_t)INV_MASK_SWING)
			 : dw->sys_mask;

    if ((dw->state == DW1000_STATE_IDLE) && receiving) {
	printf("invariant: %s (line %d): (i) state IDLE, model %s,"
	       " rxauto %d, rx_w4r_taken %d\n", call, line, e_state[cstate],
	       dw->config->rxauto, dw->rx_w4r_taken);
	inv_violations++;
	inv_kinds |= INV_I;
    }
    if ((dw->state == DW1000_STATE_RX) && ! receiving && ! standing) {
	printf("invariant: %s (line %d): (ii) state RX, model %s,"
	       " no receive event (ic 0x%08" PRIx32 " host 0x%08" PRIx32
	       " live 0x%08" PRIx32 ")\n", call, line, e_state[cstate],
	       ic, host, rx_live);
	inv_violations++;
	inv_kinds |= INV_II;
    }
    if (mask != want) {
	printf("invariant: %s (line %d): (iii) SYS_MASK 0x%08" PRIx32
	       ", driver 0x%08" PRIx32 " (sys_mask 0x%08" PRIx32
	       ", rx_irq_held %d), state %u, model %s\n", call, line, mask,
	       want, dw->sys_mask, dw->rx_irq_held, dw->state,
	       e_state[cstate]);
	inv_violations++;
	inv_kinds |= INV_III;
    }
}

/* The check, at the outermost wrapped call's exit only. */
#define INV_ENTER()		(inv_depth++)
#define INV_LEAVE(dw, name)						\
    do {								\
	if (--inv_depth == 0)						\
	    inv_check((dw), (name), __LINE__);				\
    } while (0)

#define INV_CALL(dw, name, expr)					\
    __extension__ ({							\
	INV_ENTER();							\
	__typeof__(expr) inv_r_ = (expr);				\
	INV_LEAVE(dw, name);						\
	inv_r_;								\
    })

#define INV_VOID(dw, name, expr)					\
    __extension__ ({							\
	INV_ENTER();							\
	(expr);								\
	INV_LEAVE(dw, name);						\
    })

#define dw1000_txrx_off(dw)						\
    INV_VOID(dw, "dw1000_txrx_off", dw1000_txrx_off(dw))
#define dw1000_txrx_idle(dw)						\
    INV_VOID(dw, "dw1000_txrx_idle", dw1000_txrx_idle(dw))
#define dw1000_txrx_stop(dw, ...)					\
    INV_VOID(dw, "dw1000_txrx_stop", dw1000_txrx_stop(dw, __VA_ARGS__))
#define dw1000_rx_clear_status_done(dw)					\
    INV_VOID(dw, "dw1000_rx_clear_status_done",				\
	     dw1000_rx_clear_status_done(dw))
#define dw1000_tx_clear_status_done(dw)					\
    INV_VOID(dw, "dw1000_tx_clear_status_done",				\
	     dw1000_tx_clear_status_done(dw))
#define dw1000_interrupt(dw, ...)					\
    INV_VOID(dw, "dw1000_interrupt", dw1000_interrupt(dw, __VA_ARGS__))
#define dw1000_rx_set_timeout(dw, ...)					\
    INV_VOID(dw, "dw1000_rx_set_timeout",				\
	     dw1000_rx_set_timeout(dw, __VA_ARGS__))
#define dw1000_rx_set_timeout_preamble(dw, ...)				\
    INV_VOID(dw, "dw1000_rx_set_timeout_preamble",			\
	     dw1000_rx_set_timeout_preamble(dw, __VA_ARGS__))
#define dw1000_txrx_set_time(dw, ...)					\
    INV_VOID(dw, "dw1000_txrx_set_time",				\
	     dw1000_txrx_set_time(dw, __VA_ARGS__))

#define dw1000_process_events(dw)					\
    INV_CALL(dw, "dw1000_process_events", dw1000_process_events(dw))
#define dw1000_rx_start(dw, ...)					\
    INV_CALL(dw, "dw1000_rx_start", dw1000_rx_start(dw, __VA_ARGS__))
#define dw1000_tx_start(dw, ...)					\
    INV_CALL(dw, "dw1000_tx_start", dw1000_tx_start(dw, __VA_ARGS__))
#define dw1000_tx_send(dw, ...)						\
    INV_CALL(dw, "dw1000_tx_send", dw1000_tx_send(dw, __VA_ARGS__))
#define dw1000_tx_sendv(dw, ...)					\
    INV_CALL(dw, "dw1000_tx_sendv", dw1000_tx_sendv(dw, __VA_ARGS__))
#define dw1000_tx_extended_send(dw, ...)				\
    INV_CALL(dw, "dw1000_tx_extended_send",				\
	     dw1000_tx_extended_send(dw, __VA_ARGS__))
#define dw1000_tx_fctrl(dw, ...)					\
    INV_CALL(dw, "dw1000_tx_fctrl", dw1000_tx_fctrl(dw, __VA_ARGS__))
#define dw1000_configure(dw, ...)					\
    INV_CALL(dw, "dw1000_configure", dw1000_configure(dw, __VA_ARGS__))
#define dw1000_initialise(dw)						\
    __extension__ ({							\
	INV_ENTER();							\
	int inv_r_ = dw1000_initialise(dw);				\
	if (inv_r_ != 0)						\
	    inv_depth--;						\
	else								\
	    INV_LEAVE(dw, "dw1000_initialise");			\
	inv_r_;								\
    })
#define dw1000_tx_measure_lead(dw, ...)					\
    INV_CALL(dw, "dw1000_tx_measure_lead",				\
	     dw1000_tx_measure_lead(dw, __VA_ARGS__))
#define dw1000_tx_calibrate_pg_delay(dw, ...)				\
    INV_CALL(dw, "dw1000_tx_calibrate_pg_delay",			\
	     dw1000_tx_calibrate_pg_delay(dw, __VA_ARGS__))
#define dw1000_read_temp_vbat(dw, ...)					\
    INV_CALL(dw, "dw1000_read_temp_vbat",				\
	     dw1000_read_temp_vbat(dw, __VA_ARGS__))

/* A step fails on a violation found while it ran. */
static void
inv_step(const char *what, const char *why)
{
    unsigned excepted = 0;

    for (size_t i = 0; i < sizeof(inv_except) / sizeof(inv_except[0]); i++)
	if (strcmp(inv_except[i].step, what) == 0)
	    excepted = inv_except[i].kinds;
    if ((why == NULL) && ((inv_kinds & ~excepted) != 0))
	why = REASON("%u driver and model invariant violations",
		     inv_violations);
    inv_violations = 0;
    inv_kinds      = 0;
    step(what, why);
}
#define step(what, why) inv_step((what), (why))

#endif
