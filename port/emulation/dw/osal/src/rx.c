/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's receiver: the double receive buffer, the receive
 * plans, the receiver enable and its timeouts, a frame from the medium
 * server written into the registers, and the LDE phase that follows it.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <pthread.h>

#include "model.h"


/*-- The double receive buffer -----------------------------------------*/

/* Publish the two buffer pointers into SYS_STATUS.
 *
 * HSRBP and ICRBP are bits 30 and 31, which the passthrough mask puts
 * outside the swinging part of SYS_STATUS, so one write reaches both
 * sets and a host reads the same answer whichever set it is on. The
 * mutex must be held.
 */
void e_dblbuff_publish_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);

    if (e->rbp_host) DW1000_SET_FLG(sys_status, SYS_STATUS_HSRBP);
    else             DW1000_CLR_FLG(sys_status, SYS_STATUS_HSRBP);
    if (e->rbp_ic)   DW1000_SET_FLG(sys_status, SYS_STATUS_ICRBP);
    else             DW1000_CLR_FLG(sys_status, SYS_STATUS_ICRBP);

    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);
}

/* The HRBPT command: the host is done with the buffer it holds.
 *
 * UM 4.3.2: "Every time the HRBPT command is issued the HSRBP status bit
 * will toggle", and UM 4.3.5: "The overrun condition and the RXOVRR
 * status bit will be cleared as soon as the host issues the HRBPT
 * command." The mutex must be held.
 */
void e_dblbuff_toggle_host_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    e->rbp_host = !e->rbp_host;
    if (e->pending > 0)
	e->pending--;

    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_RXOVRR);
    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);

    e_dblbuff_publish_locked(e);
    EMU_DEBUG("dblbuff: HRBPT, host now on set %d (ic %d, %u pending)",
	      e->rbp_host, e->rbp_ic, e->pending);
}


/* Does the receiver come back on by itself?
 *
 * UM 5.3.2, the RXAUTR configuration bit. It is what makes the double
 * buffer worth having: without it the host has to re-enable between
 * frames, so a second frame can never arrive while the first is still
 * unread and an overrun cannot happen.
 *
 * Nothing is sent to the medium server when the receiver comes back
 * this way. RX_CONFIG is a request, answered synchronously, and the
 * only place this is decided is inside the rsvc reader's own callback
 * which is the thread that would have to read the reply. The
 * reference server applies no behaviour to RX_CONFIG anyway
 * (port/emulation/README.md), so the model's state is the whole of it.
 */
static bool e_rx_auto_reenable(struct dw1000_emulation *e, bool good) {
    uint32_t sys_cfg = E_REG_IC_READ32_KEY(e, SYS_CFG);

    if (!DW1000_GET_FLG(sys_cfg, SYS_CFG_RXAUTR))
	return false;

    /* UM 7.2.6, RXAUTR, whose two cases are not the same:
     *
     *   (a) Double-buffered mode: After a frame reception event or
     *       failure (except a frame wait timeout), the receiver will
     *       re-enable to receive another frame.
     *   (b) Single-buffered mode: After a frame reception failure
     *       (except a frame wait timeout), the receiver will re-enable
     *       to re-attempt reception.
     *
     * So a *good* frame re-enables the receiver only when there is a
     * second buffer for the next one to go into. Single buffered, the
     * chip stops and waits for the host to read the one buffer out,
     * which is the whole reason double buffering exists.
     *
     * The frame wait timeout is excluded in both, and needs no code
     * here: a timeout returns to idle without asking.
     */
    return e->dblbuff ? true : !good;
}

/* A frame has been taken: the IC moves to the other set.
 *
 * UM 4.3.2: "Reception of a new frame with good CRC will cause the ICRBP
 * bit to increment (or toggle). In the case that a received frame is
 * rejected by frame filtering or bad CRC the ICRBP will not move on and
 * the buffer will be reused for the next incoming frame." So this is
 * called for a good frame and nothing else.
 *
 * Called after the interrupt has been worked out, not before: everything
 * about the frame, its status bits included, belongs to the set the
 * IC was on while writing it.
 */
void e_dblbuff_advance_ic_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    if (!e->dblbuff)
	return;

    e->rbp_ic = !e->rbp_ic;
    e->pending++;
    e_dblbuff_publish_locked(e);
    EMU_DEBUG("dblbuff: frame taken, ic now on set %d (host %d, %u pending)",
	      e->rbp_ic, e->rbp_host, e->pending);
}


/* Refuse an accumulator content of the wrong length. Called before the
 * mutex is taken, so that the fatal error leaves it free.
 */
static void e_rx_plan_check(const struct dw1000_emulation_rx_plan *plan) {
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if ((plan != NULL) && (plan->accumulator != NULL) &&
	(plan->accumulator_len != DW1000_LEN_ACC_MEM))
	EMU_FATAL("an accumulator content of %zu octets, want %d",
		  plan->accumulator_len, DW1000_LEN_ACC_MEM);
#else
    (void)plan;
#endif
}

/* Copy the caller's plan into the model's form, @p plan NULL being the
 * zero plan. The mutex must be held.
 */
static void e_rx_plan_copy_locked(struct e_rx_plan *to,
				  const struct dw1000_emulation_rx_plan *plan) {
    memset(to, 0, sizeof(*to));
    if (plan == NULL)
	return;

    to->phy_fail  = plan->phy_fail;
    to->car_int   = plan->carrier_integrator;
    to->diag      = plan->diag;
    to->lde_delay = plan->lde_delay;
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (plan->accumulator != NULL)
	memcpy(to->acc, plan->accumulator, sizeof(to->acc));
#endif
}

/* The plan of the frame arriving now: the queue's head, taken off it, or
 * the default. The mutex must be held, and the plan is read before it is
 * released: a popped slot is free for the next dw1000_emulation_rx_next().
 */
static const struct e_rx_plan *
e_rx_plan_take_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    if (e->rx_queue_len == 0)
	return &e->rx_default;

    const struct e_rx_plan *plan = &e->rx_queue[e->rx_queue_head];
    e->rx_queue_head = (e->rx_queue_head + 1) % E_RX_QUEUE_MAX;
    e->rx_queue_len--;
    return plan;
}

void dw1000_emulation_rx_default(struct dw1000_emulation *e,
				 const struct dw1000_emulation_rx_plan *plan) {
    e_rx_plan_check(plan);

    e_lock(e);
    e_rx_plan_copy_locked(&e->rx_default, plan);
    e_unlock(e);
}

void dw1000_emulation_rx_next(struct dw1000_emulation *e,
			      const struct dw1000_emulation_rx_plan *plan) {
    e_rx_plan_check(plan);

    e_lock(e);
    if (e->rx_queue_len >= E_RX_QUEUE_MAX) {
	e_unlock(e);
	EMU_FATAL("receive plan queue full (%d plans)", E_RX_QUEUE_MAX);
    }
    unsigned tail = (e->rx_queue_head + e->rx_queue_len) % E_RX_QUEUE_MAX;
    e_rx_plan_copy_locked(&e->rx_queue[tail], plan);
    e->rx_queue_len++;
    e_unlock(e);
}


/*-- Airtime and timing constants --------------------------------------*/

/* One RX_FWTO unit, in device clock ticks.
 *
 * UM 7.2.14: "the exact unit is 512 counts of the fundamental 499.2 MHz
 * UWB clock, or 1.026 us". 512 chips times 128 ticks per chip.
 */
#define E_TICKS_PER_FWTO	(512 * 128)


/*-- Receive timing ----------------------------------------------------*/

/* PAC size in preamble symbols, recovered from DRX_TUNE2.
 *
 * UM 7.2.40.9 programs DRX_PRETOC in units of PAC size, and UM 7.2.40.5
 * is where the PAC size is actually set, as one of eight opaque tuning
 * words, four per PRF. The model has to go the other way, so it matches
 * the word it was given against the same eight values; a host that wrote
 * something else gets the 8-symbol default and a warning, which is all
 * that can honestly be said about an undocumented value.
 */
static unsigned e_pac_symbols(uint32_t drx_tune2) {
    static const struct { uint32_t tune2; unsigned pac; } known[] = {
	{ 0x311A002D,  8 }, { 0x331A0052, 16 },	  // 16 MHz PRF
	{ 0x351A009A, 32 }, { 0x371A011D, 64 },
	{ 0x313B006B,  8 }, { 0x333B00BE, 16 },	  // 64 MHz PRF
	{ 0x353B015E, 32 }, { 0x373B0296, 64 },
    };
    for (size_t i = 0 ; i < sizeof(known)/sizeof(known[0]) ; i++)
	if (known[i].tune2 == drx_tune2)
	    return known[i].pac;

    EMU_WARNING("DRX_TUNE2 = 0x%08" PRIx32 " is not one of the eight"
		" documented tuning words; assuming a PAC of 8 symbols",
		drx_tune2);
    return 8;
}

/* Ticks per preamble symbol for the configured PRF (CHAN_CTRL.RXPRF).
 */
static uint64_t e_ticks_per_psym(struct dw1000_emulation *e) {
    uint32_t chan_ctrl = E_REG_IC_READ32_KEY(e, CHAN_CTRL);
    return (DW1000_GET_VAL(chan_ctrl, CHAN_CTRL_RXPRF) == DW1000_PRF_64MHZ)
	 ? E_TICKS_PER_PSYM_64MHZ : E_TICKS_PER_PSYM_16MHZ;
}

/* Arm the receive timeout that will expire first, counting from @p from.
 *
 * Two of the chip's three receive timeouts can fire in this model:
 *
 *  - RXPTO, the preamble detection timeout (DRX_PRETOC), which UM
 *    7.2.40.9 starts "as soon as the receiver is enabled to hunt for
 *    preamble" and whose period is (DRX_PRETOC + 1) PACs;
 *  - RXRFTO, the frame wait timeout (RX_FWTO), which UM 7.2.14 starts at
 *    the same moment when RXWTOE is set.
 *
 * RXSFDTO cannot: UM 7.2.40.7 starts it at preamble detection, and this
 * model has no preamble: a frame either arrives whole from the medium
 * server or does not arrive. Not arming it is the honest reading; see
 * port/emulation/README.md.
 *
 * Whichever of the two is nearer is the one that will be reached, and
 * both stop the reception, so a single slot holds them. The mutex must
 * be held.
 */
void e_rx_arm_timeouts_locked(struct dw1000_emulation *e, uint64_t from_full) {
    E_ASSERT_LOCKED(e);
    /* Every receiver turn-on passes through here, and only a turn-on
     * does: the host's RXENAB, a delayed receive coming due, the
     * WAIT4RESP receiver at the end of a send, and the three RXAUTR
     * re-enables. So this is where the chip's flags of the last
     * reception go: "The next receiver enable resets them" (DW1000.md,
     * "With the buffer pointers aligned, the swinging status bits are
     * the chip's flags, not the buffer's").
     */
    e_rx_live_clear_locked(e);

    uint32_t sys_cfg  = E_REG_IC_READ32_KEY(e, SYS_CFG);
    uint16_t pretoc   = E_REG_IC_READ16_KEY(e, DRX_CONF, DRX_PRETOC);
    uint16_t fwto     = E_REG_IC_READ16_KEY(e, RX_FWTO);

    bool     have     = false;
    uint64_t at       = 0;
    uint64_t flag     = 0;

    // Preamble detection timeout: a programmed zero disables it.
    if (pretoc != 0) {
	uint32_t tune2 = E_REG_IC_READ32_KEY(e, DRX_CONF, DRX_TUNE2);
	uint64_t span  = (uint64_t)(pretoc + 1u)
	               * e_pac_symbols(tune2)
	               * e_ticks_per_psym(e);
	at    = from_full + span;
	flag  = DW1000_FLG_SYS_STATUS_RXPTO;
	have  = true;
    }

    // Frame wait timeout: only when RXWTOE says so.
    if (DW1000_GET_FLG(sys_cfg, SYS_CFG_RXWTOE) && (fwto != 0)) {
	uint64_t span = (uint64_t)fwto * E_TICKS_PER_FWTO;
	uint64_t cand = from_full + span;
	if (!have || (int64_t)(cand - at) < 0) {
	    at   = cand;
	    flag = DW1000_FLG_SYS_STATUS_RXRFTO;
	}
	have = true;
    }

    if (have) {
	EMU_DEBUG("rx: arming %s in %" PRIu64 " ticks",
		  (flag == DW1000_FLG_SYS_STATUS_RXPTO) ? "RXPTO" : "RXRFTO",
		  at - from_full);
	e_deadline_arm_locked(e, E_DEADLINE_RXTO, at, flag);
    } else {
	e_deadline_disarm_locked(e, E_DEADLINE_RXTO);
    }
}


/*-- Receiver enable ---------------------------------------------------*/

/* Put the receiver on the air and tell the medium server. The mutex must
 * NOT be held; the caller has already moved the state.
 */
static int e_rx_engage(struct dw1000_emulation *e) {
    E_ASSERT_UNLOCKED(e);
    EMU_DEBUG("rx_start: requesting rx start (sending RX_CONFIG packet)");
    struct dw1000_driver_iopkt iopkt = {
	 .drvid           = (uintptr_t) e,
	 .type            = DW1000_RSVC_RX_CONFIG,
	 .rx_config.flags = 0,
    };
    size_t pktlen = DW1000_DRIVER_PKTLEN_RX_CONFIG();

    if (rsvc_i(e->rsvc, RSVC_UWB_IO, &iopkt, pktlen) < 0) {
	/* The server has gone. Not fatal: a node outliving its medium is
	 * how every simulation ends, and aborting there turns an orderly
	 * shutdown into what looks like a crash. The receiver simply
	 * never hears anything again, which is the truthful model of a
	 * radio with nothing on the other end.
	 */
	if (e_medium_lost(e))
	    EMU_WARNING("the medium server is not answering; this node"
			" hears and says nothing until it does");
	return -1;
    }
    e_medium_ok(e);
    EMU_DEBUG("rx_start: done");
    return 0;
}

int dw1000_emulation_recv(struct dw1000_emulation *e) {
    EMU_DEBUG("rx_start: enter (state=%s)", E_GET_STATE_STR(e));
    e_lock(e);

    // Auto-clear RX enable flag as command taken into account
    uint32_t sys_ctrl  = E_REG_IC_READ32_KEY(e, SYS_CTRL);
    bool     delayed   = DW1000_GET_FLG(sys_ctrl, SYS_CTRL_RXDLYE);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_RXENAB);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_RXDLYE);
    E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);

    /* Sanity check.
     *
     * Not "the model is idle": with RXAUTR the receiver puts itself back
     * on after every frame (UM 5.3.2), so a host that enables it again
     * (which dw1000_rx_start() does on each call) finds it already
     * on, and the chip takes that in its stride. What is not allowed is
     * enabling the receiver on top of a transmission.
     */
    DW1000_ASSERT(! E_IS_STATE(e, TX) && ! E_IS_STATE(e, TX_WAIT),
		  "receiver not enabled during a transmission");
    DW1000_ASSERT(! DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TXSTRT),
		  "receiver enabled with no transmit pending");


    if (delayed) {
	/* UM 4.2: the chip stays idle until SYS_TIME reaches DX_TIME and
	 * only then turns the receiver on, which is also the moment the
	 * receive timeouts start counting (UM 7.2.40.9).
	 */
	uint64_t now = e_clock_full();
	uint64_t dx  = E_REG_IC_READ40_KEY(e, DX_TIME) & ~0x1FFull;
	uint64_t at  = e_clock_forward(now, dx);

	/* UM 4.2 and 7.2.17: a turn-on time already gone by is not an
	 * error the chip acts on. It waits for the counter to come round
	 * to it, "almost a whole clock count period", and HPDWARN is
	 * how the host is told, so that it can "take recovery measures"
	 * if it wants to. Taking them is the host's move, not the
	 * model's, and this driver's move is TRXOFF.
	 *
	 * So nothing is refused here and nothing is latched; the receive
	 * is armed on whichever lap the counter reaches DX_TIME, and
	 * e_status_derived_locked() answers HPDWARN from the distance to it.
	 */
	E_SET_STATE(e, RX_WAIT);
	e_deadline_arm_locked(e, E_DEADLINE_RX, at, 0);
	EMU_DEBUG("rx_start: delayed to 0x%010" PRIx64 " (in %" PRIu64
		  " ticks)", dx, at - now);
	e_unlock(e);
	return 0;
    }

    // Mark as RX state
    E_SET_STATE(e, RX);
    e_rx_arm_timeouts_locked(e, e_clock_full());

    e_unlock(e);

    return e_rx_engage(e);
}

/* A delayed receive has come due. */
void e_deadline_fire_rx(struct dw1000_emulation *e, uint64_t seq) {
    E_ASSERT_UNLOCKED(e);
    e_lock(e);
    if (!E_IS_STATE(e, RX_WAIT) ||
	!e_deadline_current_locked(e, E_DEADLINE_RX, seq)) {
	// Cancelled between the deadline expiring and this running.
	EMU_DEBUG("rx: delayed receive no longer current, dropped");
	e_unlock(e);
	return;
    }
    /* The timeouts count from DX_TIME, the instant the chip turns the
     * receiver on (UM 7.2.40.9), which the slot still holds: taking a
     * deadline clears only its flag. The deadline thread runs some time
     * after it, and counting from then would lengthen the first period.
     */
    E_SET_STATE(e, RX);
    e_rx_arm_timeouts_locked(e, e->deadline[E_DEADLINE_RX].at);
    e_unlock(e);

    e_rx_engage(e);
}

/* A receive timeout has expired: raise its bit and stop receiving.
 *
 * UM 7.2.14: the timeout "disables the receiver", and the receiver will
 * not re-enable by itself afterwards whatever the double buffer and
 * auto-re-enable settings say.
 */
void e_deadline_fire_rxto(struct dw1000_emulation *e, uint64_t seq,
			  uint64_t flag) {
    E_ASSERT_UNLOCKED(e);
    bool edge;

    e_lock(e);
    /* The state check alone is not enough here. A receiver that was
     * turned off and straight back on is in state RX either way, and
     * this timeout belongs to the session that was cancelled: firing
     * it would end the new one early, and leave the new session's own
     * timeout to expire later into nothing.
     */
    if (!E_IS_STATE(e, RX) ||
	!e_deadline_current_locked(e, E_DEADLINE_RXTO, seq)) {
	EMU_DEBUG("rx: timeout no longer current, dropped");
	e_unlock(e);
	return;
    }

    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
    sys_status |= (uint32_t)flag;
    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);

    EMU_DEBUG("rx: timeout reached (%s)",
	      (flag == DW1000_FLG_SYS_STATUS_RXPTO) ? "RXPTO" : "RXRFTO");

    E_SET_STATE(e, IDLE);
    edge = e_irq_update_locked(e);
    e_unlock(e);

    if (edge) e_irq_fire(e);
}


/* An LDE run has finished: the frame gets its timestamp, LDEDONE, and
 * the IC pointer.
 *
 * Only reached for a frame whose receive plan gave it a non-zero
 * lde_delay. UM 7.2.17 and table 7 put LDEDONE in the swinging
 * set, so it goes into the IC's set and into the chip's own record of
 * its last reception, beside the bits RSVC_RX already wrote there; UM
 * 4.3.2 moves ICRBP for a frame with a good CRC, which is what the
 * advance below is.
 *
 * A TRXOFF between the two phases disarms this deadline
 * (e_deadline_disarm_all_locked()) and nothing here runs: no LDEDONE, RX_TIME
 * left holding the previous frame's stamp, ICRBP where it was. That is
 * the cut.
 */
/* The receive diagnostics the model writes where it writes RX_TIME:
 * FP_INDEX and FP_AMPL1, the rest of that register, and RX_FQUAL. Both
 * double buffered, so into the IC's set. */
static void e_rx_write_diag(struct dw1000_emulation *e,
			    const struct dw1000_emulation_rx_diagnostics *d) {
    E_REG_IC_WRITE16_KEY(e, d->fp_index,  RX_TIME,  RX_TIME_FP_INDEX);
    E_REG_IC_WRITE16_KEY(e, d->fp_ampl1,  RX_TIME,  RX_TIME_FP_AMPL1);
    E_REG_IC_WRITE16_KEY(e, d->std_noise, RX_FQUAL, RX_FQUAL_STD_NOISE);
    E_REG_IC_WRITE16_KEY(e, d->fp_ampl2,  RX_FQUAL, RX_FQUAL_FP_AMPL2);
    E_REG_IC_WRITE16_KEY(e, d->fp_ampl3,  RX_FQUAL, RX_FQUAL_FP_AMPL3);
    E_REG_IC_WRITE16_KEY(e, d->cir_pwr,   RX_FQUAL, RX_FQUAL_CIR_PWR);
}

/* The receive-timing registers of one reception: RX_TTCKI and RX_TTCKO
 * (fake values, the model has no clock tracking), RX_TIME's stamp and
 * raw stamp, and the diagnostics. Shared by the reception that
 * completes at once and by the LDE phase. */
static void e_rx_write_timing(struct dw1000_emulation *e, uint64_t stamp,
			      uint64_t rawst,
			      const struct dw1000_emulation_rx_diagnostics *d) {
    uint32_t rx_ttcki = 0x1000;
    uint64_t rx_ttcko = 0;
    E_REG_IC_WRITE32_KEY(e, rx_ttcki, RX_TTCKI);
    E_REG_IC_WRITE40_KEY(e, rx_ttcko, RX_TTCKO);
    E_REG_IC_WRITE40_KEY(e, stamp, RX_TIME, RX_TIME_RX_STAMP);
    E_REG_IC_WRITE40_KEY(e, rawst, RX_TIME, RX_TIME_RX_RAWST);
    e_rx_write_diag(e, d);
}

static bool e_lde_complete(struct dw1000_emulation *e) {
    bool edge;

    e->lde_seq = 0;
    e_rx_write_timing(e, e->lde_rx_stamp, e->lde_rx_rawst, &e->lde_rx_diag);

    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_LDEDONE);
    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);
    e->rx_live |= DW1000_FLG_SYS_STATUS_LDEDONE;

    EMU_DEBUG("lde: run finished (stamp=0x%010" PRIx64 ")", e->lde_rx_stamp);

    edge = e_irq_update_locked(e);
    if (e->lde_crc_ok)
	e_dblbuff_advance_ic_locked(e);

    return edge;
}

void e_deadline_fire_lde(struct dw1000_emulation *e, uint64_t seq) {
    E_ASSERT_UNLOCKED(e);
    bool edge;

    e_lock(e);
    if (!e_deadline_current_locked(e, E_DEADLINE_LDE, seq)) {
	EMU_DEBUG("lde: run no longer current, dropped");
	e_unlock(e);
	return;
    }

    edge = e_lde_complete(e);
    e_unlock(e);

    if (edge) e_irq_fire(e);
}


/* Whether a frame's LDE phase is still to complete, armed or taken by
 * the deadline thread and not yet written. The mutex must be held.
 */
static bool e_rx_lde_pending_locked(const struct dw1000_emulation *e) {
    return (e->lde_seq != 0) &&
	   (e->deadline[E_DEADLINE_LDE].seq == e->lde_seq);
}

/* The RX case of rsvc_uwb_handler(), with the model's mutex held.
 * Returns false when the frame ends early: lost to a receiver that
 * is not on, *edge left alone, or failed in its header or overrun,
 * *edge set. *taken is set when a good frame is to move the IC on.
 */
bool e_rx_arrival_locked(struct dw1000_emulation *e,
			 struct dw1000_driver_iopkt *iopkt, size_t iopktlen,
			 bool *edge, bool *taken) {
    E_ASSERT_LOCKED(e);
    // Frame length
    int framelen = iopktlen - offsetof(struct dw1000_driver_iopkt,rx.frame);
    DW1000_ASSERT((framelen >= 2) && (framelen <= DW1000_LEN_RX_BUFFER),
		  "frame length was checked on arrival");
    
    // Ranging
    bool ranging = iopkt->rx.flags & DW1000_RSVC_FLG_RANGING;

    /* Compute the FCS and compare it with the two bytes the frame
     * carries. Read through memcpy: `frame` is a member of a packed
     * struct at an offset that is not a multiple of two, so casting
     * into it is an unaligned access, undefined and a fault on the
     * architectures that trap it.
     */
    uint16_t crc = e_crc16_ccitt(iopkt->rx.frame, framelen - 2);
    uint16_t fcs;
    memcpy(&fcs, &iopkt->rx.frame[framelen - 2], sizeof(fcs));
    bool crc_ok = crc == dw1000_le16_to_cpu(fcs);
    
    // Debug info
    EMU_DEBUG("RSVC INT <RX_DONE>"
	      " (frame-size=%d, crc=%s, state=%s)",
	      framelen, crc_ok ? "OK" : "KO", E_GET_STATE_STR(e));

    // State check
    if (! E_IS_STATE(e, RX)) {
	EMU_WARNING("packet lost (receiver not enabled: %s)",
		    E_GET_STATE_STR(e));
	return false;
    }

    /* A frame arriving while the previous one's LDE phase is pending,
     * which only a receive plan whose lde_delay is longer than the gap
     * between frames brings about. Writing it would overwrite that
     * frame in the buffer it has not yet left and replace its run, and
     * UM 4.3.5 raises RXOVRR only with both buffers held; what the chip
     * does is not documented. So the frame is dropped, its plan taken as
     * any frame takes one, and the first completes untouched.
     */
    if (e_rx_lde_pending_locked(e)) {
	(void)e_rx_plan_take_locked(e);
	EMU_WARNING("frame dropped: the previous frame's LDE phase is"
		    " still pending (a receive plan's lde_delay longer"
		    " than the gap between frames)");
	return false;
    }

    /* UM 7.2.14(b): a frame arriving stops the frame wait timeout
     * counter, so RXRFTO will not be set. Same for the preamble
     * timeout, which UM 7.2.40.9 ends at preamble detection.
     */
    e_deadline_disarm_locked(e, E_DEADLINE_RXTO);

    /* The frame's receive plan, taken here, once: everything below
     * that the frame reports, and its LDE phase, comes from it. A
     * frame lost to a receiver that is off takes none.
     */
    const struct e_rx_plan *plan = e_rx_plan_take_locked(e);

    /* Asked for by the plan's phy_fail: this one ends in the PHY
     * header.
     *
     * UM 4.3.3 and 7.2.17: the preamble was found, the SFD was found
     * and the PHY header was decoded and rejected, so RXPRD, RXSFDD
     * and RXPHD stand beside RXPHE and nothing past the header ever
     * happened -- no LDE run, no RXDFR, no RXFCG, and no RXFCE
     * either, the FCS of a frame whose length and rate were never
     * read being nothing the chip can check.
     *
     * Nothing is written to the receive registers and ICRBP does not
     * move (UM 4.3.2 moves it for "a new frame with good CRC" and
     * nothing else), so the buffer keeps what it held. The overrun of
     * UM 4.3.5 is below rather than above this for the same reason: a
     * frame that fails in its header never asks for a buffer.
     *
     * All four bits are outside the swinging set of UM table 7 -- the
     * passthrough mask (reg.c) carries them -- so they land in both
     * register sets and a host reads RXPHE whichever buffer it is on.
     * That is the point of phy_fail: it puts a receive error in the
     * same status word as a good frame's RXFCG, which no error the
     * model raises on its own can do, RXFCE being part of the very
     * set RXFCG swings with.
     */
    if (plan->phy_fail) {
	EMU_WARNING("frame failed in its PHY header on request (RXPHE)");

	uint32_t phe_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
	DW1000_SET_FLG(phe_status, SYS_STATUS_RXPRD);
	DW1000_SET_FLG(phe_status, SYS_STATUS_RXSFDD);
	DW1000_SET_FLG(phe_status, SYS_STATUS_RXPHD);
	DW1000_SET_FLG(phe_status, SYS_STATUS_RXPHE);
	E_REG_IC_WRITE32_KEY(e, phe_status, SYS_STATUS);

	/* UM 7.2.6: RXAUTR re-enables the receiver after a reception
	 * failure in both buffering modes, and this is a failure.
	 * Without it the chip goes idle and waits for the host.
	 */
	if (e_rx_auto_reenable(e, false)) {
	    e_rx_arm_timeouts_locked(e, e_clock_full());
	} else {
	    E_SET_STATE(e, IDLE);
	}

	*edge = e_irq_update_locked(e);
	return false;
    }

    /* Overrun. UM 4.3.5: the IC has filled one buffer, moved to the
     * other and filled that too, and come back to a buffer the host
     * has still not released with HRBPT. The frame in progress is
     * abandoned ("the frame reception in progress will be aborted"),
     * ICRBP does not move, and RXOVRR stands until the host
     * issues HRBPT.
     */
    if (e->dblbuff && (e->pending >= 2)) {
	uint32_t ovrr = E_REG_IC_READ32_KEY(e, SYS_STATUS);
	DW1000_SET_FLG(ovrr, SYS_STATUS_RXOVRR);
	E_REG_IC_WRITE32_KEY(e, ovrr, SYS_STATUS);

	EMU_WARNING("receiver overrun: both buffers hold a frame the"
		    " host has not read out");

	/* UM 4.3.5: "assuming RX auto-re-enable is enabled (by
	 * RXAUTR) the receiver will begin looking for preamble
	 * again".
	 */
	if (e_rx_auto_reenable(e, false)) {
	    e_rx_arm_timeouts_locked(e, e_clock_full());
	} else {
	    E_SET_STATE(e, IDLE);
	}

	*edge = e_irq_update_locked(e);
	return false;
    }
    
    // Not handled: AFFREJ AAT RXOVRR RXRSCS RXPREJ
    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_RXPRD);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_RXPTO);   // Not emulated
    DW1000_SET_FLG(sys_status, SYS_STATUS_RXSFDD);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_RXSFDTO); // Not emulated
    DW1000_CLR_FLG(sys_status, SYS_STATUS_LDEERR);
    DW1000_SET_FLG(sys_status, SYS_STATUS_RXPHD);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_RXPHE);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_RXRFSL);
    DW1000_SET_FLG(sys_status, SYS_STATUS_RXDFR);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_RXRFTO);  // Not emulated

    // Antenna delay
    uint16_t antenna_delay = E_REG_IC_READ16_KEY(e, LDE_IF, LDE_RXANTD);

    // Reception time
    // (adjusted to take into account antenna delay)
    uint64_t rx_stamp = dw1000_le64_to_cpu(iopkt->rx.timestamp);

    // Raw transmission time
    // (which is on a 512-tick boudary)
    // => building a fake one 
    uint64_t rx_rawst = DW1000_CLOCK_ROUNDUP(rx_stamp + antenna_delay);

    // Update RX_FINFO
    // RXPACC is the plan's
    // Not supported: RXPSR, RXBR, RXNSPL
    uint32_t rx_finfo = 0;
    DW1000_SET_VAL(rx_finfo, RX_FINFO_RXFLE_RXFLEN, framelen);
    DW1000_SET_VAL(rx_finfo, RX_FINFO_RXPACC, (uint32_t)plan->diag.rxpacc);
    if (ranging) { DW1000_SET_FLG(rx_finfo, RX_FINFO_RNG); }
    else         { DW1000_CLR_FLG(rx_finfo, RX_FINFO_RNG); }
    E_REG_IC_WRITE32_KEY(e, rx_finfo, RX_FINFO);

    // Update DRX_CAR_INT, the plan's value: the carrier recovery has
    // converged once the frame is demodulated, so it is written with
    // the frame and not with the LDE run. One live instance, not in
    // the swinging set (UM table 7), so the next frame overwrites it.
    uint32_t car_int = (uint32_t)plan->car_int & DW1000_MSK_DRX_CAR_INT;
    uint8_t  car_int_b[DW1000_LEN_DRX_CAR_INT] = {
	(uint8_t)car_int, (uint8_t)(car_int >> 8), (uint8_t)(car_int >> 16)
    };
    E_REG_IC_WRITE_KEY(e, car_int_b, sizeof(car_int_b),
		       DRX_CONF, DRX_CAR_INT);
    // Update DRX_RXPACC_NOSAT, the plan's value, likewise: one live
    // instance, outside the swinging set.
    E_REG_IC_WRITE16_KEY(e, plan->diag.rxpacc_nosat,
			 DRX_CONF, DRX_RXPACC_NOSAT);

    // Update RX_BUFFER
    memcpy(E_REG_DATA_KEY(e, RX_BUFFER), iopkt->rx.frame, framelen);

    /* The accumulator, the plan's CIR, zeros without the test hooks.
     * One memory, outside the swinging set of UM table 7, so the next
     * frame overwrites it whichever buffer the host is on.
     */
#if defined(DW1000_EMULATION_TEST_HOOKS)
    memcpy(e->reg_ACC_MEM, plan->acc, sizeof(e->reg_ACC_MEM));
#else
    memset(e->reg_ACC_MEM, 0, sizeof(e->reg_ACC_MEM));
#endif

    // Check CRC
    if (crc_ok) {
	DW1000_SET_FLG(sys_status, SYS_STATUS_RXFCG);
	DW1000_CLR_FLG(sys_status, SYS_STATUS_RXFCE);
    } else {
	DW1000_CLR_FLG(sys_status, SYS_STATUS_RXFCG);
	DW1000_SET_FLG(sys_status, SYS_STATUS_RXFCE);
    }
	
    /* The LDE run. UM 7.2.17 has LDEDONE say "LDE processing done"
     * and UM table 7 swings it with RXDFR, RXFCG and RXFCE; the LDE
     * is what writes RX_TIME, and UM 4.3.2 moves ICRBP for a frame
     * with a good CRC. With the plan's lde_delay 0 all of that happens
     * here. Otherwise the run is a phase of its own: the
     * frame is in, its payload and RX_FINFO are written and the
     * status says so, but LDEDONE stays clear, RX_TIME keeps what it
     * held for the previous frame into this buffer, and ICRBP does
     * not move until E_DEADLINE_LDE fires. A TRXOFF meanwhile
     * disarms that deadline like every other and none of it ever
     * happens, which is the cut of DW1000.md, "A TRXOFF between
     * RXFCG and LDEDONE leaves the frame without its timestamp, and
     * the IC pointer where it was".
     *
     * With LDERUNE clear (UM 7.2.50.2) there is no run at all, and
     * so no LDEDONE: the bench reads RXFCG and the three detect bits
     * with LDEDONE clear on every good frame of such a node. Nothing
     * else is known of what the chip leaves in RX_TIME then, so the
     * registers are written as for a run, except RX_STAMP, FP_INDEX
     * and FP_AMPL1, which read 0 as the bench measured (DW1000.md,
     * "With LDERUNE clear a good frame has no timestamp"), whatever
     * the plan's diagnostics hold. A good frame
     * moves ICRBP at once, as UM 4.3.2 says it does: with no run to
     * wait for, no phase is armed.
     */
    const bool lde_run =
	(E_REG_IC_READ32_KEY(e, PMSC, PMSC_CTRL1) &
	 DW1000_FLG_PMSC_CTRL1_LDERUNE) != 0;
    if (!lde_run || (plan->lde_delay == 0)) {
	if (lde_run)
	    DW1000_SET_FLG(sys_status, SYS_STATUS_LDEDONE);
	else
	    DW1000_CLR_FLG(sys_status, SYS_STATUS_LDEDONE);
	struct dw1000_emulation_rx_diagnostics diag = plan->diag;
	uint64_t stamp = rx_stamp;
	if (!lde_run) {
	    stamp         = 0;
	    diag.fp_index = 0;
	    diag.fp_ampl1 = 0;
	}
	e_rx_write_timing(e, stamp, rx_rawst, &diag);
    } else {
	DW1000_CLR_FLG(sys_status, SYS_STATUS_LDEDONE);
	e->lde_rx_stamp = rx_stamp;
	e->lde_rx_rawst = rx_rawst;
	e->lde_rx_diag  = plan->diag;
	e->lde_crc_ok   = crc_ok;
	e_deadline_arm_locked(e, E_DEADLINE_LDE,
			      e_clock_full() + plan->lde_delay, 0);
	e->lde_seq = e->deadline[E_DEADLINE_LDE].seq;
    }

    // Write status
    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);

    /* The same swinging bits, kept as the chip's own record of this
     * reception: with the two pointers on one buffer that record is
     * what a host reads, and not the set it is on. Set here, where
     * the reception completes, and undone by the next receiver
     * enable, the RXAUTR one below included.
     */
    e_rx_live_set_locked(e, sys_status);

    EMU_DEBUG("RSVC INT <RX_DONE> commited to registers");

    /* Only a good frame moves the IC on to the other buffer, and it
     * does so after the interrupt has been worked out below. With an
     * LDE phase outstanding the move belongs to that phase, not here.
     */
    *taken = crc_ok && (!lde_run || (plan->lde_delay == 0));

    /* UM 5.3.2: with RXAUTR the receiver turns itself back on for
     * the next frame, and UM 7.2.14 restarts the frame wait
     * countdown with it. Otherwise the chip goes idle and waits for
     * the host.
     */
    if (e_rx_auto_reenable(e, crc_ok)) {
	e_rx_arm_timeouts_locked(e, e_clock_full());
    } else {
	E_SET_STATE(e, IDLE);
    }

    return true;
}
