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

#include "model.h"


/*-- The double receive buffer -----------------------------------------*/

/* Publish the two buffer pointers into SYS_STATUS.
 *
 * HSRBP and ICRBP are bits 30 and 31, which the passthrough mask puts
 * outside the swinging part of SYS_STATUS, so one write reaches both
 * sets and a host reads the same answer whichever set it is on.
 */
void e_dblbuff_publish_locked(struct emu_core *c) {
    uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);

    if (c->rbp_host) DW1000_SET_FLG(sys_status, SYS_STATUS_HSRBP);
    else             DW1000_CLR_FLG(sys_status, SYS_STATUS_HSRBP);
    if (c->rbp_ic)   DW1000_SET_FLG(sys_status, SYS_STATUS_ICRBP);
    else             DW1000_CLR_FLG(sys_status, SYS_STATUS_ICRBP);

    E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);
}

/* The HRBPT command: the host is done with the buffer it holds.
 *
 * UM 4.3.2: "Every time the HRBPT command is issued the HSRBP status bit
 * will toggle", and UM 4.3.5: "The overrun condition and the RXOVRR
 * status bit will be cleared as soon as the host issues the HRBPT
 * command."
 */
void e_dblbuff_toggle_host_locked(struct emu_core *c) {
    c->rbp_host = !c->rbp_host;
    if (c->pending > 0)
	c->pending--;

    uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_RXOVRR);
    E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);

    e_dblbuff_publish_locked(c);
    EMU_DEBUG("dblbuff: HRBPT, host now on set %d (ic %d, %u pending)",
	      c->rbp_host, c->rbp_ic, c->pending);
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
static bool e_rx_auto_reenable(struct emu_core *c, bool good) {
    uint32_t sys_cfg = E_REG_IC_READ32_KEY(c, SYS_CFG);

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
     * here: e_fire_rxto() takes RXRFTO to idle without asking.
     */
    return c->dblbuff ? true : !good;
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
void e_dblbuff_advance_ic_locked(struct emu_core *c) {
    if (!c->dblbuff)
	return;

    c->rbp_ic = !c->rbp_ic;
    c->pending++;
    e_dblbuff_publish_locked(c);
    EMU_DEBUG("dblbuff: frame taken, ic now on set %d (host %d, %u pending)",
	      c->rbp_ic, c->rbp_host, c->pending);
}

/* A send command (TXSTRT): Errata 1.4 3.2 (RX-1), p. 7.
 *
 * "The 129th octet (i.e. buffer offset index[128]) of the second RX
 * buffer (i.e. the one accessed when HSRBP = 1) gets corrupted when the
 * user writes TX data at offsets greater than index 127, and issues a TX
 * send command, before reading the received frame." Gated on all three:
 * double buffering, a write past TX index 127 since the last send
 * command (tx_past_127), and the frame the IC wrote into set 1 not read
 * by the host since (rx1_unread). The errata gives no value: the model
 * inverts the octet, once per frame (rx1_unread is spent), so that it is
 * no longer the frame's. Every send command spends tx_past_127, whether
 * the start is then taken or dropped.
 */
void e_rx1_send_locked(struct emu_core *c) {
    const bool past = c->tx_past_127;

    c->tx_past_127 = false;
    if (!past || !c->dblbuff || !c->rx1_unread)
	return;

    c->rx1_unread = false;
    E_REG_KEY(c, RX_BUFFER)->data[1][128] ^= 0xff;
    EMU_WARNING("errata RX-1: RX_BUFFER octet 128 of the second buffer"
		" corrupted by a send after a TX write past index 127");
}

/* An overrun has corrupted the frames both buffers hold.
 *
 * UM 4.3.5 (p. 39): "The overrun condition results in the corruption of
 * the good frames previously received. The RX_FINFO, RX_TIME and
 * RX_FQUAL registers are affected." Also UM 7.2.18 (p. 93) for RX_FINFO.
 * The manual names the three registers, both buffers, and no value: the
 * model writes every bit of the three to 1 in both sets, a value no
 * frame of the model's carries (RX_FINFO's RXPSR and RXNSPL are 0 for
 * every one), so that a read tells the frame is no longer there. It
 * claims nothing more: RX_BUFFER, which the manual does not name, is
 * left, and so are the status bits and the pointers.
 */
void e_dblbuff_corrupt_locked(struct emu_core *c) {
    static const int corrupted[] = {
	DW1000_REG_RX_FINFO, DW1000_REG_RX_TIME, DW1000_REG_RX_FQUAL,
    };

    for (size_t i = 0 ; i < sizeof(corrupted)/sizeof(corrupted[0]) ; i++) {
	struct e_register *r = E_REG(c, corrupted[i]);
	memset(r->data[0], 0xff, r->size);
	memset(r->data[1], 0xff, r->size);
    }
    EMU_DEBUG("dblbuff: overrun, RX_FINFO, RX_TIME, RX_FQUAL corrupted"
	      " in both sets");
}


/* The plan of the frame arriving now: the queue's head, taken off it, or
 * the default. The plan is read before the core is let go of: a popped
 * slot is free for the next dw1000_emulation_rx_next().
 */
static const struct e_rx_plan *
e_rx_plan_take_locked(struct emu_core *c) {
    if (c->rx_queue_len == 0)
	return &c->rx_default;

    const struct e_rx_plan *plan = &c->rx_queue[c->rx_queue_head];
    c->rx_queue_head = (c->rx_queue_head + 1) % E_RX_QUEUE_MAX;
    c->rx_queue_len--;
    return plan;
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
static uint64_t e_ticks_per_psym(struct emu_core *c) {
    uint32_t chan_ctrl = E_REG_IC_READ32_KEY(c, CHAN_CTRL);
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
 * both stop the reception, so a single slot holds them.
 */
void e_rx_arm_timeouts_locked(struct emu_core *c, uint64_t from_full) {
    c->rx_on_at = from_full;

    /* Every receiver turn-on passes through here, and only a turn-on
     * does: the host's RXENAB, a delayed receive coming due, the
     * WAIT4RESP receiver at the end of a send, and the three RXAUTR
     * re-enables. So this is where the chip's flags of the last
     * reception go: "The next receiver enable resets them" (DW1000.md,
     * "With the buffer pointers aligned, the swinging status bits are
     * the chip's flags, not the buffer's"), and the swinging bits left
     * in the buffer the enable is into (e_status_enable_set_locked()).
     */
    e_rx_live_clear_locked(c);
    e_status_enable_set_locked(c);

    /* AFFREJ "is also automatically cleared by the next receiver enable,
     * including those caused by the RXAUTR auto-re-enable" (UM 7.2.17,
     * p. 91), and so is AAT, in the same words (UM 7.2.17, p. 86). */
    uint32_t enable_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
    if (enable_status & (DW1000_FLG_SYS_STATUS_AFFREJ |
			 DW1000_FLG_SYS_STATUS_AAT)) {
	DW1000_CLR_FLG(enable_status, SYS_STATUS_AFFREJ);
	DW1000_CLR_FLG(enable_status, SYS_STATUS_AAT);
	E_REG_IC_WRITE32_KEY(c, enable_status, SYS_STATUS);
    }

    /* Not WAIT4RESP's receiver, unless its turn-on says so after this
     * (e_rx_w4r_on_locked()). */
    c->rx_w4r = false;

    uint32_t sys_cfg  = E_REG_IC_READ32_KEY(c, SYS_CFG);
    uint16_t pretoc   = E_REG_IC_READ16_KEY(c, DRX_CONF, DRX_PRETOC);
    uint16_t fwto     = E_REG_IC_READ16_KEY(c, RX_FWTO);

    bool     have     = false;
    uint64_t at       = 0;
    uint64_t flag     = 0;

    // Preamble detection timeout: a programmed zero disables it.
    if (pretoc != 0) {
	uint32_t tune2 = E_REG_IC_READ32_KEY(c, DRX_CONF, DRX_TUNE2);
	uint64_t span  = (uint64_t)(pretoc + 1u)
	               * e_pac_symbols(tune2)
	               * e_ticks_per_psym(c);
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
	e_deadline_arm_locked(c, E_DEADLINE_RXTO, at, flag);
    } else {
	e_deadline_disarm_locked(c, E_DEADLINE_RXTO);
    }
}


/*-- Receiver enable ---------------------------------------------------*/

/* The receiver is on the air: queue the RX_CONFIG that tells the medium
 * (struct emu_out), for e_out_send() to send once the hold is over. The
 * caller has already moved the state.
 */
static void e_rx_queue_on_locked(struct emu_core *c) {
    EMU_DEBUG("rx_start: requesting rx start (queueing RX_CONFIG)");
    c->out.rx_on++;
}

/* RXENAB, in the hold of the SYS_CTRL write that carries it. */
void e_rx_enable_locked(struct emu_core *c, emu_time_t now) {
    EMU_DEBUG("rx_start: enter (state=%s)", E_GET_STATE_STR(c));

    // Auto-clear RX enable flag as command taken into account
    uint32_t sys_ctrl  = E_REG_IC_READ32_KEY(c, SYS_CTRL);
    bool     delayed   = DW1000_GET_FLG(sys_ctrl, SYS_CTRL_RXDLYE);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_RXENAB);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_RXDLYE);
    E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);

    /* Asked for by dw1000_emulation_drop_next_rx_enable(): the enable
     * is taken and nothing happens, the receiver left as it was.
     */
    if (c->drop_next_rx_enable) {
	c->drop_next_rx_enable = false;
	EMU_WARNING("receiver enable dropped on request");
	return;
    }

    /* Sanity check.
     *
     * Not "the model is idle": with RXAUTR the receiver puts itself back
     * on after every frame (UM 5.3.2), so a host that enables it again
     * (which dw1000_rx_start() does on each call) finds it already
     * on, and the chip takes that in its stride. What is not allowed is
     * enabling the receiver on top of a transmission.
     */
    DW1000_ASSERT(! E_IS_STATE(c, TX) && ! E_IS_STATE(c, TX_WAIT),
		  "receiver not enabled during a transmission");
    DW1000_ASSERT(! DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TXSTRT),
		  "receiver enabled with no transmit pending");

    /* The enable has the receiver begin "hunting for the preamble
     * sequence" (UM 7.2.14): a frame in progress is cut. */
    e_rx_phase_cut_locked(c);


    if (delayed) {
	/* UM 4.2: the chip stays idle until SYS_TIME reaches DX_TIME and
	 * only then turns the receiver on, which is also the moment the
	 * receive timeouts start counting (UM 7.2.40.9).
	 */
	uint64_t dx  = E_REG_IC_READ40_KEY(c, DX_TIME) & ~0x1FFull;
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
	E_SET_STATE(c, RX_WAIT, now);
	e_deadline_arm_locked(c, E_DEADLINE_RX, at, 0);
	EMU_DEBUG("rx_start: delayed to 0x%010" PRIx64 " (in %" PRIu64
		  " ticks)", dx, at - now);
	return;
    }

    // Mark as RX state
    E_SET_STATE(c, RX, now);
    e_status_host_enable_locked(c);
    e_rx_arm_timeouts_locked(c, now);
    e_rx_queue_on_locked(c);
}

/* WAIT4RESP's receiver comes on, at @p at: UM 7.2.15, "The WAIT4RESP bit
 * will clear at the time when DW1000 enables the receiver". A turn-on
 * like any other, so the timeouts count from it (UM 7.2.14: "each time
 * the receiver is enabled"). The model's own turn-on: no RX_CONFIG, as
 * for an RXAUTR re-enable.
 */
void e_rx_w4r_on_locked(struct emu_core *c, uint64_t at) {
    uint32_t sys_ctrl = E_REG_IC_READ32_KEY(c, SYS_CTRL);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_WAIT4RESP);
    E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);

    E_SET_STATE(c, RX, at);
    e_rx_arm_timeouts_locked(c, at);
    c->rx_w4r = true;
}

/* A delayed receive has come due. */
void e_fire_rx(struct emu_core *c, emu_time_t now,
	       emu_time_t at, uint64_t arg) {
    (void)now;

    if (!E_IS_STATE(c, RX_WAIT)) {
	EMU_DEBUG("rx: delayed receive no longer current, dropped");
	return;
    }
    /* WAIT4RESP's receiver, W4R_TIM after the send (e_tx_done_locked()). */
    if (arg == E_RX_ARG_W4R) {
	e_rx_w4r_on_locked(c, at);
	return;
    }
    /* The timeouts count from DX_TIME, the instant the chip turns the
     * receiver on (UM 7.2.40.9), which is @p at. The deadline thread
     * runs some time after it, and counting from then would lengthen
     * the first period.
     */
    E_SET_STATE(c, RX, now);
    e_status_host_enable_locked(c);
    e_rx_arm_timeouts_locked(c, at);
    e_rx_queue_on_locked(c);
}

/* A receive timeout has expired: raise its bit and stop receiving.
 *
 * RXRFTO: UM 7.2.14, the timeout "disables the receiver", and UM 7.2.6
 * (p. 73) excepts "a frame wait timeout" from RXAUTR's re-enable in
 * both buffer modes, so the chip goes idle whatever RXAUTR says.
 *
 * RXPTO: UM 4.1.5 (p. 34) lists it among the "events indicating
 * failure", and UM 7.2.6 (p. 73) has RXAUTR re-enable the receiver
 * after a reception failure in both buffer modes: with RXAUTR set the
 * receiver hunts for preamble again, its timeouts counting afresh from
 * the expiry; without it the chip goes idle.
 */
void e_fire_rxto(struct emu_core *c, emu_time_t now,
		 emu_time_t at, uint64_t flag) {
    if (!E_IS_STATE(c, RX)) {
	EMU_DEBUG("rx: timeout no longer current, dropped");
	return;
    }

    uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
    sys_status |= (uint32_t)flag;
    E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);

    EMU_DEBUG("rx: timeout reached (%s)",
	      (flag == DW1000_FLG_SYS_STATUS_RXPTO) ? "RXPTO" : "RXRFTO");

    /* RXRFTO "disables the receiver" (UM 7.2.14(a)): a frame in
     * progress is cut. */
    e_rx_phase_cut_locked(c);

    if ((flag == DW1000_FLG_SYS_STATUS_RXPTO) &&
	e_rx_auto_reenable(c, false)) {
	e_rx_arm_timeouts_locked(c, at);
    } else {
	E_SET_STATE(c, IDLE, now);
    }
    e_irq_update_locked(c, now);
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
static void e_rx_write_diag(struct emu_core *c,
			    const struct dw1000_emulation_rx_diagnostics *d) {
    E_REG_IC_WRITE16_KEY(c, d->fp_index,  RX_TIME,  RX_TIME_FP_INDEX);
    E_REG_IC_WRITE16_KEY(c, d->fp_ampl1,  RX_TIME,  RX_TIME_FP_AMPL1);
    E_REG_IC_WRITE16_KEY(c, d->std_noise, RX_FQUAL, RX_FQUAL_STD_NOISE);
    E_REG_IC_WRITE16_KEY(c, d->fp_ampl2,  RX_FQUAL, RX_FQUAL_FP_AMPL2);
    E_REG_IC_WRITE16_KEY(c, d->fp_ampl3,  RX_FQUAL, RX_FQUAL_FP_AMPL3);
    E_REG_IC_WRITE16_KEY(c, d->cir_pwr,   RX_FQUAL, RX_FQUAL_CIR_PWR);
}

/* The receive-timing registers of one reception: RX_TTCKI and RX_TTCKO
 * (RX_TTCKI a constant and RXTOFS the plan's, the model has no clock
 * tracking), RX_TIME's stamp and
 * raw stamp, and the diagnostics. Shared by the reception that
 * completes at once and by the LDE phase. */
static void e_rx_write_timing(struct emu_core *c, uint64_t stamp,
			      uint64_t rawst,
			      const struct dw1000_emulation_rx_diagnostics *d) {
    uint32_t rx_ttcki = 0x1000;
    uint64_t rx_ttcko = (uint32_t)d->rxtofs & DW1000_MSK_RX_TTCKO_RXTOFS;
    E_REG_IC_WRITE32_KEY(c, rx_ttcki, RX_TTCKI);
    E_REG_IC_WRITE40_KEY(c, rx_ttcko, RX_TTCKO);
    E_REG_IC_WRITE40_KEY(c, stamp, RX_TIME, RX_TIME_RX_STAMP);
    E_REG_IC_WRITE40_KEY(c, rawst, RX_TIME, RX_TIME_RX_RAWST);
    e_rx_write_diag(c, d);
}

static void e_lde_complete(struct emu_core *c, emu_time_t now) {
    e_rx_write_timing(c, c->lde_rx_stamp, c->lde_rx_rawst, &c->lde_rx_diag);

    uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_LDEDONE);
    E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);
    c->rx_live |= DW1000_FLG_SYS_STATUS_LDEDONE;

    EMU_DEBUG("lde: run finished (stamp=0x%010" PRIx64 ")", c->lde_rx_stamp);

    e_irq_update_locked(c, now);
    if (c->lde_crc_ok)
	e_dblbuff_advance_ic_locked(c);
}

/* The LDE phase's slot has come due. */
void e_fire_lde(struct emu_core *c, emu_time_t now,
		emu_time_t at, uint64_t arg) {
    (void)at; (void)arg;

    e_lde_complete(c, now);
}


/* Whether a frame's LDE phase is still to complete: its slot is armed,
 * the slot being fired in the hold that disarms it.
 */
static bool e_rx_lde_pending_locked(const struct emu_core *c) {
    return c->deadline[E_DEADLINE_LDE].armed;
}


/*-- Frame filtering ---------------------------------------------------*/

static void e_rx_arm_rfto_locked(struct emu_core *c);

/* The MAC header of a frame as frame filtering reads it: the frame
 * control field (UM 11.2, figure 35) and where each address field sits.
 * A field the addressing modes leave out has offset 0.
 */
struct e_mac_hdr {
    unsigned	type;		/* FC bits 0-2                   */
    bool	ack_req;	/* FC bit 5                      */
    unsigned	version;	/* FC bits 12-13                 */
    unsigned	dst_mode;	/* FC bits 10-11 (UM table 63)   */
    unsigned	src_mode;	/* FC bits 14-15 (UM table 64)   */
    size_t	dst_pan;	/* offsets into the frame        */
    size_t	dst_addr;
    size_t	src_pan;
    size_t	src_addr;
    size_t	len;		/* the header's octets, the
				 * sequence number included      */
};

/* An address field's length for a mode of UM tables 63 and 64: short
 * (2) or extended (8). Mode 1, "Reserved", is taken as no field: what
 * the chip makes of it is not documented. */
static size_t e_mac_addr_len(unsigned mode) {
    return (mode == 2) ? 2 : (mode == 3) ? 8 : 0;
}

/* Lay out the header from the frame control field. UM 11.2.5: with PAN
 * ID compression set and both addresses present, only the destination
 * PAN ID is in the frame; otherwise a PAN ID is present "if and only if
 * the corresponding address is present". The sequence number follows
 * the frame control (UM 11.3).
 */
static void e_mac_hdr_parse(const uint8_t *frame, struct e_mac_hdr *h) {
    const uint16_t fc       = (uint16_t)(frame[0] | (frame[1] << 8));
    const bool     compress = (fc >> 6) & 1;

    *h = (struct e_mac_hdr){
	.type     =  fc        & 0x7,
	.ack_req  = (fc >>  5) & 1,
	.dst_mode = (fc >> 10) & 0x3,
	.version  = (fc >> 12) & 0x3,
	.src_mode = (fc >> 14) & 0x3,
    };

    size_t off = 3;
    const size_t dlen = e_mac_addr_len(h->dst_mode);
    const size_t slen = e_mac_addr_len(h->src_mode);
    if (dlen) {
	h->dst_pan  = off;  off += 2;
	h->dst_addr = off;  off += dlen;
    }
    if (slen) {
	if (!(compress && dlen)) { h->src_pan = off;  off += 2; }
	h->src_addr = off;  off += slen;
    }
    h->len = off;
}

static uint16_t e_get16(const uint8_t *p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

/* Whether frame filtering (FFEN) rejects the frame, and if so after how
 * many of its octets: UM 5.2.2, the decision on "illegal frame control
 * octets is made after the first two octets of data are decoded, and at
 * the end of reception of the address fields ... for the relevant
 * addressing rules". The rules are UM 5.2.1's, in its order; the bits
 * are SYS_CFG's (UM 7.2.6), the addresses PANADR's and EUI's.
 *
 * What the rules do not cover is accepted: a data or MAC command frame
 * with no address at all, a beacon with no source PAN ID. The FCS rule
 * ("The FCS (CRC) must be correct") is RXFCE's, as without filtering
 * (UM 4.3.2 tells "rejected by frame filtering" from "bad CRC"), so a
 * frame that passes the address rules with a bad FCS is not AFFREJ.
 */
static bool e_rx_filter_rejects(struct emu_core *c, const uint8_t *frame,
				size_t len, size_t *at) {
    const uint32_t sys_cfg = E_REG_IC_READ32_KEY(c, SYS_CFG);
    struct e_mac_hdr h;

    if (!DW1000_GET_FLG(sys_cfg, SYS_CFG_FFEN))
	return false;

    *at = 2;

    /* A frame too short for its frame control and an FCS has no header
     * to read. */
    if (len < 2 + 2)
	return true;
    e_mac_hdr_parse(frame, &h);

    /* The frame type must be allowed (UM 5.2.1, FFAB to FFA5). */
    static const uint32_t allow[8] = {
	DW1000_FLG_SYS_CFG_FFAB, DW1000_FLG_SYS_CFG_FFAD,
	DW1000_FLG_SYS_CFG_FFAA, DW1000_FLG_SYS_CFG_FFAM,
	DW1000_FLG_SYS_CFG_FFAR | DW1000_FLG_SYS_CFG_FFA4,
	DW1000_FLG_SYS_CFG_FFAR | DW1000_FLG_SYS_CFG_FFA5,
	DW1000_FLG_SYS_CFG_FFAR, DW1000_FLG_SYS_CFG_FFAR,
    };
    if (!(sys_cfg & allow[h.type]))
	return true;

    /* UM 5.2.1, the NB: the header is interpreted as for types 0 to 3
     * "to determine the size of the received frame and reject it if it
     * is shorter than expected", for every type. Expected: the header
     * and the FCS, the frame's "final two octets" (UM 5.1). */
    if (len < h.len + 2)
	return true;

    /* Types 4 to 7 allowed: "that is the end of the frame filtering". */
    if (h.type >= 4)
	return false;

    /* "The frame version field must be 0x00 or 0x01". */
    if (h.version > 1)
	return true;

    *at = h.len;

    const uint16_t pan_id = E_REG_IC_READ16_KEY(c, PANADR, PANADR_PAN_ID);
    const uint16_t short_addr =
	E_REG_IC_READ16_KEY(c, PANADR, PANADR_SHORT_ADDR);

    /* "The Destination PAN ID if present must" be 0xFFFF or PAN_ID. */
    if (h.dst_pan) {
	const uint16_t pan = e_get16(&frame[h.dst_pan]);
	if ((pan != 0xFFFF) && (pan != pan_id))
	    return true;
    }

    /* "The Destination Address if present must" be the short broadcast,
     * SHORT_ADDR, or (extended) the EUI. */
    if (h.dst_addr && (h.dst_mode == 2)) {
	const uint16_t a = e_get16(&frame[h.dst_addr]);
	if ((a != 0xFFFF) && (a != short_addr))
	    return true;
    } else if (h.dst_addr) {
	if (memcmp(&frame[h.dst_addr], E_REG_DATA_KEY(c, EUI), 8) != 0)
	    return true;
    }

    /* A beacon's source PAN ID must be PAN_ID or 0xFFFF. */
    if ((h.type == 0) && h.src_pan) {
	const uint16_t pan = e_get16(&frame[h.src_pan]);
	if ((pan != 0xFFFF) && (pan != pan_id))
	    return true;
    }

    /* "If only the source address is present, in a data or MAC command
     * frame", accepted only by a coordinator (FFBC) and with a source
     * PAN ID that is PAN_ID. */
    if (((h.type == 1) || (h.type == 3)) && !h.dst_addr && h.src_addr) {
	if (!DW1000_GET_FLG(sys_cfg, SYS_CFG_FFBC) ||
	    (e_get16(&frame[h.src_pan]) != pan_id))
	    return true;
    }

    return false;
}

/* A frame rejected by frame filtering. UM 5.2.2: "the reception is
 * aborted immediately and the rejection is reported by the AFFREJ event
 * bit"; UM 7.2.14 (p. 79): a rejected frame is not a valid frame,
 * "(neither RXDFR or RXFCG are set) so the receiver and the receive
 * frame wait timeout just continues its countdown". So the receiver
 * stays on whatever RXAUTR says, RXRFTO is armed again from the turn-on,
 * the detect bits raised so far stand (the PHY header was decoded: the
 * filter reads the data), and nothing is written: RX_BUFFER, RX_FINFO,
 * the stamps and ICRBP keep what they held (UM 4.3.2: the ICRBP "will
 * not move on and the buffer will be reused"). RXPTO, which the
 * preamble detection stopped, is not armed again: whether the chip
 * restarts it is not documented.
 */
static void e_rx_reject_locked(struct emu_core *c, emu_time_t now) {
    EMU_DEBUG("rx: frame rejected by frame filtering (AFFREJ)");

    uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
    sys_status |= DW1000_FLG_SYS_STATUS_RXPRD  | DW1000_FLG_SYS_STATUS_RXSFDD |
		  DW1000_FLG_SYS_STATUS_RXPHD  | DW1000_FLG_SYS_STATUS_AFFREJ;
    E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);

    e_rx_arm_rfto_locked(c);
    e_irq_update_locked(c, now);
}

/* A frame's end: its PHY header failed (the plan's phy_fail), an
 * overrun, a lone RXDFR, or the frame written to the registers. Reached
 * at the arrival for a frame received at once, at the last phase for one
 * received over its airtime; the receive timeouts already stopped, the
 * plan already taken. Returns false when the frame ends early, IRQS
 * recomputed; *taken is set when a good frame is to move the IC on.
 */
static bool e_rx_complete_locked(struct emu_core *c, emu_time_t now,
				 const struct emu_rx *rx,
				 const struct e_rx_plan *plan, bool *taken) {
    // Frame length, bounded by the receive buffer (checked on arrival)
    int framelen = (int)rx->len;

    // Ranging
    bool ranging = rx->ranging;

    /* Compute the FCS and compare it with the two bytes the frame
     * carries. Read through memcpy: `frame` is a member of a packed
     * struct at an offset that is not a multiple of two, so casting
     * into it is an unaligned access, undefined and a fault on the
     * architectures that trap it.
     */
    uint16_t crc = e_crc16_ccitt(rx->frame, framelen - 2);
    uint16_t fcs;
    memcpy(&fcs, &rx->frame[framelen - 2], sizeof(fcs));
    bool crc_ok = crc == dw1000_le16_to_cpu(fcs);
    
    // Debug info
    EMU_DEBUG("RSVC INT <RX_DONE>"
	      " (frame-size=%d, crc=%s, state=%s)",
	      framelen, crc_ok ? "OK" : "KO", E_GET_STATE_STR(c));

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

	uint32_t phe_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
	DW1000_SET_FLG(phe_status, SYS_STATUS_RXPRD);
	DW1000_SET_FLG(phe_status, SYS_STATUS_RXSFDD);
	DW1000_SET_FLG(phe_status, SYS_STATUS_RXPHD);
	DW1000_SET_FLG(phe_status, SYS_STATUS_RXPHE);
	E_REG_IC_WRITE32_KEY(c, phe_status, SYS_STATUS);

	/* UM 7.2.6: RXAUTR re-enables the receiver after a reception
	 * failure in both buffering modes, and this is a failure.
	 * Without it the chip goes idle and waits for the host.
	 */
	if (e_rx_auto_reenable(c, false)) {
	    e_rx_arm_timeouts_locked(c, now);
	} else {
	    E_SET_STATE(c, IDLE, now);
	}

	e_irq_update_locked(c, now);
	return false;
    }

    /* Overrun. UM 4.3.5: the IC has filled one buffer, moved to the
     * other and filled that too, and come back to a buffer the host
     * has still not released with HRBPT. The frame in progress is
     * abandoned ("the frame reception in progress will be aborted"),
     * ICRBP does not move, and RXOVRR stands until the host
     * issues HRBPT.
     */
    if (c->dblbuff && (c->pending >= 2)) {
	uint32_t ovrr = E_REG_IC_READ32_KEY(c, SYS_STATUS);
	DW1000_SET_FLG(ovrr, SYS_STATUS_RXOVRR);
	E_REG_IC_WRITE32_KEY(c, ovrr, SYS_STATUS);

	EMU_WARNING("receiver overrun: both buffers hold a frame the"
		    " host has not read out");

	/* UM 4.3.5 (p. 39): "The overrun condition results in the
	 * corruption of the good frames previously received. The
	 * RX_FINFO, RX_TIME and RX_FQUAL registers are affected." */
	e_dblbuff_corrupt_locked(c);

	/* UM 4.3.5: "assuming RX auto-re-enable is enabled (by
	 * RXAUTR) the receiver will begin looking for preamble
	 * again".
	 */
	if (e_rx_auto_reenable(c, false)) {
	    e_rx_arm_timeouts_locked(c, now);
	} else {
	    E_SET_STATE(c, IDLE, now);
	}

	e_irq_update_locked(c, now);
	return false;
    }

    /* Frame filtering (UM 5.2), after the overrun: that is decided
     * where the first data octet is to be written (UM 4.3.5), the
     * filter later, on the header those octets carry (UM 5.2.2). A
     * frame over its airtime was filtered at its PHY header
     * (e_fire_rxphase()); one that got here passed. */
    size_t reject_at;
    if (e_rx_filter_rejects(c, rx->frame, rx->len, &reject_at)) {
	e_rx_reject_locked(c, now);
	return false;
    }

    /* LDERUNE set with no LDE microcode loaded. UM 7.2.17 (p. 88, the
     * NOTE under RXDFR): "If the RXDFR is set, but neither RXFCG nor
     * RXFCE events have been flagged and also neither LDEDONE nor LDEERR
     * have been flagged then the LDE code has not been loaded". So the
     * frame ends with RXDFR and the three detect bits, and nothing else:
     * what the chip writes of the frame then (RX_BUFFER, RX_FINFO,
     * RX_TIME, the pointers) is not documented, and the model writes
     * none of it. Whether RXAUTR re-enables after such a frame is not
     * documented either: the receiver goes idle.
     */
    if (!c->lde_loaded &&
	(E_REG_IC_READ32_KEY(c, PMSC, PMSC_CTRL1) &
	 DW1000_FLG_PMSC_CTRL1_LDERUNE)) {
	EMU_WARNING("frame ended with RXDFR alone: LDERUNE set and the"
		    " LDE microcode not loaded");

	uint32_t lone = E_REG_IC_READ32_KEY(c, SYS_STATUS);
	lone |=  (DW1000_FLG_SYS_STATUS_RXPRD  | DW1000_FLG_SYS_STATUS_RXSFDD |
		  DW1000_FLG_SYS_STATUS_RXPHD  | DW1000_FLG_SYS_STATUS_RXDFR);
	lone &= ~(DW1000_FLG_SYS_STATUS_RXFCG  | DW1000_FLG_SYS_STATUS_RXFCE  |
		  DW1000_FLG_SYS_STATUS_LDEDONE | DW1000_FLG_SYS_STATUS_LDEERR);
	E_REG_IC_WRITE32_KEY(c, lone, SYS_STATUS);
	e_rx_live_set_locked(c, lone);

	E_SET_STATE(c, IDLE, now);
	e_irq_update_locked(c, now);
	return false;
    }

    // Not handled: RXRSCS RXPREJ (AFFREJ, RXOVRR: above; AAT: below)
    uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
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
    uint16_t antenna_delay = E_REG_IC_READ16_KEY(c, LDE_IF, LDE_RXANTD);

    // Reception time
    // (adjusted to take into account antenna delay)
    uint64_t rx_stamp = rx->stamp;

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
    E_REG_IC_WRITE32_KEY(c, rx_finfo, RX_FINFO);

    // Update DRX_CAR_INT, the plan's value: the carrier recovery has
    // converged once the frame is demodulated, so it is written with
    // the frame and not with the LDE run. One live instance, not in
    // the swinging set (UM table 7), so the next frame overwrites it.
    uint32_t car_int = (uint32_t)plan->car_int & DW1000_MSK_DRX_CAR_INT;
    uint8_t  car_int_b[DW1000_LEN_DRX_CAR_INT] = {
	(uint8_t)car_int, (uint8_t)(car_int >> 8), (uint8_t)(car_int >> 16)
    };
    E_REG_IC_WRITE_KEY(c, car_int_b, sizeof(car_int_b),
		       DRX_CONF, DRX_CAR_INT);
    // Update DRX_RXPACC_NOSAT, the plan's value, likewise: one live
    // instance, outside the swinging set.
    E_REG_IC_WRITE16_KEY(c, plan->diag.rxpacc_nosat,
			 DRX_CONF, DRX_RXPACC_NOSAT);
    // And LDE_THRESH, the plan's, likewise (UM 7.2.47.1).
    E_REG_IC_WRITE16_KEY(c, plan->diag.lde_thresh, LDE_IF, LDE_THRESH);

    // Update RX_BUFFER
    memcpy(E_REG_DATA_KEY(c, RX_BUFFER), rx->frame, framelen);
    if (E_SWINGSET_IC(c) == 1)
	c->rx1_unread = true;          // Errata 1.4 RX-1, e_rx1_send_locked()

    /* The accumulator, the plan's CIR, zeros without the test hooks.
     * One memory, outside the swinging set of UM table 7, so the next
     * frame overwrites it whichever buffer the host is on.
     */
#if defined(DW1000_EMULATION_TEST_HOOKS)
    memcpy(c->reg_ACC_MEM, plan->acc, sizeof(c->reg_ACC_MEM));
#else
    memset(c->reg_ACC_MEM, 0, sizeof(c->reg_ACC_MEM));
#endif

    // Check CRC
    if (crc_ok) {
	DW1000_SET_FLG(sys_status, SYS_STATUS_RXFCG);
	DW1000_CLR_FLG(sys_status, SYS_STATUS_RXFCE);
    } else {
	DW1000_CLR_FLG(sys_status, SYS_STATUS_RXFCG);
	DW1000_SET_FLG(sys_status, SYS_STATUS_RXFCE);
    }

    /* AAT (UM 7.2.17, p. 86): "set when frame filtering is enabled and
     * a data frame (or MAC command frame) is received (correctly
     * addressed and with a good CRC) with the acknowledgement request
     * bit set", "at the same time as the RXFCG" (UM 5.3.5, p. 53),
     * AUTOACK or not. Frame filtering has passed it to get here. The
     * AAT a frame rejected earlier can leave (UM 5.3.5's note) is not
     * modelled. */
    bool aat = false;
    if (crc_ok && DW1000_GET_FLG(E_REG_IC_READ32_KEY(c, SYS_CFG),
				 SYS_CFG_FFEN)) {
	struct e_mac_hdr h;
	e_mac_hdr_parse(rx->frame, &h);
	aat = ((h.type == 1) || (h.type == 3)) && h.ack_req;
    }
    if (aat)
	DW1000_SET_FLG(sys_status, SYS_STATUS_AAT);
	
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
	(E_REG_IC_READ32_KEY(c, PMSC, PMSC_CTRL1) &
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
	e_rx_write_timing(c, stamp, rx_rawst, &diag);
    } else {
	DW1000_CLR_FLG(sys_status, SYS_STATUS_LDEDONE);
	c->lde_rx_stamp = rx_stamp;
	c->lde_rx_rawst = rx_rawst;
	c->lde_rx_diag  = plan->diag;
	c->lde_crc_ok   = crc_ok;
	e_deadline_arm_locked(c, E_DEADLINE_LDE,
			      now + plan->lde_delay, 0);
    }

    // Write status
    E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);

    /* The same swinging bits, kept as the chip's own record of this
     * reception: with the two pointers on one buffer that record is
     * what a host reads, and not the set it is on. Set here, where
     * the reception completes, and undone by the next receiver
     * enable, the RXAUTR one below included.
     */
    e_rx_live_set_locked(c, sys_status);

    EMU_DEBUG("RSVC INT <RX_DONE> commited to registers");

    /* Only a good frame moves the IC on to the other buffer, and it
     * does so after the interrupt has been worked out below. With an
     * LDE phase outstanding the move belongs to that phase, not here.
     */
    *taken = crc_ok && (!lde_run || (plan->lde_delay == 0));

    /* The automatic acknowledgement (UM 5.3, p. 50): with AUTOACK, the
     * frame AAT was raised for, at its end, takes the chip "into
     * transmit mode to send the 5-octet MAC acknowledgement frame",
     * ACK_TIM preamble symbols on (UM 7.2.28, p. 104), at the RXPRF
     * symbol length. The receiver comes back once the ACK is sent when
     * it would have come back for the frame (UM 5.3.2, and the note
     * under RXAUTR, UM 7.2.6, p. 73: double buffered), or when it was
     * WAIT4RESP's (UM 5.4, p. 53: "the receiver will re-enable
     * following the transmission of the ACK"). The ACK leaves from the
     * deadline slot, never from the input that ended the frame: that
     * may be the medium's reader, which sends nothing (README.md).
     */
    if (aat && DW1000_GET_FLG(E_REG_IC_READ32_KEY(c, SYS_CFG),
			      SYS_CFG_AUTOACK)) {
	const uint32_t ack_tim =
	    (E_REG_IC_READ32_KEY(c, ACK_RESP_T) &
	     DW1000_MSK_ACK_RESP_T_ACK_TIM) >> DW1000_SFT_ACK_RESP_T_ACK_TIM;

	c->ack_tx       = true;
	c->ack_seq      = rx->frame[2];
	c->ack_rx_after = e_rx_auto_reenable(c, true) || c->rx_w4r;
	c->tx_seq++;			// a late TX_DONE names no ACK
	E_SET_STATE(c, TX, now);
	e_deadline_arm_locked(c, E_DEADLINE_ACK,
			      now + ack_tim * e_ticks_per_psym(c), 0);
	EMU_DEBUG("autoack: ACK of #%u in %" PRIu32 " symbols",
		  c->ack_seq, ack_tim);
	return true;
    }

    /* UM 5.3.2: with RXAUTR the receiver turns itself back on for
     * the next frame, and UM 7.2.14 restarts the frame wait
     * countdown with it. Otherwise the chip goes idle and waits for
     * the host.
     */
    if (e_rx_auto_reenable(c, crc_ok)) {
	e_rx_arm_timeouts_locked(c, now);
    } else {
	E_SET_STATE(c, IDLE, now);
    }

    return true;
}


/*-- A frame over its airtime ------------------------------------------*/

/* Whether a frame received over its airtime is in progress. */
static bool e_rx_phase_pending_locked(const struct emu_core *c) {
    return c->deadline[E_DEADLINE_RXPHASE].armed;
}

/* The frame in progress is cut: none of its later phases comes. */
void e_rx_phase_cut_locked(struct emu_core *c) {
    if (!e_rx_phase_pending_locked(c))
	return;
    EMU_DEBUG("rx: frame in progress cut");
    e_deadline_disarm_locked(c, E_DEADLINE_RXPHASE);
}

/* The frame wait timeout alone, counting from the receiver's turn-on:
 * the preamble detection stops RXPTO (UM 7.2.40.9), and RXRFTO runs on
 * until "a valid receive frame arrives and sets the RXDFR and RXFCG
 * bits" (UM 7.2.14(b), p. 78).
 */
static void e_rx_arm_rfto_locked(struct emu_core *c) {
    uint32_t sys_cfg = E_REG_IC_READ32_KEY(c, SYS_CFG);
    uint16_t fwto    = E_REG_IC_READ16_KEY(c, RX_FWTO);

    if (DW1000_GET_FLG(sys_cfg, SYS_CFG_RXWTOE) && (fwto != 0))
	e_deadline_arm_locked(c, E_DEADLINE_RXTO,
			      c->rx_on_at + (uint64_t)fwto * E_TICKS_PER_FWTO,
			      DW1000_FLG_SYS_STATUS_RXRFTO);
    else
	e_deadline_disarm_locked(c, E_DEADLINE_RXTO);
}

/* The lengths of the three parts of a frame on the air, in device
 * ticks, from the model's own configuration: the receiver has no
 * preamble length or data rate of its own to read, so TX_FCTRL's are
 * taken for the sender's, and CHAN_CTRL.RXPRF for the PRF.
 *
 * Preamble and SFD: the symbols of TXPSR/PE plus the standard SFD, 64
 * symbols at 110 kbps and 8 otherwise (UM 4.1.3), as e_tx_ton() counts
 * them, at the RXPRF symbol length (UM table 60). PHY header and data:
 * the formula of the driver's dw1000_tx_get_frame_airtime() (UM 10.2,
 * 4.1.4): 21 header bits of 512 chips (4096 at 110 kbps), the data
 * with 48 Reed-Solomon parity bits per block of up to 330, 64, 512 or
 * 4096 chips a bit at 6.8 Mbps, 850 kbps, 110 kbps; 128 ticks a chip.
 */
static uint64_t e_rx_shr_ticks(struct emu_core *c) {
    static const uint16_t plen_symbols[16] = {
	   0,   64, 1024, 4096,    0,  128, 1536,    0,
	   0,  256, 2048,    0,    0,  512,    0,    0,
    };
    uint32_t tx_fctrl = E_REG_IC_READ32_KEY(c, TX_FCTRL);
    unsigned plen     = (tx_fctrl >> DW1000_SFT_TX_FCTRL_TXPSR) & 0xF;
    unsigned bitrate  = (tx_fctrl >> DW1000_SFT_TX_FCTRL_TXBR ) & 0x3;

    return (uint64_t)(plen_symbols[plen] +
		      ((bitrate == DW1000_BITRATE_110KBPS) ? 64 : 8))
	 * e_ticks_per_psym(c);
}

static uint64_t e_rx_bit_chips(struct emu_core *c, bool header) {
    uint32_t tx_fctrl = E_REG_IC_READ32_KEY(c, TX_FCTRL);

    switch ((tx_fctrl >> DW1000_SFT_TX_FCTRL_TXBR) & 0x3) {
    case DW1000_BITRATE_110KBPS:  return 4096;
    case DW1000_BITRATE_850KBPS:  return  512;
    default:                      return header ? 512 : 64;
    }
}

static uint64_t e_rx_phr_ticks(struct emu_core *c) {
    return 21 * e_rx_bit_chips(c, true) * 128;
}

static uint64_t e_rx_data_ticks(struct emu_core *c, size_t len) {
    const uint64_t bits   = (uint64_t)len * 8;
    const uint64_t blocks = (bits + 330 - 1) / 330;

    return (bits + blocks * 48) * e_rx_bit_chips(c, false) * 128;
}

/* A phase of the frame in progress has come due. A state other than RX
 * (a send started over it) cuts it.
 */
void e_fire_rxphase(struct emu_core *c, emu_time_t now,
		    emu_time_t at, uint64_t phase) {
    if (!E_IS_STATE(c, RX)) {
	EMU_DEBUG("rx: frame in progress no longer current, dropped");
	return;
    }

    const struct emu_rx rx = {
	.stamp   = c->rx_pend.stamp,
	.ranging = c->rx_pend.ranging,
	.len     = c->rx_pend.len,
	.frame   = c->rx_pend.frame,
    };
    uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
    bool     taken      = false;

    switch (phase) {
    case E_RXPHASE_SFD:
	DW1000_SET_FLG(sys_status, SYS_STATUS_RXSFDD);
	E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);
	e_deadline_arm_locked(c, E_DEADLINE_RXPHASE,
			      at + e_rx_phr_ticks(c), E_RXPHASE_PHR);
	e_irq_update_locked(c, now);
	return;

    case E_RXPHASE_PHR:
	if (c->rx_pend.plan.phy_fail) {
	    e_deadline_disarm_locked(c, E_DEADLINE_RXTO);
	    (void)e_rx_complete_locked(c, now, &rx, &c->rx_pend.plan, &taken);
	    return;
	}
	DW1000_SET_FLG(sys_status, SYS_STATUS_RXPHD);
	E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);
	/* Frame filtering decides on the octets it has read (UM 5.2.2):
	 * a frame it rejects ends that far into its data, as
	 * e_rx_data_ticks() counts them. Not over an overrun, which comes
	 * first, at the first data octet (UM 4.3.5), and is the end's. */
	size_t reject_at;
	if (!(c->dblbuff && (c->pending >= 2)) &&
	    e_rx_filter_rejects(c, rx.frame, rx.len, &reject_at))
	    e_deadline_arm_locked(c, E_DEADLINE_RXPHASE,
				  at + e_rx_data_ticks(c, reject_at),
				  E_RXPHASE_REJECT);
	else
	    e_deadline_arm_locked(c, E_DEADLINE_RXPHASE,
				  at + e_rx_data_ticks(c, rx.len),
				  E_RXPHASE_END);
	e_irq_update_locked(c, now);
	return;

    case E_RXPHASE_REJECT:
	e_rx_reject_locked(c, now);
	return;

    default:
	e_deadline_disarm_locked(c, E_DEADLINE_RXTO);
	if (e_rx_complete_locked(c, now, &rx, &c->rx_pend.plan, &taken)) {
	    e_irq_update_locked(c, now);
	    if (taken)
		e_dblbuff_advance_ic_locked(c);
	}
	return;
    }
}

/* The frame of emu_node_rx(). Returns false when the frame ends early
 * or is still in progress: lost to a receiver that is not on, IRQS left
 * alone; failed in its header, overrun, a lone RXDFR, or its preamble
 * detected with the rest to come over its airtime, IRQS recomputed.
 * *taken is set when a good frame is to move the IC on.
 */
bool e_rx_arrival_locked(struct emu_core *c, emu_time_t now,
			 const struct emu_rx *rx, bool *taken) {
    DW1000_ASSERT((rx->len >= 2) && (rx->len <= DW1000_LEN_RX_BUFFER),
		  "frame length was checked on arrival");

    // State check
    if (! E_IS_STATE(c, RX)) {
	EMU_WARNING("packet lost (receiver not enabled: %s)",
		    E_GET_STATE_STR(c));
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
    if (e_rx_lde_pending_locked(c)) {
	(void)e_rx_plan_take_locked(c);
	EMU_WARNING("frame dropped: the previous frame's LDE phase is"
		    " still pending (a receive plan's lde_delay longer"
		    " than the gap between frames)");
	return false;
    }

    /* A frame arriving while another is in progress over its airtime:
     * two frames overlapping on the air, which the medium does not
     * model. Dropped as above, the first going on untouched.
     */
    if (e_rx_phase_pending_locked(c)) {
	(void)e_rx_plan_take_locked(c);
	EMU_WARNING("frame dropped: another frame is in progress");
	return false;
    }

    /* The frame's receive plan, taken here, once: everything below
     * that the frame reports, and its LDE phase, comes from it. A
     * frame lost to a receiver that is off takes none.
     */
    const struct e_rx_plan *plan = e_rx_plan_take_locked(c);

    /* A frame received over its airtime: its arrival is its preamble
     * detection (RXPRD, UM 7.2.17), which stops the preamble detection
     * timeout (UM 7.2.40.9) and not the frame wait timeout, which runs
     * to the frame's end (UM 7.2.14). The rest follows as deadlines
     * (e_fire_rxphase()).
     */
    if (plan->airtime) {
	c->rx_pend.stamp   = rx->stamp;
	c->rx_pend.ranging = rx->ranging;
	c->rx_pend.len     = rx->len;
	memcpy(c->rx_pend.frame, rx->frame, rx->len);
	c->rx_pend.plan    = *plan;

	uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
	DW1000_SET_FLG(sys_status, SYS_STATUS_RXPRD);
	E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);

	e_rx_arm_rfto_locked(c);
	e_deadline_arm_locked(c, E_DEADLINE_RXPHASE,
			      now + e_rx_shr_ticks(c), E_RXPHASE_SFD);
	EMU_DEBUG("rx: preamble detected, frame of %zu octets in progress",
		  rx->len);
	e_irq_update_locked(c, now);
	return false;
    }

    /* UM 7.2.14(b): a frame arriving stops the frame wait timeout
     * counter, so RXRFTO will not be set. Same for the preamble
     * timeout, which UM 7.2.40.9 ends at preamble detection.
     */
    e_deadline_disarm_locked(c, E_DEADLINE_RXTO);
    return e_rx_complete_locked(c, now, rx, plan, taken);
}
