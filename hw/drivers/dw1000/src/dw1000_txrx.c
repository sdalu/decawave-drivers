/*
 * Copyright (c) 2018-2024,2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */


/*
 * The transceiver: the interrupt mask, the event pass and the state it
 * books, turning the transceiver off, the transmit primitives and the
 * receiver start. The tables, the bring-up and the read-out of a
 * received frame are in dw1000.c.
 *
 * Documentation references are abbreviated as in dw1000.c.
 */


#include "dw1000/osal.h"
#include "dw1000/dw1000.h"


/*===========================================================================*/
/* Local functions                                                           */
/*===========================================================================*/

/**
 * @internal
 * @brief Ensure RX buffers pointers are the same.
 *
 * @param dw        driver context
 *
 * @return the SYS_STATUS word read, 0 when none was
 */
static
uint32_t _dw1000_rx_sync_dblbuff(dw1000_t *dw) {
    // Never while the host still holds a reported frame. Between the
    // RXENAB of the double buffered RXFCG branch and the HRBPT that
    // follows the rx_ok callback the two pointers are misaligned on
    // purpose: ICRBP is on the buffer the chip is filling, HSRBP on the
    // one being read out. Aligning them there issues HRBPT and hands
    // that buffer back to the chip, so the rest of the read-out returns
    // the other buffer (wrong payload, wrong timestamp, no error), and
    // the driver's own toggle afterwards leaves the pointers inverted.
    // A host reaches this from inside its callback by doing what the
    // send functions ask of it, dw1000_txrx_off() before a transmit, so
    // the guard belongs here rather than in each caller.
    if (dw->rx_held)
	return 0;

    // UM §7.2.17: System Event Status Register
    //  => Status is a 5 bytes register (DW1000_REG_SYS_STATUS), the
    //     first 4 of which carry ICRBP (31) and HSRBP (30), and RXFCG
    //     (14) and RXDFR (13) below. The whole word rather than the one
    //     byte at offset 3 that the pointers need: three more bytes on
    //     a read already made, one SPI transaction either way.
    const uint32_t sys_stat =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    const bool ic   = sys_stat & DW1000_FLG_SYS_STATUS_ICRBP;
    const bool host = sys_stat & DW1000_FLG_SYS_STATUS_HSRBP;
    if (ic == host)
	return sys_stat;

    // Nor while the chip has reported a frame the host has not been told
    // about. With the pointers apart the swinging bits are the host
    // buffer's latch rather than the chip's own flags (DW1000.md, "With
    // the buffer pointers aligned, the swinging status bits are the
    // chip's flags, not the buffer's"), so an RXFCG or RXDFR read here
    // is a frame completed into that buffer and not yet processed:
    // ICRBP != HSRBP is what the driver itself calls the normal state
    // for one, not a misalignment to repair, and the toggle would hand
    // the frame back to the chip unread, its RXFCG swinging out with it.
    if (sys_stat & (DW1000_FLG_SYS_STATUS_RXFCG |
		    DW1000_FLG_SYS_STATUS_RXDFR))
	return sys_stat;

    // UM §7.2.15: System Control Register
    //  => Only accessing last byte of SYS_CTRL (where is HRBPT flag)
    //     Trigger buffer toggle by writting 1 to HRBPT
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3 ,
		       (1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24)));
    return sys_stat;
}

/**
 * @internal
 * @brief Give both receive buffers back, the pointers on one buffer
 *
 * @details HRBPT whatever the pointers, then the re-align: one status
 *          read and a second HRBPT if the pointers are apart, whatever
 *          the buffer the host lands on shows. For the buffers' content
 *          dropped as a whole, both held: an overrun (UM §4.3.5, "The
 *          overrun condition and the RXOVRR status bit will be cleared
 *          as soon as the host issues the HRBPT command"), or a clear
 *          written with both held (DW1000.md, "With both buffers held,
 *          a status clear of the swinging bits wipes the newer
 *          frame's"). One write, one read, at most one write.
 *
 * @param dw        driver context
 */
static void _dw1000_rx_drop_both(dw1000_t *dw) {
    // UM §7.2.15: only the last byte of SYS_CTRL, where HRBPT lives.
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
		       (1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24)));
    const uint32_t ptrs =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (((ptrs & DW1000_FLG_SYS_STATUS_ICRBP) != 0) !=
	((ptrs & DW1000_FLG_SYS_STATUS_HSRBP) != 0))
	_dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
			   (1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24)));
}


// The swinging group of SYS_MASK (UM table 7)
#define _DW1000_MSK_SYS_MASK_SWING					\
    (DW1000_FLG_SYS_MASK_MRXDFR | DW1000_FLG_SYS_MASK_MRXFCG |		\
     DW1000_FLG_SYS_MASK_MRXFCE | DW1000_FLG_SYS_MASK_MLDEDONE)

/**
 * @internal
 * @brief Write SYS_MASK from the driver's copy
 *
 * @details Double buffered, a buffer the host toggled off with RXDFR,
 *          RXFCG and LDEDONE still set keeps them until a receiver
 *          enable into it, and holds IRQS and the line up once the host
 *          is back on it with the receiver off: the next event, a
 *          send's completion, then raises no edge (DW1000.md, "A
 *          released buffer keeps its swinging status bits past the
 *          toggle"). No status write is known to clear them there, so
 *          while the receiver is down (dw->rx_irq_held) their four mask
 *          bits are left out of what is written: nothing can raise them
 *          with the receiver off. dw->sys_mask keeps the whole mask.
 *
 * @param dw        driver context
 */
static void _dw1000_irq_mask_write(dw1000_t *dw) {
    uint32_t sys_mask = dw->sys_mask;

    if (dw->rx_irq_held)
	sys_mask &= ~(uint32_t)_DW1000_MSK_SYS_MASK_SWING;
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, sys_mask);
}

/**
 * @internal
 * @brief The receiver is up: the swinging group is unmasked again
 *
 * @details Called after the enable, which is what drops a released
 *          buffer's bits; one SYS_MASK write, and only when the group
 *          was held. A frame already in raises the line at the write
 *          (UM §7.2.16).
 *
 * @param dw        driver context
 */
void _dw1000_rx_irq_release(dw1000_t *dw) {
    if (! dw->rx_irq_held)
	return;
    dw->rx_irq_held = 0;
    _dw1000_irq_mask_write(dw);
}


/**
 * @internal
 * @brief Clear event status bits with the interrupts masked off
 *
 * @note  UM §4.3.3 (figure 14) and §4.3.4 (figure 15): the status bits
 *        of the double buffered swinging set (RXDFR, RXFCG, RXFCE,
 *        LDEDONE) glitch when they are cleared, so the interrupts must
 *        be masked while it happens or the glitch is delivered as a
 *        spurious interrupt. Only needed in double buffered mode; in
 *        single buffer mode those bits don't swing and a plain write
 *        does, saving two SPI transactions per frame.
 *
 * @param dw        driver context
 * @param clear     event status bits to clear
 */
static inline
void _dw1000_rx_clear_status_dblbuff(dw1000_t *dw, uint32_t clear) {
    // Clear interrupt mask
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);

    // Clear the requested events bits (done by writting 1 to them)
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE, clear);

    // Restore interrupt mask, from the driver's copy (dw->sys_mask)
    _dw1000_irq_mask_write(dw);
}



/*===========================================================================*/
/* Exported functions                                                        */
/*===========================================================================*/

// Interruption handling
//----------------------------------------------------------------------

static void _dw1000_irq_mask_set(dw1000_t *dw, uint32_t bitmask,
				 bool enable) {
    // From the driver's copy, not a read of the chip: a read the bus
    // corrupts to all ones would otherwise be written back, unmasking
    // events nothing clears and holding the IRQ line up for good
    uint32_t sys_mask = dw->sys_mask;

    if (enable) { sys_mask |=  bitmask; } // Set
    else        { sys_mask &= ~bitmask; } // Clear

    sys_mask &= DW1000_MSK_SYS_MASK;
    dw->sys_mask = sys_mask;
    _dw1000_irq_mask_write(dw);
}

// The host's word on TXFRS, masked or unmasked, replaces the driver's
// loan of it to a woken send (_dw1000_tx_wake()): the completion then
// has nothing to put back, and an unmask the host made during the send
// stands after it. The driver's own wake and release go through
// _dw1000_irq_mask_set(), which leaves the loan alone.

void dw1000_interrupt(dw1000_t *dw, uint32_t bitmask, bool enable) {
    if (bitmask & DW1000_FLG_SYS_MASK_MTXFRS)
	dw->tx_wake = 0;
    _dw1000_irq_mask_set(dw, bitmask, enable);
}


/**
 * @internal
 * @brief Drop what the receiver raised, leaving the transceiver alone
 *
 * @details The status side of _dw1000_txrx_off(): the receive-side bits
 *          in @p clear are cleared, through the masked write the
 *          swinging set needs in double buffered receive, and the
 *          buffer pointers are realigned when frame bits are among
 *          them. No TRXOFF: this is for an event found while a
 *          transmission is in flight, which TRXOFF would abort with no
 *          TXFRS ever raised for it (UM §7.2.15).
 *
 * @param[in]  dw       driver context
 * @param[in]  clear    event status bits to clear
 */
static void _dw1000_rx_drop_status(dw1000_t *dw, uint32_t clear) {
    if (dw->config->dblbuff) {
	// The receiver is down, a send being in flight
	dw->rx_irq_held = 1;
	_dw1000_rx_clear_status_dblbuff(dw, clear);
    } else {
	_dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			    clear);
    }
    if (clear & DW1000_MSK_SYS_STATUS_ALL_RX_GOOD)
	_dw1000_rx_sync_dblbuff(dw);
}


static void _dw1000_tx_wake(dw1000_t *dw);

/**
 * @internal
 * @brief Take the receiver down after an error, a timeout or an overrun
 *
 * @details Back to IDLE, dropping what the receiver raised (@p clear, the
 *          frame-ready flags a failed frame leaves behind included, or
 *          the receiver stays confused) but not what the transmitter
 *          raised: a completion set since the caller's status snapshot
 *          would be cleared with it, and nothing would ever report it.
 *          Then the receiver reset of UM §4.1.6: "Due to an issue in the
 *          re-initialisation of the receiver, it is necessary to apply a
 *          receiver reset after an error or timeout event. (It is not
 *          necessary to do this for RXPTO and RXSFDTO)".
 *
 *          No plain status write precedes the off: _dw1000_txrx_off()
 *          clears @p clear from inside the masked window UM §4.3.4
 *          (figure 15) requires. RXFCE is part of the double buffered
 *          swinging set, so clearing it unmasked glitches the interrupt
 *          line (Errata IRQ-1): one spurious interrupt and one wasted
 *          status read per event.
 *
 *          Unless a transmission is in flight: the TRXOFF would abort
 *          the frame on the air with no TXFRS ever raised for it (UM
 *          §7.2.15), so what the receiver raised before the send is
 *          dropped without it, and the reset is owed to
 *          dw1000_rx_start().
 *
 *          Nor when the pass has reported a frame beside the event
 *          (@p frames false): double buffered, the toggle
 *          after rx_ok may have put the host on a newer frame, and what
 *          the reset does beside an unread frame is not documented
 *          (INVESTIGATE.md, entry 8). The receiver is turned off and the
 *          reset owed to the next start, which writes it with no frame
 *          held (_dw1000_rx_reset_waits()). The overrun recovery drops
 *          both buffers first (UM §4.3.5) and resets at once.
 *
 *          Nor over a frame landed since the caller's status read: a
 *          @p clear short of ALL_RX_GOOD leaves it standing, and once
 *          the receiver is off one status read says whether one stands
 *          (_dw1000_rx_reset_waits()), the reset owed if it does.
 *
 *          A send expecting a response brings the receiver up without
 *          dw1000_rx_start(): the reset owed is then applied by that
 *          send's completion pass (_dw1000_rx_reset_up()), before the
 *          response, and with TXFRS masked no interrupt would run that
 *          pass. TXFRS is unmasked for the send, one SYS_MASK write:
 *          here, for a send already expecting one; by
 *          _dw1000_tx_wake_response(), for one made while the reset is
 *          owed.
 *
 * @param[in]  dw       driver context
 * @param[in]  clear    receive status bits to drop
 * @param[in]  frames   whether the caller drops the frames, none reported
 */
static bool _dw1000_rx_reset_waits_on(dw1000_t *dw, uint32_t status);
static inline bool _dw1000_rx_frame_due(const dw1000_t *dw, uint32_t status);
static inline bool _dw1000_rx_fce_record(const dw1000_t *dw, uint32_t status);

static void _dw1000_rx_down(dw1000_t *dw, uint32_t clear, bool frames) {
    if (_dw1000_tx_pending(dw)) {
	_dw1000_rx_drop_status(dw, clear);
	dw->rx_reset_due = 1;
	if (dw->state == DW1000_STATE_TX_W4R)
	    _dw1000_tx_wake(dw);
    } else {
	_dw1000_txrx_off(dw, clear);

	// The word the TRXOFF's mask hold read, the receiver off (0: none
	// read, double buffered with both RXFCG and RXFCE cleared, or
	// single buffered): nothing lands after it, so it answers for
	// the reset's wait, no read of its own. Nothing standing in it,
	// the chip's record of a CRC error aside, the receiver has not
	// been up since the flags were last known clear (rx_exposed):
	// the next host start reads no status before its enable.
	const uint32_t off    = dw->rx_off_status;
	const uint32_t events = off & (DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
				       DW1000_MSK_SYS_STATUS_ALL_RX_TO);
	if ((off != 0) && ! _dw1000_rx_frame_due(dw, off) &&
	    ((events == 0) ||
	     ((events == DW1000_FLG_SYS_STATUS_RXFCE) &&
	      _dw1000_rx_fce_record(dw, off))))
	    dw->rx_exposed = 0;

	if (frames &&
	    (((clear & DW1000_MSK_SYS_STATUS_ALL_RX_GOOD) ==
	      DW1000_MSK_SYS_STATUS_ALL_RX_GOOD) ||
	     ! _dw1000_rx_reset_waits_on(dw, off)))
	    _dw1000_rx_reset(dw);
	else
	    dw->rx_reset_due = 1;
    }
}


/**
 * @internal
 * @brief  Recover the receiver from a double buffered overrun
 *
 * @details UM §4.3.3/§4.3.5: a frame arrived while both buffers were
 *          still held by the host, so the buffered data can no longer be
 *          trusted. Drop everything the receiver holds, reset it, and
 *          report it as a receive error so that the host re-arms the
 *          receiver as it does for any other error.
 *
 * @param[in]  dw       driver context
 * @param[in]  status   status word to hand to the rx_error callback
 */
void _dw1000_rx_overrun_recover(dw1000_t *dw, uint32_t status) {
    const dw1000_config_t *cfg = dw->config;

    // Both buffers are being dropped, so nothing is held any more and
    // the re-align below must not be suppressed. Cleared first, before
    // the first thing that syncs.
    dw->rx_held = 0;

    // RXOVRR is deliberately absent from the bits cleared here: UM
    // §7.2.17 makes it READ ONLY, so writing 1 to it does nothing.
    //
    // With a transmission in flight the TRXOFF would abort it, and the
    // chip raises no TXFRS for a frame it never finished (UM §7.2.15):
    // drop the receiver's status without it, and put the receiver
    // reset off until dw1000_rx_start(). What belongs to the pending
    // send, its state included, is left to its completion.
    //
    // The state is the whole question here: a completion shown in the
    // status word dw1000_process_events() is working on has been booked
    // into it before this runs (DESIGN.md, "One state, one table"), so a
    // send still in TX or TX_W4R is a send still on the air. The state
    // and not the word @p status carries, deliberately: on the call that
    // follows the rx_ok callback that word is read afresh, and a
    // completion that landed while the callback ran is then reported by
    // the next pass rather than swallowed by a TRXOFF here that clears
    // no TX bit and leaves the transmitter looking free.
    _dw1000_rx_down(dw, DW1000_MSK_SYS_STATUS_ALL_RX_GOOD |
			DW1000_MSK_SYS_STATUS_ALL_RX_ERR  |
			DW1000_MSK_SYS_STATUS_ALL_RX_TO, true);

    // UM §4.3.5: "The overrun condition and the RXOVRR status bit will
    // be cleared as soon as the host issues the HRBPT command". That is
    // the only thing that clears it, and the re-align inside
    // _dw1000_txrx_off() will not do it: on overrun the IC has wrapped
    // back onto the buffer the host still holds (§4.3.5), so ICRBP ==
    // HSRBP and the conditional toggle issues nothing. Both buffers are
    // being discarded here, so issue HRBPT unconditionally, then
    // re-align, leaving the pointers matched whichever way the chip
    // moved ICRBP. Without this the flag stays set and every later call
    // re-enters this path, tearing the receiver down again each time
    // the rx_error callback re-arms it.
    //
    // The re-align toggles whatever the buffer the host lands on shows:
    // its swinging bits are a frame's the overrun corrupted (§4.3.5,
    // "must be discarded"), never one to report, which
    // _dw1000_rx_sync_dblbuff() would keep the host on. Aligned, with
    // the detect bits dropped above, what stands of them is the chip's
    // record (_dw1000_rx_stale()), which the next enable resets. One
    // status read and at most one toggle, as the sync.
    _dw1000_rx_drop_both(dw);

    if (cfg->cb.rx_error) {
	cfg->cb.rx_error(dw, status);
    }
}


/* PMSC_STATE, SYS_STATE bits 23..16. Register file 0x19 is "reserved"
 * in User Manual 2.12 (7.2.27); APS022 v1.4 §4.3-4.4 (pp. 11-12) and
 * UM 2.18 §7.2.27 tabulate the field: 0 INIT, 1 IDLE, 2 TX WAIT, 3 RX
 * WAIT, 4 TX, 5 RX. The bench agrees (DW1000.md, "SYS_STATE (0x19)"):
 * 1 idle, 2 while a delayed send waits for DX_TIME, 3 for the first
 * microseconds after an enable (the receiver's 16 us start-up, UM
 * 7.2.15), 4 while a frame goes out (TX_STATE 1, preamble), 5 with the
 * receiver enabled, traffic or none (RX_STATE 5). Five bits are masked,
 * which every value fits. A delayed send is asked of DX_TIME as well,
 * the two agreeing. */
#define _PMSC_STATE(state)      (((state) & DW1000_MSK_SYS_STATE_PMSC_STATE) \
				 >> DW1000_SFT_SYS_STATE_PMSC_STATE)
#define _PMSC_STATE_TX_WAIT     DW1000_VAL_SYS_STATE_PMSC_TX_WAIT
#define _PMSC_STATE_RX_WAIT     DW1000_VAL_SYS_STATE_PMSC_RX_WAIT
#define _PMSC_STATE_TX          DW1000_VAL_SYS_STATE_PMSC_TX
#define _PMSC_STATE_RX          DW1000_VAL_SYS_STATE_PMSC_RX

/* One millisecond of device ticks, the margin past a frame's airtime
 * before an absent send is called dropped. The transceiver is seen IDLE
 * for a moment after TXSTRT, before the preamble; the margin covers it
 * many times over. */
#define _TX_DROPPED_MARGIN      ((uint32_t)(DW1000_TIME_CLOCK_HZ / 1000))

/* Set in tx_suspect beside the reading that stamped it, so that 0 stays
 * "no suspicion" while the stamp keeps the exact reading: a stamp nudged
 * off 0 would read later than a second look in the same tick, and the
 * elapsed time from it would wrap to its maximum and call a live send
 * dropped. No reading reaches the bit: the chip's clock has 40 bits, and
 * the host clock's microseconds would take 292000 years. */
#define _TX_SUSPECT_SET         (UINT64_C(1) << 63)

#if DW1000_HOST_CLOCK
/* Device ticks as host microseconds, rounded up, so that a wait or a
 * bound measured on the host clock is never shorter than the chip's.
 * For a span under half the 40-bit period, as every caller's is: the
 * product then stays below 2^60. */
static inline dw1000_time_t
_dw1000_tx_ticks_to_usec(uint64_t ticks)
{
    return (ticks * 1000000u + (DW1000_TIME_CLOCK_HZ - 1))
	 / DW1000_TIME_CLOCK_HZ;
}
#endif

static int _dw1000_rx_start(dw1000_t *dw, int8_t rx_mode, bool host);

void _dw1000_tx_release(dw1000_t *dw) {
    // The send is over and nobody will be told: its flags stop being
    // this send's here, so they go with it. UM 7.2.17 has TXFRB, TXPRS,
    // TXPHS and TXFRS "automatically cleared at the next transmitter
    // enable", and a TXSTRT the chip drops -- into a listening receiver,
    // or under Errata TX-1 -- is not one, so the next send would inherit
    // them and both tests for "is this send real" read them: the TXFRS
    // branch of dw1000_process_events() would book a completion for a
    // frame that never left, and _dw1000_tx_dropped() would take a
    // standing TXFRB for proof the send is on the air. AAT goes with
    // them, as it does in that branch.
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_MSK_SYS_STATUS_ALL_TX);
    _dw1000_state_tx_taken(dw);         // IDLE, or the receiver WAIT4RESP put up
    dw->tx_suspect = 0;
    dw->tx_consumed++;
    _dw1000_tx_clock_release(dw);

    // Double buffered, the receiver WAIT4RESP put up is the chip's own
    // enable: the swinging group held out of the mask since the
    // receiver went down comes back here, as the completion's pass
    // would bring it back. Held, a receive error landing on that
    // receiver raises no line, and the caller's enable clears it
    // unreported. One SYS_MASK write, shared with the wake release
    // when there is one.
    const bool lift = dw->rx_irq_held && (dw->state == DW1000_STATE_RX_W4R);
    const bool woke = dw->tx_wake;
    if (lift)
	dw->rx_irq_held = 0;
    _dw1000_tx_wake_release(dw);
    if (lift && ! woke)
	_dw1000_irq_mask_write(dw);
}

uint32_t dw1000_tx_get_consumed(dw1000_t *dw) {
    return dw->tx_consumed;
}

bool _dw1000_tx_dropped(dw1000_t *dw, uint32_t status) {
    if (! _dw1000_tx_pending(dw))
	return false;
    if (status & (DW1000_FLG_SYS_STATUS_TXFRB | DW1000_FLG_SYS_STATUS_TXPRS |
		  DW1000_FLG_SYS_STATUS_TXPHS | DW1000_FLG_SYS_STATUS_TXFRS)) {
	dw->tx_suspect = 0;
	return false;
    }
    const uint32_t state = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATE,
					      DW1000_OFF_NONE);
    const unsigned pmsc  = _PMSC_STATE(state);
    if ((pmsc == _PMSC_STATE_TX) || (pmsc == _PMSC_STATE_TX_WAIT)) {
	dw->tx_suspect = 0;
	return false;
    }
#if DW1000_HOST_CLOCK
    // The host clock, which does not wrap: no bound on how late a look
    // may come, and no SPI. A delayed send may be waiting for DX_TIME,
    // the chip then reading TX_WAIT (measured; the manual does not
    // document that state); it counts as waiting until the host
    // deadline its arming recorded (_dw1000_tx_arm()).
    const dw1000_time_t now = dw1000_now();
    if (dw->tx_delayed && (now < dw->tx_due)) {
	dw->tx_suspect = 0;
	return false;
    }
    if (dw->tx_suspect == 0) {
	dw->tx_suspect = now | _TX_SUSPECT_SET;
	return false;
    }
    // Monotonic: never before the stamp, so never below zero
    if (now - (dw->tx_suspect & ~_TX_SUSPECT_SET) <
	_dw1000_tx_ticks_to_usec(dw->tx_airtime + _TX_DROPPED_MARGIN))
	return false;
#else
    // The chip's clock, modulo its 17.2 s period: one read of SYS_TIME
    // per look, and each comparison below holds within one period.
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const uint64_t now  = dw1000_get_system_time(dw);
    if (dw->tx_delayed) {
	// A delayed send may be waiting for DX_TIME: the chip then reads
	// TX_WAIT (measured; the manual does not document that state).
	// It counts as waiting while the time since it was armed is less
	// than its lead, DX_TIME (tx_due, stored at arming) less the
	// arming time. DX_TIME alone would not do: it cannot tell a time
	// ahead from one more than half the clock's period (8.6 s)
	// behind. A lead over half the period means DX_TIME had passed
	// when the arming was read: the send is due. The elapsed time is
	// itself modulo the period, the one-period bound of this path: a
	// dropped send first sighted more than a period after its arming
	// reads as waiting when that sighting falls within its lead of a
	// wrap, a chance of the lead over the period, and the next
	// sighting finds it dropped.
	const uint64_t half    = 1ull << (DW1000_TIME_CLOCK_BITS - 1);
	const uint64_t lead    = (dw->tx_due - dw->tx_armed) & mask;
	const uint64_t elapsed = (now - dw->tx_armed) & mask;
	if ((lead < half) && (elapsed < lead)) {
	    dw->tx_suspect = 0;
	    return false;
	}
    }
    if (dw->tx_suspect == 0) {
	dw->tx_suspect = now | _TX_SUSPECT_SET;
	return false;
    }
    // Modulo the period as well: a pair of sightings straddling a wrap
    // reads short and answers "not yet" once, the suspicion standing,
    // and the next sighting answers right
    const uint64_t elapsed = (now - (dw->tx_suspect & ~_TX_SUSPECT_SET))
			     & mask;
    if (elapsed < dw->tx_airtime + _TX_DROPPED_MARGIN)
	return false;
#endif

    // Dropped: the transmitter is free, and nothing is on the air. The
    // chip is taken to IDLE with it, keeping its events: a start dropped
    // into a listening receiver leaves that receiver up, and a state of
    // IDLE over it would have the next send skip its own idle and be
    // dropped the same way. The off releases the forced TX clock and
    // the transmit wake mask as well.
    _dw1000_txrx_off(dw, 0);
    dw->tx_kept = 0;                    // no completion will ever come
    if (dw->config->cb.tx_dropped)
	dw->config->cb.tx_dropped(dw);
    return true;
}

bool _dw1000_tx_on_air(dw1000_t *dw) {
    if (! _dw1000_tx_pending(dw))
	return false;
    const uint32_t status =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (status & DW1000_FLG_SYS_STATUS_TXFRS) {
	_dw1000_tx_release(dw);
	return false;
    }
    return ! _dw1000_tx_dropped(dw, status);
}


/**
 * @internal
 * @brief Whether @p status shows a frame whose LDE run was cut
 *
 * @details RXFCG without LDEDONE, and at least one of RXPRD, RXSFDD and
 *          RXPHD: a reception has happened since the last clear, and
 *          its leading edge run never finished. A TRXOFF terminated the
 *          reception after the payload and its CRC were in and before
 *          the run, and the chip posts RXFCG for it all the same
 *          (DW1000.md, "A TRXOFF between RXFCG and LDEDONE leaves the
 *          frame without its timestamp, and the IC pointer where it
 *          was"; 5 of 4482 and 11 of 4415 deliveries over two
 *          duplex soaks).
 *
 *          The detect bits are what tell such a frame from the chip's
 *          record of an earlier reception read with the two buffer
 *          pointers on one buffer (DW1000.md, "With the buffer pointers
 *          aligned"), which carries RXFCG without LDEDONE too and is no
 *          frame at all.
 *
 *          The word means a cut only while the LDE runs: with LDERUNE
 *          clear every good frame carries it, so the caller asks
 *          whether the LDE was loaded before it asks this.
 *
 * @param[in]  status   a SYS_STATUS word
 */
static inline bool _dw1000_rx_lde_pending(uint32_t status) {
    return (status & DW1000_FLG_SYS_STATUS_RXFCG) &&
	   ! (status & DW1000_FLG_SYS_STATUS_LDEDONE) &&
	   (status & (DW1000_FLG_SYS_STATUS_RXPRD  |
		      DW1000_FLG_SYS_STATUS_RXSFDD |
		      DW1000_FLG_SYS_STATUS_RXPHD));
}


// A frame whose pass is due: RXFCG, double buffered the chip's stale
// record excepted. Single buffered there is no such record: the pass's
// status write clears RXFCG (UM 7.2.17), so RXFCG standing is a frame,
// its detect bits possibly cleared by an error's clear after it landed.
// Not RXDFR: UM 7.2.17 (p. 88) raises it for a frame that failed its FCS
// too, beside RXFCE, and alone when the LDE is not running; the receiver
// enable clears it. A start made over either is not written over a frame
// to report.
static inline bool _dw1000_rx_frame_due(const dw1000_t *dw,
					 uint32_t status) {
    return (status & DW1000_FLG_SYS_STATUS_RXFCG) &&
	   ! (dw->config->dblbuff && _dw1000_rx_stale(status));
}

// Double buffered, an RXFCE @p status shows bare: the pointers on one
// buffer, no RXFCG and no detect bit (RXPRD, RXSFDD, RXPHD). Either the
// chip's record of a failed reception handled already
// (_dw1000_rx_fce_record()) or one never reported
// (_dw1000_rx_fce_unreported()): only dw->rx_fce_handled tells them.
static inline bool _dw1000_rx_fce_bare(const dw1000_t *dw,
				       uint32_t status) {
    return dw->config->dblbuff &&
	   (status & DW1000_FLG_SYS_STATUS_RXFCE) &&
	   ! (status & (DW1000_FLG_SYS_STATUS_RXFCG  |
			DW1000_FLG_SYS_STATUS_RXPRD  |
			DW1000_FLG_SYS_STATUS_RXSFDD |
			DW1000_FLG_SYS_STATUS_RXPHD)) &&
	   (((status & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
	    ((status & DW1000_FLG_SYS_STATUS_ICRBP) != 0));
}

// Double buffered, whether the RXFCE @p status shows is the chip's
// record of a failed reception, not an error to report: bare
// (_dw1000_rx_fce_bare()), and an RXFCE reported by a pass or dropped by
// a TRXOFF with no receiver enabled since (dw->rx_fce_handled). No
// status write clears it; the next enable resets it (DW1000.md, "With
// the buffer pointers aligned"). The bits alone do not say it: a frame
// that fails its CRC after a pass's early enable and before that pass's
// clear of the detect bits reads the same, and was never reported.
static inline bool _dw1000_rx_fce_record(const dw1000_t *dw,
					  uint32_t status) {
    return dw->rx_fce_handled && _dw1000_rx_fce_bare(dw, status);
}

// Double buffered, whether the RXFCE @p status shows is a failed
// reception never reported whose detect bits a pass's clear took: bare
// (_dw1000_rx_fce_bare()), with no RXFCE handled since the last enable
// (dw->rx_fce_handled clear). A pass reports it; an enable would clear
// it (UM 7.2.17). _dw1000_rx_error_due() does not see it, judging RXFCE
// by its detect bits.
static inline bool _dw1000_rx_fce_unreported(const dw1000_t *dw,
					     uint32_t status) {
    return ! dw->rx_fce_handled && _dw1000_rx_fce_bare(dw, status);
}


// Double buffered, a good frame's receive events cleared, the pass's
// before rx_ok and a polling host's at its acknowledgement: @p clear
// inside the masked window (UM §4.3.3, figure 14).
//
// With the receiver @p up again on the other buffer, the swinging bits
// of the host's buffer do not take a clear, and the toggle that follows
// moves the host off them (DW1000.md, "With the buffer pointers
// aligned"). With @p both_held, the receiver may have taken the next
// frame in already, and a clear of the swinging bits wipes that newer
// frame's (DW1000.md, "With both buffers held, a status clear of the
// swinging bits wipes the newer frame's"): the toggle would land the
// host on a buffer with nothing to report and the chip idle for good.
// Either way RXDFR, RXFCG and LDEDONE are left out. The toggle lands the
// host on the other buffer: with the receiver down its swinging group
// stays out of the mask the clear restores (_dw1000_irq_mask_write())
// and comes back with the enable; up, the whole mask is restored.
static void _dw1000_rx_frame_clear(dw1000_t *dw, uint32_t clear, bool up,
				   bool both_held) {
    if (up || both_held)
	clear &= ~(DW1000_FLG_SYS_STATUS_RXDFR |
		   DW1000_FLG_SYS_STATUS_RXFCG |
		   DW1000_FLG_SYS_STATUS_LDEDONE);
    dw->rx_irq_held = up ? 0 : 1;
    _dw1000_rx_clear_status_dblbuff(dw, clear);
}

// Double buffered, a good frame's buffer handed back to the chip once it
// is read out, the pass's after rx_ok and a polling host's after the
// clear: HRBPT, unless RXOVRR stands. True when the overrun was
// recovered instead.
//
// UM §4.3.3 (figure 14): RXOVRR is tested after the read-out and before
// the toggle. A second frame may have landed and a third overrun while
// the frame was read, and HRBPT is what clears RXOVRR (§4.3.5,
// §7.2.17): toggling over it would erase the evidence and leave the
// receiver in the "errored state which may persist" (§4.3.5).
//
// @p toggled, when not NULL, takes SYS_STATUS right after the toggle,
// for a bench trace (DW1000_WITH_DEBUG).
static bool _dw1000_rx_release(dw1000_t *dw, bool both_held,
			       uint32_t *toggled) {
    const uint32_t ovrr =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (ovrr & DW1000_FLG_SYS_STATUS_RXOVRR) {
	_dw1000_rx_overrun_recover(dw, ovrr);
	return true;
    }

    // UM §7.2.15: only the last byte of SYS_CTRL, where HRBPT lives
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
		       (1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24)));
    if (toggled != NULL)
	*toggled = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				      DW1000_OFF_NONE);

    // Both buffers were held and the receiver is down: the host is now
    // on the newer frame, which raised its interrupt under the first and
    // raises no other. The swinging group, held out of the mask with the
    // receiver down, is unmasked for it, so that the line calls for the
    // pass that reports it. Only for a frame read there: a released
    // buffer's bits, which carry no detect bit, would hold the line up
    // for nothing. One status read and one SYS_MASK write, with both
    // buffers held.
    if (both_held && dw->rx_irq_held) {
	const uint32_t next =
	    _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
	if (_dw1000_rx_frame_due(dw, next))
	    _dw1000_rx_irq_release(dw);
    }
    return false;
}


// An owed receiver reset (rx_reset_due) is written by a start only with
// no frame held: what the UM §4.1.6 reset does beside an unread frame
// is not documented (INVESTIGATE.md, entry 8). Held: the frame being
// read out (rx_held), or one whose pass is due in the buffer the host
// is on. The start then waits for that pass, whose end makes it, and
// the swinging group is unmasked for it, or no line calls for it. One
// status read, outside rx_ok, the receiver off; none when @p status is
// a word read with the receiver off already (not 0).
static bool _dw1000_rx_reset_waits_on(dw1000_t *dw, uint32_t status) {
    if (dw->rx_held)
	return true;
    if (status == 0)
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (! _dw1000_rx_frame_due(dw, status))
	return false;
    _dw1000_rx_irq_release(dw);
    return true;
}

static bool _dw1000_rx_reset_waits(dw1000_t *dw) {
    return _dw1000_rx_reset_waits_on(dw, 0);
}


// Up already, WAIT4RESP's doing: a recorded start is spent, and its
// delay with it, or a later enable would wait for a stale time
static inline void _dw1000_rx_want_spent(dw1000_t *dw) {
    dw->rx_want_mode = DW1000_RX_IMMEDIATE;
    if (dw->rx_want == DW1000_RX_WANT_ONCE)
	dw->rx_want = DW1000_RX_WANT_NONE;
}


/**
 * @internal
 * @brief Put the receiver back where the policy and the host want it
 *
 * @details The one place dw1000_process_events() enables the receiver on
 *          the policy's behalf (DESIGN.md, "The receiver policy, and the
 *          send the chip never began"): the state says whether anything
 *          has it up, and dw->rx_want what the host has asked for:
 *          KEEP, the standing ask of cfg->rx_keep_on, which no enable
 *          spends, or ONCE, a dw1000_rx_start() that came over a send
 *          on the air and is spent here. Nothing of the double buffer is
 *          decided here: the RXENAB the good-frame branch writes is the
 *          buffer's, and the re-enable the TXFRS branch owes a WAIT4RESP
 *          receiver is that receiver's.
 *
 *          Called at the end of the pass, and in the timeout and error
 *          branches once the UM 4.1.6 reset is applied or owed and
 *          before the callback, where the receiver being down costs
 *          preambles. An owed reset beside a frame held leaves the ask
 *          standing for that frame's pass (_dw1000_rx_reset_waits()). One
 *          difference follows from that second use: a start recorded
 *          over a send (ONCE) with the policy off is honoured
 *          in those two branches, rather than at the end of the
 *          pass, in the one case that can reach them with the
 *          transmitter free, namely that send's completion sitting in
 *          the same status word. The receiver ends the pass in the same
 *          place either way; the enable is written before the callback
 *          instead of after it.
 *
 * @param[in]  dw       driver context
 *
 * @return what _dw1000_rx_start() answered for the enable written, or 0
 *         when none was: 1 for a delayed start the chip found late and
 *         started at once, @p DW1000_RX_ERR_TOO_LATE for one it left
 *         down under @p DW1000_RX_IDLE_ON_DELAY_ERROR. Only a start
 *         recorded over a send is delayed here, so anything but 0 is
 *         that start's delay dropped.
 */
static int _dw1000_rx_reconcile(dw1000_t *dw) {
    if ((dw->rx_want != DW1000_RX_WANT_NONE) && _dw1000_rx_up(dw))
	_dw1000_rx_want_spent(dw);
    if ((dw->state == DW1000_STATE_IDLE) &&
	(dw->rx_want != DW1000_RX_WANT_NONE)) {
	// An owed reset waits for a held frame's pass, the ask kept for
	// the end of that pass (_dw1000_rx_reset_waits())
	if (dw->rx_reset_due && _dw1000_rx_reset_waits(dw))
	    return 0;
	const int8_t mode = dw->rx_want_mode;
	dw->rx_want_mode = DW1000_RX_IMMEDIATE;  // the first enable only
	if (dw->rx_want == DW1000_RX_WANT_ONCE)
	    dw->rx_want = DW1000_RX_WANT_NONE;  // spent; KEEP stands
	// A delayed start recorded over the send waits for the time it
	// was asked for, not the DX_TIME the host may have set since
	if (mode & DW1000_RX_DELAYED_START)
	    dw1000_txrx_set_time(dw, dw->rx_want_dx);
	return _dw1000_rx_start(dw, mode, false);
    }
    return 0;
}

/* The receiver put back by a call that leaves the transceiver idle with
 * nothing on the air and no completion to come: a refused send, a
 * delayed start cancelled as too late, dw1000_configure()'s TRXOFF, a
 * polling host's dw1000_tx_clear_status_done() and
 * dw1000_rx_clear_status_done().
 *
 * Outside a pass no pass is due for it, so IDLE with rx_want set means
 * a receiver the host wants and nothing will bring up: KEEP, the
 * policy's standing ask, or ONCE, a start recorded over a send whose
 * completion was taken over or will never come. It is made here, as
 * the end of a pass would make it (_dw1000_rx_reconcile()). A delayed
 * start found late is reported as the pass reports it: rx_error with
 * HPDWARN alone.
 *
 * Inside a pass (dw->rx_pass) the receiver is the pass's, which holds
 * it down until every callback has run: an enable written from rx_ok
 * would land on the buffer the host is reading. Only a caller that took
 * down itself (@p own) a receiver the policy keeps on puts it back
 * there.
 *
 * Double buffered, that receiver is not put back while both buffers are
 * held: ICRBP is then back on the buffer rx_ok reads, and a frame the
 * receiver took there would overrun both (UM §4.3.5). The end of the
 * pass enables it, after the toggle. One status read, paid inside rx_ok
 * only.
 *
 * Single buffered, a frame landed and not yet reported sits in the one
 * buffer and its pass is due (_dw1000_rx_frame_due()): the restart is
 * left to that pass, after the frame is read, an enable now being
 * written over it. One status read, paid only where a restart is owed.
 *
 * Outside a pass, a receiver the state has up (a polling host's
 * dw1000_tx_clear_status_done() leaving WAIT4RESP's) spends a start
 * recorded over the send, as the completion's pass does: left recorded,
 * the acknowledgement of the response would enable a second receiver.
 * Not once that receiver has stopped on a frame, an error or a timeout:
 * the start then brings the receiver back, as the pass does for a
 * frame beside the completion. One status read, paid only there.
 */
void _dw1000_rx_restore(dw1000_t *dw, bool own) {
    if (dw->rx_want == DW1000_RX_WANT_NONE)
	return;
    if (! dw->rx_pass && _dw1000_rx_up(dw) &&
	! (_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	   (DW1000_FLG_SYS_STATUS_RXFCG     | DW1000_FLG_SYS_STATUS_RXDFR |
	    DW1000_MSK_SYS_STATUS_ALL_RX_ERR | DW1000_MSK_SYS_STATUS_ALL_RX_TO)))
	_dw1000_rx_want_spent(dw);
    if (dw->state != DW1000_STATE_IDLE)
	return;
    // Inside a pass only a double buffered receiver the send took down
    // is put back here, its frame being in the other buffer. Single
    // buffered, a receiver the state still calls up may be the one a
    // frame beside a WAIT4RESP completion stopped, whose buffer the
    // host is reading: the pass's last reconcile restarts it instead.
    if (dw->rx_pass && !(own && dw->config->dblbuff &&
			 (dw->rx_want == DW1000_RX_WANT_KEEP)))
	return;
    if (! dw->config->dblbuff &&
	_dw1000_rx_frame_due(dw, _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
						DW1000_OFF_NONE)))
	return;
    if (dw->rx_pass) {
	// Inside rx_ok, the pointers on one buffer: both are held
	if (dw->rx_held) {
	    const uint32_t status =
		_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
	    if (((status & DW1000_FLG_SYS_STATUS_ICRBP) != 0) ==
		((status & DW1000_FLG_SYS_STATUS_HSRBP) != 0))
		return;
	}
	(void)_dw1000_rx_start(dw, DW1000_RX_IMMEDIATE, true);
	return;
    }
    if ((_dw1000_rx_reconcile(dw) != 0) && dw->config->cb.rx_error)
	dw->config->cb.rx_error(dw, DW1000_FLG_SYS_STATUS_HPDWARN);
}

static bool _dw1000_rx_error_due(uint32_t status, uint32_t mask);

uint32_t _dw1000_rx_configure_drops(dw1000_t *dw) {
    if (dw->rx_pass)
	return 0;
    const uint32_t status =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    // Double buffered with both buffers held (the pointers on one
    // buffer), the clear leaves the host's buffer's bits standing and
    // wipes the newer frame's (DW1000.md, "With both buffers held, a
    // status clear of the swinging bits wipes the newer frame's"): both
    // kept for their passes
    if (_dw1000_rx_frame_due(dw, status) &&
	! (dw->config->dblbuff &&
	   (((status & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
	    ((status & DW1000_FLG_SYS_STATUS_ICRBP) != 0))))
	return DW1000_MSK_SYS_STATUS_ALL_RX;
    // A CRC error kept standing for its pass, double buffered with the
    // swinging group held out of the mask (a send's hold, its
    // completion taken by no pass yet, WAIT4RESP's receiver having
    // taken the error): RXFCE raises no line, and the restore that
    // follows the TRXOFF would find it masked and enable over it,
    // unreported (_dw1000_rx_start()). The group is unmasked for it,
    // so that its pass comes and the start waits for it. One SYS_MASK
    // write, only there; no read of its own.
    if (dw->config->dblbuff && dw->rx_irq_held &&
	_dw1000_rx_error_due(status, DW1000_FLG_SYS_STATUS_RXFCE))
	_dw1000_rx_irq_release(dw);
    return 0;
}


/* Double buffered, the getters of DRX_RXPACC_NOSAT, DRX_CAR_INT and
 * LDE_THRESH read these samples: the three are absent from UM table 7,
 * one live instance each, overwritten by the next reception. Taken for
 * a frame, good or failed, before the receiver is enabled again.
 *
 * With @p lost they are not the frame's: it is the older of two, both
 * buffers held, the live registers already the newer frame's, or the
 * driver enabled the receiver over it under RXAUTR before its pass
 * (dw->rx_enabled_over), and what an enable does to the three the
 * manual does not say (RXAUTR's re-enable clears the integrator,
 * DW1000.md). Nothing is read; the getters report them unknown
 * (dw1000.h). Also taken by _dw1000_rx_start() for the frame it
 * enables over (dw->rx_live_kept).
 *
 * With RXAUTR set, double buffered, the chip's own re-enable has cleared
 * DRX_CAR_INT and DRX_RXPACC_NOSAT before any pass can read them, or a
 * reception since has written its own (DW1000.md, "RXAUTR clears the
 * carrier integrator" and "RXAUTR clears DRX_RXPACC_NOSAT"): neither
 * is read, and both are reported lost, on every frame. LDE_THRESH is
 * still read: the re-enable does not clear it (DW1000.md).
 */
static void
_dw1000_rx_sample_live(dw1000_t *dw, bool lost)
{
    dw->rx_live_lost = lost;
    if (lost) {
	dw->rxpacc_nosat = 0;
	dw->car_int      = 0;
	dw->lde_thresh   = 0;
	return;
    }
    if (dw->config->dblbuff && dw->config->rxauto) {
	dw->rxpacc_nosat = 0;
	dw->car_int      = 0;
    } else {
	dw->rxpacc_nosat = _dw1000_reg_read16(dw, DW1000_REG_DRX_CONF,
					      DW1000_OFF_DRX_RXPACC_NOSAT);
	dw->car_int      = _dw1000_rx_read_car_int(dw);
    }
    dw->lde_thresh   = _dw1000_reg_read16(dw, DW1000_REG_LDE_IF,
					  DW1000_OFF_LDE_THRESH);
}

// A good frame (RXFCG): read out, reported through rx_ok, and double
// buffered the host side buffer released.
//
// Returns the status word as the rest of the pass is to see it (AAT
// taken out when the frame did not ask for an acknowledgement), and
// sets *processed when the read-out ended on an overrun, which leaves
// no bit in that word.
static uint32_t _dw1000_event_rx_frame(dw1000_t *dw, uint32_t status,
				       bool tx_completed, bool *processed) {
    const dw1000_config_t *cfg = dw->config;

    // Clear all receive status bits
    uint32_t clear = DW1000_MSK_SYS_STATUS_ALL_RX_GOOD;

    // This frame's re-arm stamp, if the pass writes its RXENAB below
    dw->rx_rearm_time = DW1000_RX_REARM_NONE;

    // Whether the pass enabled the receiver again for the next frame
    bool rearmed = false;

    // Whether a start's enable over this frame stands for that
    // re-enable (rx_live_kept), the receiver still booked up
    bool enabled_over = false;

    // Double buffered, a frame shown with the two buffer pointers on one
    // buffer: the chip has wrapped back onto the buffer the host is on,
    // a second frame in the other, both held (DW1000.md, "With both
    // buffers held, a status clear of the swinging bits wipes the newer
    // frame's"). The chip's record of an earlier reception reads the
    // same way without the detect bits and never gets here
    // (_dw1000_rx_stale()), nor does the frame whose LDE run was cut.
    bool both_held = cfg->dblbuff &&
	(((status & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
	 ((status & DW1000_FLG_SYS_STATUS_ICRBP) != 0));

    // UM §4.3.3: double buffered, the frame sits in the host side
    // buffer and the receive registers are read from it, so the
    // receiver is re-enabled right away and the next frame lands in the
    // other buffer during the read-out. The pointers are not synced
    // here (the host side one still designates the buffer being read);
    // it is toggled once the callback returns, below. rx_ok must
    // therefore NOT re-enable the receiver.
    if (cfg->dblbuff) {
	// Sampled while they belong to this frame, before the receiver
	// is re-enabled; with both held they belong to the newer one,
	// and after an enable over this frame to no one known. Kept
	// from the enable over it, they are its own (_dw1000_rx_start()).
	if (dw->rx_live_kept)
	    dw->rx_live_lost = 0;
	else
	    _dw1000_rx_sample_live(dw, both_held || dw->rx_enabled_over);

	// Not over a transmission: this frame arrived before the send
	// and the chip is in TX, so the receiver is not enabled on top
	// of it; the completion's pass re-arms it. Beside a completion
	// in this same word the send is over.
#if DW1000_WITH_DEBUG
	const bool enable_late = ! cfg->rx_enable_early;
#else
	const bool enable_late = true;
#endif
	// Nor with both buffers held, RXAUTR clear: ICRBP is back on the
	// buffer the read-out below and rx_ok read, and a frame the
	// receiver took there would overrun both (UM §4.3.5). Not under
	// RXAUTR, which enables the receiver by itself (UM §7.2.6). Nor
	// while a receiver reset is owed, or with an error or a timeout in
	// this word, whose branch below owes one: the reset is written
	// before the enable, by a start, with no frame held
	// (_dw1000_rx_reset_waits()). Nor after a start written over this
	// frame (rx_live_kept) whose receiver a TRXOFF has taken down
	// since (an idle, a send's): that receiver may have taken a
	// failed frame in the other buffer, its RXFCE not in this word,
	// and an enable here would clear it unreported (UM 7.2.17). Each
	// is taken as beside a completion, the receiver enabled at the
	// end of the pass, after the toggle: the reset, then the buffer
	// pointer sync; that start finds the RXFCE the toggle lands on
	// (_dw1000_rx_fce_unreported()).
	const bool held_off = ! _dw1000_tx_pending(dw) &&
	    ((both_held && ! cfg->rxauto) || dw->rx_reset_due ||
	     (dw->rx_live_kept && ! _dw1000_rx_up(dw)) ||
	     (status & (DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
			DW1000_MSK_SYS_STATUS_ALL_RX_TO)));
	if ((tx_completed && enable_late) || held_off) {
	    // Beside the send's own completion the frame is taken for
	    // the response the send may have expected (a frame from
	    // before the send cannot be told from it here), and the
	    // receiver is enabled at the end of the pass instead of
	    // here, through _dw1000_rx_start() and the buffer pointer
	    // sync it runs first: an enable written here with the
	    // toggle after it leaves the host pointer off the chip's
	    // buffer under a live receiver, which loses the next frame
	    // unread and the one after to an overrun (DW1000.md, "A
	    // buffer toggle that moves the host off the chip's buffer
	    // under a live receiver"). The read-out below runs with the
	    // receiver off. rx_enable_early is the bench knob for the
	    // other placement.
	    //
	    // IDLE, and the WAIT4RESP of a TX_W4R send consumed with it:
	    // nothing is waited for once the response is reported, and
	    // the receiver the end of the pass puts back is the driver's.
	    // That WAIT4RESP receiver is up on the chip (the completion
	    // booked RX_W4R) and is taken down first, the events kept, so
	    // that the IDLE is the chip's too: left up, a send made from
	    // this pass's callbacks would find the state IDLE, skip its
	    // own idle, and write its start into a listening receiver,
	    // which drops it.
	    // A frame that receiver took since the status read leaves both
	    // buffers held: the word the TRXOFF's mask hold read, the
	    // receiver off, says so (rx_off_status). Taken for both held
	    // from here, the clear below spares that frame's swinging bits
	    // and the toggle after rx_ok lands the host on it, one toggle
	    // for the one frame reported. The samples taken above may be
	    // that newer frame's: reported lost. No read of its own, but
	    // with the swinging group held already (a send made after the
	    // receiver went down), where the TRXOFF reads nothing: one
	    // status read then.
	    if (dw->state == DW1000_STATE_RX_W4R) {
		_dw1000_txrx_off(dw, 0);
		const uint32_t off = (dw->rx_off_status != 0)
		    ? dw->rx_off_status
		    : _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
					 DW1000_OFF_NONE);
		if (! both_held &&
		    (((off & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
		     ((off & DW1000_FLG_SYS_STATUS_ICRBP) != 0))) {
		    both_held = true;
		    dw->rx_live_kept = 0;
		    _dw1000_rx_sample_live(dw, true);
		}
	    }
	    _dw1000_state_rx_retake(dw);
	    if (dw->rx_want != DW1000_RX_WANT_KEEP)
		dw->rx_want = DW1000_RX_WANT_ONCE;
	} else if (! _dw1000_tx_pending(dw)) {
	    // Under RXAUTR, the receiver up through the frame (the state
	    // says so: no TRXOFF since), the chip has enabled it again by
	    // itself (UM 7.2.6 (a), double buffered): no RXENAB is written,
	    // which would cut a reception begun since and clear what landed
	    // after the status read (UM 7.2.14, 7.2.17). Booked as the chip
	    // has it, RX; no re-arm stamp, there being no write to date. A
	    // receiver a call took down since (IDLE) is enabled as before.
	    //
	    // RXAUTR clear, a start written over this frame since it
	    // landed (rx_live_kept), the receiver still booked up: that
	    // enable already put the receiver on the other buffer, the
	    // early enable's job. No RXENAB is written either: an error or
	    // a timeout that receiver has taken since stands in the other
	    // buffer, where this word does not show it, and an enable would
	    // clear it unreported (UM 7.2.17). The toggle below hands that
	    // buffer to the host and its own pass reports it. Not after a
	    // delayed start (rx_delayed), which may still wait for its
	    // time, the other buffer's record of an earlier reception
	    // standing until it is taken: enabled as before.
	    enabled_over = dw->rx_live_kept && ! dw->rx_delayed &&
			   _dw1000_rx_up(dw);
	    if (! (cfg->rxauto && _dw1000_rx_up(dw)) && ! enabled_over) {
		_dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
				    DW1000_FLG_SYS_CTRL_RXENAB);
		dw->rx_fce_handled = 0;
		// For the probe: dated right after the write, never before
		if (cfg->rx_rearm_stamp)
		    dw->rx_rearm_time = dw1000_get_system_time(dw);
	    }
	    _dw1000_state_rx_started(dw);
	    dw->rx_delayed = 0;
	    rearmed = true;
	}

	// From here to the toggle below the host side buffer belongs
	// to this frame and to whoever reads it out, the rx_ok
	// callback included. _dw1000_rx_sync_dblbuff() honours this.
	dw->rx_held = 1;
    }

    // Read frame info
    //   and deduce length and ranging
    size_t length;
    bool   ranging;
    dw1000_rx_get_frame_info(dw, &length, &ranging);
	    
    // HOTFIX: From the official deca_device.c:
    //   "Because of a previous frame not being received properly,
    //    AAT bit can be set upon the proper reception of a frame not
    //    requesting for acknowledgement (ACK frame is not actually
    //    sent though). If the AAT bit is set, check ACK request bit
    //    in frame control to confirm"
    //
    // The first two octets are read as an IEEE 802.15.4 frame control
    // field without a check, soundly: §7.2.17 sets AAT only for a frame
    // the chip itself parsed and accepted under frame filtering, and
    // has it "automatically cleared by the next receiver enable", so
    // it cannot be left over. The block costs nothing when AAT is
    // clear, which is why no option guards it.
    if ((status & DW1000_FLG_SYS_STATUS_AAT) &&
	(length >= (2 + DW1000_CRC_LENGTH))) {
	// Assuming IEEE802.15.4-2011 compliant frames
	// Get report frame control
	//  (First 2 bytes of the received frame)
	uint8_t fctrl[2];
	dw1000_rx_read_frame_data(dw, fctrl, sizeof(fctrl), 0);

	if ((fctrl[0] & 0x20) == 0) { 
	    // Clear AAT status
	    clear  |=  DW1000_FLG_SYS_STATUS_AAT;
	    status &= ~DW1000_FLG_SYS_STATUS_AAT;
	}
    }

    // The receiver this frame came through was the one WAIT4RESP had
    // armed: RX_W4R to RX. Not over a send on the air, whose WAIT4RESP
    // is still to come, nor for the RX_W4R this pass's own completion
    // booked: that receiver went up after this frame, and has to reach
    // _dw1000_event_tx_done() as such, for tx_done
    // (dw1000_tx_is_expecting_response()) and for the receiver reset
    // owed under UM §4.1.6.
    //
    // Single buffered, an RX_W4R booked by a completion taken outside a
    // pass (dw->rx_w4r_taken) stays as well: this frame may have stood
    // unreported from before the send, WAIT4RESP's receiver up behind
    // it, and nothing in the status word tells that frame from the
    // response. A state that calls the chip idle over a receiver that
    // listens has the next send's start dropped; one that calls the
    // receiver up over an idle chip costs that send its idle. Unless no
    // receiver had been up since the flags were known clear when the
    // send was made, RXAUTR and AUTOACK off (dw->rx_w4r_alone): the
    // frame then came through WAIT4RESP's receiver, the only one enabled
    // since, and is booked as any frame.
    const bool w4r_kept = ! cfg->dblbuff && dw->rx_w4r_taken &&
			  ! dw->rx_w4r_alone &&
			  (dw->state == DW1000_STATE_RX_W4R);
    const bool beside   = tx_completed || w4r_kept;
    dw->rx_w4r_taken = 0;               // the next frame is the response
    _dw1000_state_rx_answered(dw, beside);

    // Effectively clearing status
    //   In double buffered mode the bits being cleared are part of
    //   the swinging set and glitch as they go, so the interrupts
    //   are masked around the write (UM §4.3.3, figure 14)
    if (cfg->dblbuff) {
	// The receiver is up when re-enabled above, RXAUTR clear leaving
	// the chip idle once a next frame is in; both buffers held on
	// entry, the receiver was left down beside a completion or over a
	// send. After a start's enable over it, the detect bits are left
	// standing: that receiver may have taken a failed frame since, its
	// RXFCE in the other buffer, and those bits are what tells it from
	// the chip's record of a reported one once the toggle lands the
	// host there (_dw1000_rx_error_due())
	if (enabled_over)
	    clear &= ~(DW1000_FLG_SYS_STATUS_RXPRD  |
		       DW1000_FLG_SYS_STATUS_RXSFDD |
		       DW1000_FLG_SYS_STATUS_RXPHD);
	_dw1000_rx_frame_clear(dw, clear, rearmed, both_held);
#if DW1000_WITH_DEBUG
	dw->dbg_pass[1] = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
					     DW1000_OFF_NONE);
#endif
    } else {
	_dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS,
			    DW1000_OFF_NONE, clear);
    }

    // Single buffered, the chip is idle once the frame is in, and the
    // callback may enable the receiver again: said before it runs, so
    // that a start it makes is what stands afterwards. Not over a send
    // still on the air. Nor over the RX_W4R this pass's completion
    // booked: the chip has that WAIT4RESP receiver up, and the state
    // must say so for tx_done and for the reset owed under UM §4.1.6;
    // written over with IDLE, the next send would go into a listening
    // receiver, where the chip drops it.
    if (! cfg->dblbuff)
	_dw1000_state_rx_frame_in(dw, beside);

    // Call the corresponding callback if present
#if DW1000_WITH_PROFILING_SPI
    _dw1000_spi_profile_rx_ok(dw, length);
#endif
    if (cfg->cb.rx_ok) {
	cfg->cb.rx_ok(dw, status, length, ranging);
    }
#if DW1000_WITH_PROFILING_SPI
    _dw1000_spi_profile_rx_ok_done(dw);
#endif

    // The RX_W4R kept over a completion taken outside a pass, when the
    // host wants the receiver: left there, the reconcile at the end of
    // the pass would take WAIT4RESP's one-shot receiver for still
    // listening, and when this frame was its response it is down. IDLE
    // once the callback has run, so that the reconcile enables it; a
    // callback that sent or started the receiver has moved the state on.
    if (w4r_kept && (dw->state == DW1000_STATE_RX_W4R) &&
	(dw->rx_want != DW1000_RX_WANT_NONE))
	_dw1000_state_rx_retake(dw);

    // Toggle the Host side Receive Buffer Pointer
    if (cfg->dblbuff) {
	// The read-out is over: the buffer may be released, and the
	// pointers may be aligned again by whoever needs to.
	dw->rx_held = 0;

	// An overrun recovered in place of the toggle is reported, and
	// leaves no bit in the word returned
#if DW1000_WITH_DEBUG
	uint32_t *const toggled = &dw->dbg_pass[2];
#else
	uint32_t *const toggled = NULL;
#endif
	if (_dw1000_rx_release(dw, both_held, toggled))
	    *processed = true;
    }

    return status;
}


// A completed send (TXFRS): what the completion owes the receiver and
// the host. Its state, its TX events and its forced TX clock were
// settled at the top of the pass.
static void _dw1000_event_tx_done(dw1000_t *dw, uint32_t status,
				  bool tx_completed) {
    const dw1000_config_t *cfg = dw->config;

    // HOTFIX: UM §5.4: Transmit and automatically wait for response
    //   "If the response that is received is a frame requesting an
    //    acknowledgement frame, the DW1000 will transmit the ACK if
    //    automatic acknowledge is enabled, but the receiver will
    //    re-enable following the transmission of the ACK. Depending
    //    on host response times this may allow the
    //    acknowledge-requesting frame to be overwritten, or other
    //    behaviour such as receiver timeouts resulting from the
    //    device being in the RX state rather than in IDLE."
    //
    //  => Force returning to IDLE state (RX off),
    //     if "Automatic Acknowledge Trigger" (AAT) and
    //        "Wait for Response" (wait4resp)
    //
    // UM §7.2.17 adds that AAT "should be ignored" when automatic
    // acknowledgement is not enabled: with frame filtering on, a
    // frame carrying the ACK request bit latches AAT though no ACK
    // is sent. Hence the AUTOACK test: without it a response sent
    // with DW1000_TX_RESPONSE_EXPECTED would land here and tear
    // down the receiver WAIT4RESP had just armed.
    if((dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_AUTOACK) &&
       (status & DW1000_FLG_SYS_STATUS_AAT) &&
       (dw->state == DW1000_STATE_RX_W4R)) {
	// Turn off receiver, returning to IDLE state
	_dw1000_txrx_off(dw, DW1000_MSK_SYS_STATUS_ALL_TX     |
			     DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
			     DW1000_MSK_SYS_STATUS_ALL_RX_TO  |
			     DW1000_MSK_SYS_STATUS_ALL_RX_GOOD);
	// Reset in case a frame was already being received, the receiver
	// off; not beside a frame held, whose pass is owed it
	// (_dw1000_rx_reset_waits())
	if (_dw1000_rx_reset_waits(dw))
	    dw->rx_reset_due = 1;
	else
	    _dw1000_rx_reset(dw);
    }

    // A receiver reset owed from an error handled while this send was
    // on the air is applied here, before a response can arrive
    // (_dw1000_rx_reset_up()); the state stays RX_W4R for tx_done. Not
    // when this pass has already reported a frame beside the
    // completion: the response is in, the exchange over, and
    // re-enabling would leave the receiver listening after it; the
    // reset stays owed to the next start. Nor once the receiver has
    // stopped on a frame, an error or a timeout since @p status was
    // read: _dw1000_rx_reset_up() turns it off first, then reads the
    // status once more, so nothing lands after that read, and leaves
    // what landed to the next pass, the enable unwritten. One status
    // read, paid only where the reset is owed, as
    // dw1000_tx_clear_status_done() pays it.
    if (dw->rx_reset_due && (dw->state == DW1000_STATE_RX_W4R) &&
	! (status & DW1000_FLG_SYS_STATUS_RXFCG))
	(void)_dw1000_rx_reset_up(dw);

    // Call the corresponding callback if present
    if (cfg->cb.tx_done) {
	cfg->cb.tx_done(dw, status);
    }

    // Single buffered, a frame reported beside this send's own
    // completion is taken for the response, as double buffered: the
    // RX_W4R kept for the owed reset and for tx_done is over once both
    // have run. Left in RX_W4R, the reconcile at the end of the pass
    // would take WAIT4RESP's one-shot receiver for still listening:
    // rx_keep_on would stop listening, and a start the host recorded
    // over the send (ONCE) would be spent on a receiver that is down.
    // Only when something is asked: with nothing asked, the receiver is
    // left as the chip left it.
    if (! cfg->dblbuff && tx_completed &&
	(status & DW1000_FLG_SYS_STATUS_RXFCG) &&
	(dw->state == DW1000_STATE_RX_W4R) &&
	(dw->rx_want != DW1000_RX_WANT_NONE))
	_dw1000_state_rx_retake(dw);
}


bool dw1000_process_events(dw1000_t *dw) {
    const dw1000_config_t *cfg = dw->config;

    // The receiver is this pass's to put back from here to its last
    // enable: a call made from a callback leaves it to that enable
    // (_dw1000_rx_restore())
    dw->rx_pass = 1;

#if DW1000_WITH_PROFILING_SPI
    // Every transfer of the pass, its kind known only at its end
    const uint8_t spi_outer = _dw1000_spi_profile_open(dw, DW1000_SPI_AT_PASS);
#endif

    // Set for events that are handled and reported but do not survive in
    // the status word returned below: the overrun, whose bits are
    // stripped from it once handled, and the frame whose LDE run a
    // TRXOFF cut, whose RXFCG is stripped the same way.
    bool processed = false;
    
    // UM §7.2.17: System Event Status Register
    // It's a 5 bytes register, the last byte contain low-status information
    // ( TXPUTE | RXPREJ | RXRSCS ) we won't read it.
    uint32_t status =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);

    // The word as read: the timeout and error branches clear no bit it
    // does not carry, an event landed since being the next pass's
    const uint32_t status_read = status;
#if DW1000_WITH_DEBUG
    dw->dbg_pass[0] = status;
    dw->dbg_pass[1] = dw->dbg_pass[2] = 0;
#endif

    // A send in progress that the chip does not show, past its airtime,
    // never began: cleared and reported here, so that the receive side
    // below stops treating it as on the air
    if (_dw1000_tx_pending(dw) && _dw1000_tx_dropped(dw, status))
	processed = true;

    // The completion this word carries, booked into the state before
    // anything else reads it (DESIGN.md, "One state, one table"): the
    // chip has left TX the moment TXFRS is up, so "is a send on the
    // air" is a question about the state alone for every branch below.
    const bool tx_completed = _dw1000_tx_pending(dw) &&
	                      (status & DW1000_FLG_SYS_STATUS_TXFRS);
    if (tx_completed) {
	_dw1000_state_tx_done(dw);      // IDLE, or RX_W4R: the chip's own
	dw->tx_suspect = 0;
    }

    // What the completion owes the chip, paid before any callback of
    // this pass: a callback may start the next send, and the TX group
    // cleared after it would take that send's flags, the forced TX
    // clock released after it that send's Errata 1.4 §3.1 workaround.
    // (4 bytes of the 5 are written, UM §7.2.17.)
    if (status & DW1000_FLG_SYS_STATUS_TXFRS) {
	_dw1000_tx_complete(dw);
	dw->tx_kept = 0;                // reported below, through tx_done
    }

    // RX overrun (double buffered only), UM §4.3.3: a frame arrived
    // while both buffers were held. Recovered and reported as a
    // receive error (_dw1000_rx_overrun_recover()).
    if (cfg->dblbuff && (status & DW1000_FLG_SYS_STATUS_RXOVRR)) {
	_dw1000_rx_overrun_recover(dw, status);
	processed = true;

	// Nothing of the receive side is left to handle below
	status &= ~(DW1000_MSK_SYS_STATUS_ALL_RX_GOOD |
		    DW1000_MSK_SYS_STATUS_ALL_RX_ERR  |
		    DW1000_MSK_SYS_STATUS_ALL_RX_TO   |
		    DW1000_FLG_SYS_STATUS_RXOVRR);
    }

    // The frame whose LDE run was cut (DESIGN.md, under that title)
    //   RXFCG with LDEDONE clear and a detect bit: a TRXOFF terminated
    //   the reception after the payload and its CRC were in and before
    //   the leading edge run. The chip posts RXFCG all the same and
    //   never LDEDONE, so there is nothing to wait for (DW1000.md, "A
    //   TRXOFF between RXFCG and LDEDONE leaves the frame without its
    //   timestamp, and the IC pointer where it was"). RX_TIME still
    //   holds the previous frame's stamp, so the frame is reported
    //   through rx_error and no payload is offered: handed over as a
    //   good one it is a wrong distance or clock offset, silently.
    //
    //   Only with the LDE loaded: with LDERUNE clear the chip posts
    //   every good frame this way, and tested here each would go to
    //   rx_error and none to rx_ok.
    const bool lde_cut = cfg->lde_loading &&
			 _dw1000_rx_lde_pending(status);

    // The word the host is handed for it, kept before the strip below:
    // RXFCG set with LDEDONE clear and a detect bit is what tells this
    // error from every other, and no other word carries it.
    const uint32_t lde_cut_status = status;

    if (lde_cut) {
#if DW1000_WITH_DEBUG
	// Frames reported as a cut, for a bench to count against the
	// deliveries of the same run.
	dw->dbg_lde_cuts++;
#endif
	// Out of the word this pass works on, so neither the stale strip
	// nor the good-frame function runs for it; the error section
	// reports it, and rx_drop, carrying ALL_RX_GOOD since no frame
	// was reported, clears the bits on the chip. No HRBPT is written:
	// UM §4.3.2 moves ICRBP for "a new frame with good CRC" and the
	// cut run never got there, so the host pointer is on the buffer
	// the chip still owns and a toggle would move it off. The event
	// does not survive in the word returned below, so it is counted
	// here.
	status &= ~(DW1000_FLG_SYS_STATUS_RXFCG  |
		    DW1000_FLG_SYS_STATUS_RXDFR  |
		    DW1000_FLG_SYS_STATUS_LDEDONE);
	processed = true;
    }

    // Double buffered, the chip's record of an earlier reception is not a
    // frame (_dw1000_rx_stale()): taken out of the word, nothing reported
    if (cfg->dblbuff && _dw1000_rx_stale(status)) {
	status &= ~(DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_RXDFR |
		    DW1000_FLG_SYS_STATUS_LDEDONE);

	// The record stands only until a receiver enable is taken
	// (DW1000.md, "With the buffer pointers aligned"), so a state
	// that has the receiver up (RX) holds an enable the chip never
	// took, and the end of the pass, which enables only from IDLE,
	// would leave it down for good. Retaken as a frame beside a
	// completion is, so that the end of the pass starts it afresh.
	// Not over a send, nor over a delayed start still waiting for
	// its time, which leaves the record standing too.
	if ((dw->state == DW1000_STATE_RX) && ! dw->rx_delayed &&
	    ! _dw1000_tx_pending(dw)) {
	    _dw1000_state_rx_retake(dw);
	    if (dw->rx_want != DW1000_RX_WANT_KEEP)
		dw->rx_want = DW1000_RX_WANT_ONCE;
	}
    } else if (cfg->dblbuff && ! dw->rx_live_kept) {
	// No stale record: any delayed start written has been taken. Not
	// one written over the frame this word shows (rx_live_kept): that
	// start is the other buffer's, and its frame's branch decides
	dw->rx_delayed = 0;
    }

    // Double buffered, RXFCE with the pointers on one buffer and no
    // detect bit may be the chip's record of a failed reception, as RXFCG
    // is of a good one (_dw1000_rx_error_due()). It is that record only
    // when an RXFCE was reported by a pass or dropped by a TRXOFF and no
    // receiver has been enabled since (_dw1000_rx_fce_record()): taken
    // out of the word then, with the RXDFR and LDEDONE that went with
    // it, or that error is reported a second time, or reported after
    // the host dropped it.
    if (_dw1000_rx_fce_record(dw, status))
	status &= ~(DW1000_FLG_SYS_STATUS_RXFCE | DW1000_FLG_SYS_STATUS_RXDFR |
		    DW1000_FLG_SYS_STATUS_LDEDONE);

    // UM §7.2.17 (p. 88, the NOTE under RXDFR): RXDFR with neither RXFCG
    // nor RXFCE, and neither LDEDONE nor LDEERR, means the LDE code is
    // not loaded or not running. No frame to report: taken the errors'
    // route, the receiver down and reset, rx_error handed the word. Only
    // with the LDE loaded; the cut frame and the stale record are out of
    // the word by here, their RXDFR with them.
    const bool lde_absent = cfg->lde_loading &&
	((status & (DW1000_FLG_SYS_STATUS_RXDFR   |
		    DW1000_FLG_SYS_STATUS_RXFCG   |
		    DW1000_FLG_SYS_STATUS_RXFCE   |
		    DW1000_FLG_SYS_STATUS_LDEDONE |
		    DW1000_FLG_SYS_STATUS_LDEERR)) ==
	 DW1000_FLG_SYS_STATUS_RXDFR);
    if (lde_absent)
	processed = true;

    // Handle RX good frame event (RXFCG: everything is ok)
    if (status & DW1000_FLG_SYS_STATUS_RXFCG)
	status = _dw1000_event_rx_frame(dw, status, tx_completed, &processed);

    // An enable written over a frame standing marks that frame, which
    // this word has reported, or which is gone: the cut run, the
    // overrun. A start from a callback below marks the frame it finds.
    dw->rx_enabled_over = 0;
    dw->rx_live_kept    = 0;

    
    // Handle TX confirmation event (TXFRS: everything is done)
    if (status & DW1000_FLG_SYS_STATUS_TXFRS) {
#if DW1000_WITH_PROFILING_SPI
	// Before tx_done, which may start the next send
	_dw1000_spi_profile_tx_done(dw, dw->tx_length);
#endif
	_dw1000_event_tx_done(dw, status, tx_completed);
    }

    
    // What the timeout and error branches drop on top of their own
    // bits: the frame-ready flags a failed frame leaves behind, unless
    // a good frame was reported in this pass. That function has cleared
    // them, re-enabled the receiver and toggled HRBPT, so the swinging
    // bits read now are the next buffer's, and an RXFCG there is a
    // frame no branch has seen: written over, it is lost unreported
    // (tests/emulation/dblbuff.c, step_error_beside_a_good_frame). The
    // cut frame's RXFCG was stripped above, so its bits are dropped.
    //
    // Only the bits of the word read (status_read): a frame, an error
    // or a timeout landed since that read is no branch's, and a clear of
    // its bits would lose it unreported. Left standing, it raises the
    // line for the next pass; a reset owed meanwhile waits for a frame
    // held (_dw1000_rx_reset_waits()).
    const uint32_t rx_drop = status_read &
	(DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
	 DW1000_MSK_SYS_STATUS_ALL_RX_TO  |
	 ((status & DW1000_FLG_SYS_STATUS_RXFCG)
	  ? 0 : DW1000_MSK_SYS_STATUS_ALL_RX_GOOD));

    // Timeouts, receive errors, and the cut frame and the absent LDE,
    // which take the errors' route
    //   For each: the receiver down and reset (_dw1000_rx_down()), then
    //   back on before the callback when the policy or a recorded start
    //   wants it, every microsecond down being a preamble missed. Not
    //   over a send in flight, which leaves the reconcile nothing to do.
    // Set when a delayed start recorded over a send found its DX_TIME
    // passed as one of the reconciles below enabled it (UM §3.3)
    bool delay_dropped = false;

    // Double buffered, an RXFCE this pass reports stands on as the chip's
    // record once the pointers are on one buffer, until a receiver
    // enable resets it; the enable clears the mark (dw->rx_fce_handled)
    if (cfg->dblbuff && (status & DW1000_FLG_SYS_STATUS_RXFCE))
	dw->rx_fce_handled = 1;

    // A frame that failed its CRC is still in the buffer the host side
    // designates, whole, with its length and its stamp: handed over
    // before either branch below resets the receiver, which is the one
    // point where the host reads it as the chip left it. Nothing is
    // read without the callback.
    if ((status & DW1000_FLG_SYS_STATUS_RXFCE) && cfg->cb.rx_bad_frame) {
	// The getters read the samples double buffered: this frame's. A
	// bad FCS leaves ICRBP where it is (UM §4.3.2), so equal
	// pointers here do not say a newer frame is held
	if (cfg->dblbuff)
	    _dw1000_rx_sample_live(dw, false);
	cfg->cb.rx_bad_frame(dw, status, dw1000_rx_get_frame_length(dw));
    }

    // A word that carries both is taken down once, before either
    // callback: rx_drop holds the bits of both, and a second TRXOFF
    // would take down the receiver the first reconcile had just put
    // back, a start recorded over a send (ONCE) being spent by then.
    const bool rx_timed_out = (status & DW1000_MSK_SYS_STATUS_ALL_RX_TO) != 0;
    const bool rx_failed    =
	((status & DW1000_MSK_SYS_STATUS_ALL_RX_ERR) != 0) || lde_cut ||
	lde_absent;

    if (rx_timed_out || rx_failed) {
	_dw1000_rx_down(dw, rx_drop,
			! (status & DW1000_FLG_SYS_STATUS_RXFCG));
	delay_dropped |= _dw1000_rx_reconcile(dw) != 0;
    }

    if (rx_timed_out) {
        // Call the corresponding callback if present
        if (cfg->cb.rx_timeout) {
            cfg->cb.rx_timeout(dw, status);
        }
    }

    if (rx_failed) {
        // Call the corresponding callback if present
	//   The cut frame is handed the word the pass was entered with,
	//   RXFCG set and LDEDONE clear, and not the stripped one: those
	//   two bits beside a detect bit are how a host that wants to
	//   count these tells them from a CRC error.
        if (cfg->cb.rx_error) {
            cfg->cb.rx_error(dw, lde_cut ? lde_cut_status : status);
        }
    }

    // The receiver back on after every callback, if the host wants it
    // and nothing has it up (not over a send on the air, whose
    // completion pass gets here too). With the two branches above,
    // this is the only RXENAB the pass writes on the policy's behalf;
    // a send refused after taking down a receiver that was up puts it
    // back itself (_dw1000_tx_refused(), dw1000_send.c).
    delay_dropped |= _dw1000_rx_reconcile(dw) != 0;

    // No enable of this pass is left to come: a call that leaves the
    // receiver down from here on, the callback below included, puts it
    // back itself
    dw->rx_pass = 0;

    // The host's dw1000_rx_start() returned 0 when the start was
    // recorded, long before the chip refused its delay, so the refusal
    // is reported here, through rx_error: a word carrying HPDWARN, the
    // chip's own flag for a delayed receive commanded too late (UM
    // §7.2.17), and no receive error bit, which is how a host tells it
    // from a failed reception. The receiver listens at once by then, or
    // stays down under DW1000_RX_IDLE_ON_DELAY_ERROR.
    if (delay_dropped) {
	processed = true;
	if (cfg->cb.rx_error)
	    cfg->cb.rx_error(dw, DW1000_FLG_SYS_STATUS_HPDWARN);
    }

    // The receiver WAIT4RESP put up is the chip's own enable: the
    // swinging group held out of the mask since the receiver went down
    // is unmasked by the completion's pass
    if (dw->state == DW1000_STATE_RX_W4R)
	_dw1000_rx_irq_release(dw);

#if DW1000_WITH_PROFILING_SPI
    _dw1000_spi_profile_close_pass(dw, spi_outer);
#endif
    return processed || (status & (DW1000_FLG_SYS_STATUS_RXFCG     |
				   DW1000_FLG_SYS_STATUS_TXFRS     |
				   DW1000_MSK_SYS_STATUS_ALL_RX_TO |
				   DW1000_MSK_SYS_STATUS_ALL_RX_ERR));
}


// Operations common to TX/RX
//----------------------------------------------------------------------

inline
void dw1000_txrx_set_time(dw1000_t *dw, uint64_t time) {
    // UM §3.3: the low 9 bits of the given delay are ignored
    time = dw1000_cpu_to_le64(time);
    _dw1000_reg_write(dw, DW1000_REG_DX_TIME, DW1000_OFF_NONE, &time, 5);
}


// Double buffered, after a TRXOFF: whether the swinging group may be held
// out of the mask, no good frame (RXFCG, not the chip's stale record)
// nor CRC error (RXFCE, not the chip's record of one handled,
// _dw1000_rx_fce_record()) standing unreported beside the bits in
// @p clear. Masked over one, IRQS and the line would fall with nothing
// to raise them again; unmasked over a record, they would stay up with
// nothing to report, the record standing until the next enable. One
// status read, unless @p clear drops both.
static bool _dw1000_rx_irq_holdable(dw1000_t *dw, uint32_t clear) {
    const uint32_t dropped = DW1000_FLG_SYS_STATUS_RXFCG |
			     DW1000_FLG_SYS_STATUS_RXFCE;
    uint32_t kept = 0;
    if ((clear & dropped) != dropped) {
	kept = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
	dw->rx_off_status = kept;
    }
    return (! (kept & DW1000_FLG_SYS_STATUS_RXFCE) ||
	    _dw1000_rx_fce_record(dw, kept)) &&
	   (! (kept & DW1000_FLG_SYS_STATUS_RXFCG) || _dw1000_rx_stale(kept));
}

void _dw1000_txrx_off(dw1000_t *dw, uint32_t clear) {
    // A TXFRS, kept, belongs to no send pending once the state is
    // off: the next start consumes it (_dw1000_tx_start()), or its
    // TXSTRT would wipe it uncounted
    if (clear & DW1000_FLG_SYS_STATUS_TXFRS)
	dw->tx_kept = 0;
    else if (_dw1000_tx_pending(dw))
	dw->tx_kept = 1;

    // No start is waiting once the radio is off
    dw->rx_delayed = 0;

    // Clear interrupt mask (restored from dw->sys_mask by the tail)
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);

    // Disable the radio
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
		       DW1000_FLG_SYS_CTRL_TRXOFF);

    _dw1000_trxoff_tail(dw, clear,
			_DW1000_TRXOFF_MASKED | _DW1000_TRXOFF_HOLD);
}

void _dw1000_trxoff_tail(dw1000_t *dw, uint32_t clear, unsigned how) {
    // A send this TRXOFF may abort on the air leaves the flags it had
    // raised: UM §7.2.17 has TXFRB, TXPRS and TXPHS cleared "at the next
    // transmitter enable" or by a write of 1, and a TRXOFF is neither.
    // Nor is a later TXSTRT the chip drops, which would inherit them, and
    // _dw1000_tx_dropped() takes any of them for proof the send is on
    // the air. A delayed send refused on TXPUTE may have begun its
    // preamble before the TRXOFF ("it will clear as soon as the DW1000
    // begins to send preamble"). Cleared with the send, in the status
    // write below, one more write when nothing else is cleared. Not
    // TXFRS: a completion that landed before the TRXOFF stands for
    // whoever kept the events.
    if (_dw1000_tx_pending(dw))
	clear |= DW1000_FLG_SYS_STATUS_TXFRB | DW1000_FLG_SYS_STATUS_TXPRS |
		 DW1000_FLG_SYS_STATUS_TXPHS;

    // UM §7.2.17: System Event Status Register
    // Clear the requested events bits (done by writting 1 to them)
    if (clear != 0)
	_dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE, clear);

    // Double buffered, an RXFCE dropped here stands on as the chip's
    // record once the pointers are on one buffer, until a receiver
    // enable resets it (dw->rx_fce_handled)
    if (dw->config->dblbuff && (clear & DW1000_FLG_SYS_STATUS_RXFCE))
	dw->rx_fce_handled = 1;

    // Re-align the double buffer pointers, but only when the received
    // frames are being dropped along with their status: in double
    // buffered mode a frame reported and not yet read out sits in the
    // host side buffer, and syncing the pointers would hand that buffer
    // back to the chip (dw1000_txrx_idle() is used before a transmit
    // for exactly that case).
    //
    // Double buffered, every good-frame bit cleared and the word the
    // sync read showing the pointers on one buffer with RXFCG standing:
    // both buffers held, the clear not taken on the host's and the
    // newer frame's wiped (DW1000.md, "With both buffers held"), or the
    // chip's record of its last reception (_dw1000_rx_stale()), which
    // the clear leaves too. Both are given back as the overrun recovery
    // gives them (_dw1000_rx_drop_both()): left held, the frame stands
    // for a pass to report after the host dropped it, and the next
    // frame after an enable overruns both. Over the record the two
    // toggles leave the pointers where they were. Not over an overrun,
    // whose recovery gives them back itself, nor inside rx_ok, whose
    // buffer the sync leaves alone. One write, one read, at most one
    // write, there only.
    if (clear & DW1000_MSK_SYS_STATUS_ALL_RX_GOOD) {
	const uint32_t synced = _dw1000_rx_sync_dblbuff(dw);
	if (dw->config->dblbuff &&
	    ((clear & DW1000_MSK_SYS_STATUS_ALL_RX_GOOD) ==
	     DW1000_MSK_SYS_STATUS_ALL_RX_GOOD) &&
	    (synced & DW1000_FLG_SYS_STATUS_RXFCG) &&
	    ! (synced & DW1000_FLG_SYS_STATUS_RXOVRR) &&
	    (((synced & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
	     ((synced & DW1000_FLG_SYS_STATUS_ICRBP) != 0)))
	    _dw1000_rx_drop_both(dw);
    }

    // The receiver is down and no frame stands once the frame-ready
    // flags are dropped with it
    if ((clear & DW1000_MSK_SYS_STATUS_ALL_RX_GOOD) ==
	DW1000_MSK_SYS_STATUS_ALL_RX_GOOD) {
	dw->rx_exposed      = 0;
	dw->rx_enabled_over = 0;
	dw->rx_live_kept    = 0;
    }

    // Reset internal flags
    //   The transceiver is off, so whatever was being transmitted is
    //   over one way or the other and the next send may go ahead.
    _dw1000_state_off(dw);
    dw->tx_suspect = 0;

    // A delayed send may have been armed and is being cancelled here, so
    // the TX clock it forced on (Errata 1.4 §3.1) has to be released too
    _dw1000_tx_clock_release(dw);

    // The TRXOFF took down any receiver that was up. Double buffered,
    // with _DW1000_TRXOFF_HOLD, the swinging group leaves the mask with
    // it.
    //
    // With _DW1000_TRXOFF_MASKED, SYS_MASK was written 0 before the
    // TRXOFF: restored from the driver's copy, which also puts
    // back a mask the chip lost to a corrupted write. Double buffered,
    // without the swinging group until the receiver is up again: the
    // sync above may have left the host on a released buffer whose
    // bits would hold the line up (_dw1000_irq_mask_write()).
    //
    // Unless a frame or a CRC error the caller kept stands unreported:
    // masked, IRQS and the line would fall over it with nothing to
    // raise them again, and a host that polls the line or
    // dw1000_pending_interrupt() would never run its pass. The group
    // was unmasked on entry, the receiver having been up, so what the
    // host's buffer shows is that receiver's event; a released
    // buffer's bits carry no detect bit (_dw1000_rx_stale()) and stay
    // held, as does a group held already. One status read, paid by a
    // TRXOFF that keeps the receive events with the group unmasked.
    //
    // Not masked before the TRXOFF, SYS_MASK is written only when the
    // hold changes it, and then once: the wake release writes it, when
    // there is one.
    dw->rx_off_status = 0;
    const bool hold = (how & _DW1000_TRXOFF_HOLD) && dw->config->dblbuff &&
		      ! dw->rx_irq_held && _dw1000_rx_irq_holdable(dw, clear);
    if (hold)
	dw->rx_irq_held = 1;
    if ((how & _DW1000_TRXOFF_MASKED) || (hold && ! dw->tx_wake))
	_dw1000_irq_mask_write(dw);

    // After the restore, which would otherwise put it back: nothing is
    // pending any more, so no completion owes a receiver restart
    _dw1000_tx_wake_release(dw);
}


// Transmission (TX)
//----------------------------------------------------------------------

void dw1000_tx_set_rx_activation_delay(dw1000_t *dw, uint32_t delay) {
    DW1000_ASSERT(delay <= DW1000_MAX_TX_RX_ACTIVATION_DELAY,
		  "out of range delay");

    uint32_t val =
	_dw1000_reg_read32(dw, DW1000_REG_ACK_RESP_T, DW1000_OFF_NONE);

    val &= ~DW1000_MSK_ACK_RESP_T_W4R_TIM;
    val |= delay & DW1000_MSK_ACK_RESP_T_W4R_TIM;

    _dw1000_reg_write32(dw, DW1000_REG_ACK_RESP_T, DW1000_OFF_NONE, val);
}


uint32_t dw1000_tx_get_power(dw1000_t *dw) {
    return _dw1000_reg_read32(dw, DW1000_REG_TX_POWER, DW1000_OFF_NONE);
}

uint8_t dw1000_tx_power_to_05db(uint32_t txpower) {
    // dw1000_configure() writes the same byte into bits 23..16 and 15..8;
    // either answers, so take the first. The coarse field holds
    // (6 - coarse) in 3 bits and the fine field 5 bits, which is what the
    // encoder in _dw1000_radio_tuning() builds; see its UM 7.2.31.1 note.
    uint8_t byte   = (txpower >> 16) & 0xFF;

    // A coarse field of 111 is the output turned off (UM 7.2.31.1); read
    // as a gain it would wrap to the top of the range and report a silent
    // transmitter at full power.
    if (((byte >> 5) & 0x07) == 0x07)
	return UINT8_MAX;

    uint8_t coarse = 6 - ((byte >> 5) & 0x07);
    uint8_t fine   = byte & 0x1F;
    uint8_t power  = coarse * 5 + fine;

    // The encoder clamps at 61; a word from elsewhere need not have been
    // built by it, and 61 is the top of the range either way.
    return power > 61 ? 61 : power;
}


int dw1000_tx_fctrl(dw1000_t *dw, size_t length, size_t offset,
		    int tx_mode) {
    /* The standard PHR carries a 7-bit length, so a frame longer than
     * 127 bytes needs the proprietary long frame mode (PHR_MODE = 11,
     * UM §7.2.10 p. 75 and §3.4 p. 27). TFLEN+TFLE is 10 bits wide
     * either way: without long frames the extra three bits are written
     * but cannot be carried on air, so the limit is a property of the
     * PHR mode, not of the field width.
     *
     * Refused, with TX_FCTRL left as it was: TFLEN+TFLE occupy bits 0-9,
     * and a longer length shifted into place would reach TXBR (bits
     * 13-14) and change the on-air bitrate; held to the maximum, the
     * frame would go out with its last bytes missing. A caller holding
     * a length the chip cannot carry has to decide what to send instead.
     */
    if (length > dw1000_tx_get_frame_maxsize(dw))
	return DW1000_TX_ERR_FRAME_SIZE;

    // TXBOFFS is a 10-bit field, bits 22-31: a larger offset shifted
    // into place would be cut at the top of the word, and the frame sent
    // from a buffer offset the caller never wrote. Refused the same way.
    const size_t max_offset =
	DW1000_MSK_TX_FCTRL_TXBOFFS    >> DW1000_SFT_TX_FCTRL_TXBOFFS;
    if (offset > max_offset)
	return DW1000_TX_ERR_FRAME_SIZE;

    // The dropped-send check waits the airtime of this length
    dw->tx_length = (uint16_t)length;

    uint32_t tx_fctrl = dw->reg.tx_fctrl;
    if (tx_mode & DW1000_TX_RANGING)
	tx_fctrl |= DW1000_FLG_TX_FCTRL_TR;

    tx_fctrl |=
	(length << DW1000_SFT_TX_FCTRL_TFLEN)   |
	(offset << DW1000_SFT_TX_FCTRL_TXBOFFS) ;

    _dw1000_reg_write32(dw, DW1000_REG_TX_FCTRL, 0, tx_fctrl);
    return 0;
}


void dw1000_tx_write_frame_data(dw1000_t *dw,
			  uint8_t *data, size_t length, size_t offset) {
    // Protect device from buffer overflow
    //  (Computed without overflow to avoid bypassing the clamp)
    if (offset >= 1024)
	return;
    if (length > 1024 - offset)
	length = 1024 - offset;

    // Write data
    _dw1000_reg_write(dw, DW1000_REG_TX_BUFFER, offset, data, length);
}


int dw1000_tx_start(dw1000_t *dw, int tx_mode) {
    const int rc = _dw1000_tx_start(dw, tx_mode, NULL);

    // A delayed start cancelled as too late leaves the transceiver off
    // with no completion to come. Here and not in _dw1000_tx_start():
    // the extended send retries after it, and a retry written into a
    // listening receiver is dropped.
    if (rc == DW1000_TX_ERR_TOO_LATE)
	_dw1000_rx_restore(dw, false);
    return rc;
}

/* The wait of a delayed send just accepted, recorded once, so that a
 * look of _dw1000_tx_dropped() reads neither DX_TIME nor, with a host
 * clock, SYS_TIME. With one, a host deadline: the host time of the
 * dating read plus its lead to DX_TIME, a lead over half the 40-bit
 * period meaning DX_TIME had passed at that read, the send due at once.
 * Without, DX_TIME and the dating read themselves, compared with
 * SYS_TIME at each look. With no dating from the caller, the system
 * time is read now, after the command, so the send is not held up by
 * it, and DX_TIME, which the caller set, is read once for its lead. */
static void
_dw1000_tx_arm(dw1000_t *dw, const dw1000_tx_dated_t *armed)
{
    const uint64_t    mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    dw1000_tx_dated_t read;

    if (armed == NULL) {
	uint64_t dx = 0;
	read.time = dw1000_get_system_time(dw);
#if DW1000_HOST_CLOCK
	read.host = dw1000_now();
#endif
	_dw1000_reg_read(dw, DW1000_REG_DX_TIME, DW1000_OFF_NONE,
			 (uint8_t *)&dx, 5);
	read.dx = dw1000_le64_to_cpu(dx);
	armed   = &read;
    }
#if DW1000_HOST_CLOCK
    const uint64_t half = 1ull << (DW1000_TIME_CLOCK_BITS - 1);
    const uint64_t lead = (armed->dx - armed->time) & mask;
    dw->tx_due = armed->host +
	((lead < half) ? _dw1000_tx_ticks_to_usec(lead) : 0);
#else
    dw->tx_armed = armed->time & mask;
    dw->tx_due   = armed->dx   & mask;
#endif
}

/* TXFRS unmasked for the send in progress, so that its completion
 * raises the line and runs a pass; SYS_MASK raises the line for an
 * event already set as for one to come (UM §7.2.16). Masked again where
 * the send is over (_dw1000_tx_wake_release()). */
static void _dw1000_tx_wake(dw1000_t *dw) {
    // Only a mask the driver changes is the driver's to put back: one
    // the host unmasked itself stays unmasked after the completion
    if (dw->tx_wake || (dw->sys_mask & DW1000_FLG_SYS_MASK_MTXFRS))
	return;
    _dw1000_irq_mask_set(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    dw->tx_wake = 1;
}

/* _dw1000_tx_wake() in the driver's copy only, for a caller that
 * writes SYS_MASK once afterwards (_dw1000_tx_begin() with its TRXOFF) */
static void _dw1000_tx_wake_copy(dw1000_t *dw) {
    if (dw->tx_wake || (dw->sys_mask & DW1000_FLG_SYS_MASK_MTXFRS))
	return;
    dw->sys_mask |= DW1000_FLG_SYS_MASK_MTXFRS;
    dw->tx_wake   = 1;
}

/* A receiver restart owed at a send's completion (rx_keep_on's standing
 * ask, or a start recorded over the send) is made by the pass that
 * completion runs, and with TXFRS masked no interrupt would run that
 * pass and the receiver would stay down. Unmasked here instead. The
 * mask decides, not the tx_done callback: without one TXFRS is masked
 * by default, and with one the host may mask it all the same
 * (dw1000_interrupt()); _dw1000_tx_wake() leaves an unmasked TXFRS
 * alone. */
static void _dw1000_tx_wake_owed(dw1000_t *dw) {
    if (dw->rx_want == DW1000_RX_WANT_NONE)
	return;
    _dw1000_tx_wake(dw);
}

/* Double buffered, the receiver WAIT4RESP puts up is the chip's own
 * enable, and the swinging group held out of SYS_MASK comes back with
 * the pass the send's completion runs (dw1000_process_events(), state
 * RX_W4R): any pass run over the send holds it again, so no earlier
 * point would do. With TXFRS masked no interrupt would run that pass
 * and the response would raise no line, so TXFRS is unmasked for an
 * accepted response-expected send, whatever the callbacks.
 *
 * Single buffered, the same pass is owed when a receiver reset is owed
 * as the send is accepted (rx_reset_due, from an error handled over an
 * earlier send or over this one): WAIT4RESP brings the receiver up
 * without dw1000_rx_start(), so that pass applies the reset
 * (_dw1000_rx_reset_up()), before the response. */
static void _dw1000_tx_wake_response(dw1000_t *dw, int tx_mode) {
    if ((tx_mode & DW1000_TX_RESPONSE_EXPECTED) &&
	(dw->config->dblbuff || dw->rx_reset_due))
	_dw1000_tx_wake(dw);
}

void _dw1000_tx_complete(dw1000_t *dw) {
    // All of the TX group, not TXFRS alone: TXFRB, TXPRS and TXPHS are
    // "automatically cleared at the next transmitter enable" (UM
    // §7.2.17), and a TXSTRT the chip drops (into a listening receiver,
    // or under Errata TX-1) is not one. Left standing, any one of them
    // is read by _dw1000_tx_dropped() as proof the next send is on the
    // air. AAT goes with them. (4 bytes of the 5 are written.)
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_MSK_SYS_STATUS_ALL_TX);

    // The TX clock a delayed send forced on (Errata 1.4 §3.1, TX-1),
    // and the TXFRS unmask made for the send, both over with it
    _dw1000_tx_clock_release(dw);
    _dw1000_tx_wake_release(dw);
}

void _dw1000_tx_wake_release(dw1000_t *dw) {
    if (! dw->tx_wake)
	return;
    dw->tx_wake = 0;
    _dw1000_irq_mask_set(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
}

/* _dw1000_tx_start(), and with @p off the TRXOFF of the send's idle
 * written right before the TXSTRT, no access between the two
 * (_dw1000_tx_start_off()). */
static int _dw1000_tx_begin(dw1000_t *dw, int tx_mode,
			    const dw1000_tx_dated_t *armed, bool off) {
    uint8_t sys_ctrl  = DW1000_FLG_SYS_CTRL_TXSTRT;

    // Errata 1.4 §3.3 (TX-2): "When preparing the transmission of the
    // next frame, by writing to a part of the TX buffer which is not
    // used for the current transmission, the new data written is written
    // erroneously at offset 0, thus corrupting the data currently being
    // transmitted." The send functions refuse before they write, which
    // is what actually prevents that; this catches the caller driving
    // the transmitter by hand, too late to save the frame in flight but
    // in time to say so rather than start a second one on top of it.
    //
    // The state is the driver's own record, so a free transmitter
    // costs no SPI. A pending one is asked of the chip once: a completion
    // standing there is over and consumed by this send, a send with no
    // flag may have been dropped (_dw1000_tx_dropped()), and only a frame
    // on the air is refused.
    if (_dw1000_tx_on_air(dw))
	return DW1000_TX_ERR_BUSY;

    // A completion a TRXOFF keeping the events left behind, the send it
    // ended no longer pending (dw->tx_kept): consumed and counted here,
    // as a completion standing over a pending send is
    // (_dw1000_tx_release()), or this start clears it (UM §7.2.17,
    // "automatically cleared at the next transmitter enable") with no
    // tx_done and no count. One status read, paid only after such a
    // TRXOFF.
    if (dw->tx_kept) {
	dw->tx_kept = 0;
	if (_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	    DW1000_FLG_SYS_STATUS_TXFRS)
	    dw->tx_consumed++;
    }

    // Set wait for response flag
    if (tx_mode & DW1000_TX_RESPONSE_EXPECTED) {
	sys_ctrl |= DW1000_FLG_SYS_CTRL_WAIT4RESP;
    }

    // Set delayed start flag
    if (tx_mode & DW1000_TX_DELAYED_START)
        sys_ctrl |= DW1000_FLG_SYS_CTRL_TXDLYS;

    // Set suppression of auto-FCS transmission
    if (tx_mode & DW1000_TX_NO_AUTO_CRC) {
	sys_ctrl |= DW1000_FLG_SYS_CTRL_SFCST;
    }

    // Errata 1.4 §3.1 (TX-1): a delayed send whose time falls in the
    // band just after the TXPUTE window is silently dropped, with
    // neither HPDWARN nor TXPUTE raised and no TX done event to follow.
    // Forcing the TX clock on before TXDLYS|TXSTRT is the workaround the
    // erratum gives; releasing it again is ours, on TXFRS, on the late
    // path below, or in _dw1000_txrx_off(), whichever comes first.
    if (tx_mode & DW1000_TX_DELAYED_START)
	_dw1000_tx_clock_force(dw, true);

    // What the transmitter raised for an earlier frame must be gone
    // before this one is pending, so that a completion the chip shows
    // with a send pending is this send's: dw1000_process_events() and
    // dw1000_rx_start() read TXFRS to tell a send on the air from one
    // that is over, and dw1000_txrx_idle() leaves a standing one in
    // place by design. UM 7.2.17 has TXFRB, TXPRS, TXPHS and TXFRS
    // "automatically cleared at the next transmitter enable", which an
    // immediate TXSTRT is, so nothing is written for one. A delayed
    // send is enabled at DX_TIME, and the clearing waits for that
    // moment (measured: a standing TXFRS stays set through the whole
    // wait), so for it the four are cleared here, one write, rather
    // than have a stale TXFRS read as this send's completion while it
    // waits.
    if (tx_mode & DW1000_TX_DELAYED_START)
	_dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			    DW1000_FLG_SYS_STATUS_TXFRB | DW1000_FLG_SYS_STATUS_TXPRS |
			    DW1000_FLG_SYS_STATUS_TXPHS | DW1000_FLG_SYS_STATUS_TXFRS);

    // The completion must raise the line if a receiver restart is owed.
    // With the TRXOFF to come, in the copy only: SYS_MASK is written
    // once, after the TXSTRT.
    if (off) {
	if (dw->rx_want != DW1000_RX_WANT_NONE)
	    _dw1000_tx_wake_copy(dw);
    } else {
	_dw1000_tx_wake_owed(dw);
    }

    // The send's idle, as dw1000_txrx_idle() makes it, its TRXOFF
    // written here: the receiver listens until the transmitter starts.
    // What _dw1000_txrx_off() does before its TRXOFF is memory only
    // here, the caller having settled a pending send
    // (_dw1000_tx_on_air()), and its SYS_MASK write of 0 is not made:
    // it protects no status clear, this idle clearing none.
    if (off) {
	dw->rx_delayed = 0;
	_dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
			   DW1000_FLG_SYS_CTRL_TRXOFF);
    }

    // Write to SYS_CTRL register, which will trigger transmit
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL, sys_ctrl);
    // WAIT4RESP's receiver, once up, resets the chip's RXFCE record
    if (sys_ctrl & DW1000_FLG_SYS_CTRL_WAIT4RESP)
	dw->rx_fce_handled = 0;
#if DW1000_WITH_PROFILING_TXSTRT
    // Where the second latency histogram ends: right after the TXSTRT
    // write, never before it.
    if (tx_mode & DW1000_TX_DELAYED_START)
	dw->tx_latency_txstrt = dw1000_get_system_time(dw);
#endif
    _dw1000_state_tx_started(dw,
			     (tx_mode & DW1000_TX_RESPONSE_EXPECTED) != 0);
    dw->tx_suspect = 0;
    dw->tx_delayed = (tx_mode & DW1000_TX_DELAYED_START) ? 1 : 0;
    // A bound, not a timestamp: dropped-send detection adds a
    // millisecond to it
    dw->tx_airtime = dw1000_tx_get_frame_airtime(dw, dw->tx_length);

    // Perform extra check for delayed transmit
    if (tx_mode & DW1000_TX_DELAYED_START) {
	// UM §7.2.17: System Event Status Register
	//  => Status is a 5 bytes register (DW1000_REG_SYS_STATUS),
	//     we will read the last 2 bytes (ie: offset 3)
	//     which contains the TXPUTE (34) and HPDWARN (27) flags
	const uint16_t msk =
	    (1 << (DW1000_SFT_SYS_STATUS_HPDWARN - 24)) |
	    (1 << (DW1000_SFT_SYS_STATUS_TXPUTE  - 24)) ;
	const size_t   off = 3;
	    
	// Check status
	uint16_t tx_ok = 0;
        tx_ok = _dw1000_reg_read16(dw, DW1000_REG_SYS_STATUS, off);
        if ((tx_ok & msk) == 0) {
	    // The wait, for _dw1000_tx_dropped()
	    _dw1000_tx_arm(dw, armed);
	    _dw1000_tx_wake_response(dw, tx_mode);
            return 0;
	}
#if DW1000_WITH_DEBUG
	dw->tx_late_flags = tx_ok & msk;
#endif

	// From official deca_device.c:
	// Transmit Delayed Send set over Half a Period away or Power Up error
	// (there is enough time to send but not to power up individual blocks)
	// ==> Cancel delayed send

	// As we are turning off the transceiver (TRXOFF), we can blow
	// as well other flags
	_dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
			   DW1000_FLG_SYS_CTRL_TRXOFF);
#if DW1000_WITH_PROFILING
	// Where the latency sample of a refused attempt ends: right after
	// the TRXOFF write that cancels it, so a refused sample holds that
	// one write more than an accepted one's. Not before it: with
	// TXPUTE, DX_TIME is near, and the cancel must not wait on a read.
	dw->tx_latency_end = dw1000_get_system_time(dw);
#endif

	// Nothing is pending anymore: the state off, the TX clock
	// sequenced again (Errata 1.4 §3.1), and double buffered the
	// swinging group out of the mask with the receiver the TRXOFF took
	// down. Not over a frame or a CRC error standing unreported, which
	// the TRXOFF keeps: its pass is due, and the masked group would
	// drop the line under it. One SYS_STATUS read with the group
	// unmasked, and one SYS_MASK write at most.
	_dw1000_trxoff_tail(dw, 0, _DW1000_TRXOFF_HOLD);

	return DW1000_TX_ERR_TOO_LATE;
    }

    // The rest of the idle's TRXOFF (_dw1000_trxoff_tail()), after the
    // TXSTRT: nothing to clear and no clock to release (the caller
    // said so), the state already the send's. Double buffered, the
    // swinging group held, as the tail holds it, unless a frame or a
    // CRC error stands unreported: the status read is the tail's,
    // the receiver off since the TRXOFF. Then SYS_MASK, once, from
    // the driver's copy: the hold, the transmit wakes, and a mask the
    // chip lost put back, as the tail's restore does. An event already
    // set raises the line at that write (UM §7.2.16).
    if (off) {
	dw->rx_off_status = 0;
	if (dw->config->dblbuff && ! dw->rx_irq_held &&
	    _dw1000_rx_irq_holdable(dw, 0))
	    dw->rx_irq_held = 1;
	if ((tx_mode & DW1000_TX_RESPONSE_EXPECTED) &&
	    (dw->config->dblbuff || dw->rx_reset_due))
	    _dw1000_tx_wake_copy(dw);
	_dw1000_irq_mask_write(dw);
	return 0;
    }

    _dw1000_tx_wake_response(dw, tx_mode);
    return 0;
}

int _dw1000_tx_start(dw1000_t *dw, int tx_mode,
		     const dw1000_tx_dated_t *armed) {
    return _dw1000_tx_begin(dw, tx_mode, armed, false);
}

int _dw1000_tx_start_off(dw1000_t *dw, int tx_mode) {
    DW1000_ASSERT(! (tx_mode & DW1000_TX_DELAYED_START) &&
		  ! dw->tx_clk_forced && ! dw->tx_wake &&
		  ! _dw1000_tx_pending(dw),
		  "a TRXOFF at the start with nothing between");
    return _dw1000_tx_begin(dw, tx_mode, NULL, true);
}


// Reception (RX)
//----------------------------------------------------------------------

void dw1000_rx_set_timeout(dw1000_t *dw, uint16_t timeout) {
    // UM §7.2.14: Receive Frame Wait Timeout Period
    if (timeout > 0) {
        _dw1000_reg_write16(dw, DW1000_REG_RX_FWTO, DW1000_OFF_NONE, timeout);
    }
    
    // UM §7.2.6 : System Configuration
    if (timeout > 0) { dw->reg.sys_cfg |=  DW1000_FLG_SYS_CFG_RXWTOE; }
    else             { dw->reg.sys_cfg &= ~DW1000_FLG_SYS_CFG_RXWTOE; }
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			dw->reg.sys_cfg);
}


void dw1000_rx_set_frame_filtering(dw1000_t *dw, uint16_t bitmask) {
    // Read System Configuration register (and hide reserved bits)
    uint32_t sys_cfg =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_CFG, 0) & DW1000_MSK_SYS_CFG;

    if (bitmask) {
	// Sanity check bitmask
	//   (bitmaks is a mapping on a subset of SYS CFG register)
	bitmask &=  DW1000_MSK_SYS_CFG_FF_ALL;
        // Apply bitmask
        sys_cfg &= ~DW1000_MSK_SYS_CFG_FF_ALL; 
        sys_cfg |=  bitmask;
	// Enable filtering
	sys_cfg |=  DW1000_FLG_SYS_CFG_FFEN;
    } else {
	// Disable filtering (as bitmask is empty)
        sys_cfg &= ~DW1000_FLG_SYS_CFG_FFEN;
    }

    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE, sys_cfg);
    // Save it for internal usage
    dw->reg.sys_cfg = sys_cfg;
}

void dw1000_rx_set_autoack(dw1000_t *dw, bool enable) {
    // UM §7.2.6: System Configuration, from the driver's copy, which the
    // driver tests (dw1000.h, _dw1000_state_tx_started()) and writes back
    if (enable) { dw->reg.sys_cfg |=  DW1000_FLG_SYS_CFG_AUTOACK; }
    else        { dw->reg.sys_cfg &= ~DW1000_FLG_SYS_CFG_AUTOACK; }
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			dw->reg.sys_cfg);
}


/* A start that cannot be made now, recorded for the pass that can
 * (_dw1000_rx_reconcile()): with its delay and its DX_TIME, or the
 * enable made then would listen at once. */
static void _dw1000_rx_record(dw1000_t *dw, int8_t rx_mode, bool wanted) {
    dw->rx_want = wanted ? DW1000_RX_WANT_KEEP : DW1000_RX_WANT_ONCE;
    dw->rx_want_mode = rx_mode & (DW1000_RX_DELAYED_START |
				  DW1000_RX_IDLE_ON_DELAY_ERROR);
    if (rx_mode & DW1000_RX_DELAYED_START) {
	uint64_t dx = 0;
	_dw1000_reg_read(dw, DW1000_REG_DX_TIME, DW1000_OFF_NONE,
			 (uint8_t *)&dx, DW1000_LEN_DX_TIME);
	dw->rx_want_dx = dw1000_le64_to_cpu(dx);
    }
}

/* The receive events standing unreported that a host's start waits for,
 * recorded as over a send and made by their pass (_dw1000_rx_reconcile()).
 *
 * Single buffered, a frame landed in the one buffer: an enable written
 * now would receive over it, and leave the receiver up through a pass
 * that books the chip idle once its frame is in, the next send's start
 * then dropped into it. RXFCG, the chip's stale record excepted
 * (_dw1000_rx_waits()): RXDFR alone is no frame to report, and the
 * enable clears it (UM 7.2.17, p. 88). Double buffered as well while a
 * receiver reset is owed: the start writes it with no frame held
 * (_dw1000_rx_reset_waits()).
 *
 * In both modes, a receive error or timeout: its pass takes the receiver
 * down and resets it (_dw1000_rx_down(), UM §4.1.6), and an enable
 * written now would go down with it, nothing asking for it again. Only
 * where a pass is due for it: inside one, whose end makes the start, or
 * with its interrupt unmasked (UM §7.2.16, the mask bits being the
 * status bits'). Masked, no pass may ever come, and the start is made at
 * once, over the event.
 */
static uint32_t _dw1000_rx_start_waits_for(const dw1000_t *dw) {
    uint32_t mask = dw->sys_mask;
    if (dw->rx_irq_held)
	mask &= ~(uint32_t)_DW1000_MSK_SYS_MASK_SWING;
    if (dw->rx_pass)
	mask = UINT32_MAX;

    uint32_t bits = (DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
		     DW1000_MSK_SYS_STATUS_ALL_RX_TO) & mask;
    if (! dw->config->dblbuff || dw->rx_reset_due)
	bits |= DW1000_FLG_SYS_STATUS_RXFCG;
    return bits;
}

/* Whether @p status carries one of the events in @p waits
 * (_dw1000_rx_start_waits_for()) whose pass is still due: RXFCG only for
 * a frame (_dw1000_rx_frame_due()). */
static bool _dw1000_rx_waits(const dw1000_t *dw, uint32_t waits,
			     uint32_t status) {
    if (status & waits & ~(uint32_t)DW1000_FLG_SYS_STATUS_RXFCG)
	return true;
    return (waits & DW1000_FLG_SYS_STATUS_RXFCG) &&
	   _dw1000_rx_frame_due(dw, status);
}

/* Whether the receiver the state has up is listening, by the status
 * word a start has just read, then by the chip's own state.
 *
 * Stopped when the word shows one of the events that stop it (UM 7.2.6,
 * RXAUTR clear): a frame (RXDFR, RXFCG), an error or a timeout, or
 * double buffered the chip's stale record, which says no enable was
 * taken since (_dw1000_rx_stale()). Double buffered inside rx_ok
 * (rx_held) the frame bits are the host's buffer's, read out under the
 * receiver the pass enabled into the other one, and say nothing of it.
 * Under RXAUTR the chip may be listening again behind any of these:
 * taken as stopped, the start then writes its enable as before.
 *
 * A clean word leaves one case open: an enable the chip never took
 * (lost on the bus, or a node whose server dropped it) leaves the state
 * up over an idle chip and no flag at all. PMSC_STATE settles it, one
 * SYS_STATE read: RX or RX WAIT is listening, anything else is down,
 * where an enable is safe, no frame landing on a receiver that is off
 * (APS022 §4.3-4.4; DW1000.md, "SYS_STATE (0x19)"). Down may also be a
 * receiver stopped by a frame, an error or a timeout landed since the
 * status read: @p status is read again, the chip idle and nothing more
 * landing, for the caller to leave that event to its pass. */
static bool _dw1000_rx_listening(dw1000_t *dw, uint32_t *status) {
    if (! _dw1000_rx_up(dw))
	return false;
    uint32_t stops = DW1000_FLG_SYS_STATUS_RXDFR |
		     DW1000_MSK_SYS_STATUS_ALL_RX_DONE;
    if (dw->config->dblbuff) {
	if (_dw1000_rx_stale(*status))
	    return false;
	if (dw->rx_held)
	    stops &= ~(uint32_t)(DW1000_FLG_SYS_STATUS_RXDFR |
				 DW1000_FLG_SYS_STATUS_RXFCG |
				 DW1000_FLG_SYS_STATUS_RXFCE);
    }
    if (*status & stops)
	return false;
    const unsigned pmsc = _PMSC_STATE(_dw1000_reg_read32(dw,
		DW1000_REG_SYS_STATE, DW1000_OFF_NONE));
    if ((pmsc == _PMSC_STATE_RX) || (pmsc == _PMSC_STATE_RX_WAIT))
	return true;
    *status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    return false;
}

/* Whether a host's start over the receiver @p status shows: an event its
 * pass is still due for (_dw1000_rx_start_waits_for()), or double
 * buffered inside rx_ok a newer frame held: the pointers on one buffer,
 * ICRBP back on the one rx_ok reads, where an enable would put the
 * receiver. */
static bool _dw1000_rx_start_held(const dw1000_t *dw, uint32_t status) {
    const uint32_t waits = _dw1000_rx_start_waits_for(dw);
    if ((waits != 0) && _dw1000_rx_waits(dw, waits, status))
	return true;
    return dw->config->dblbuff && dw->rx_held &&
	(((status & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
	 ((status & DW1000_FLG_SYS_STATUS_ICRBP) != 0));
}

/* Whether @p status carries a receive error or timeout standing whose
 * interrupt @p mask unmasks: RXFCE only beside a detect bit (RXPRD,
 * RXSFDD, RXPHD). Double buffered, with the pointers on one buffer,
 * RXFCE alone is the chip's record of a failed reception, which no
 * status write clears and the next enable resets (DW1000.md, "With the
 * buffer pointers aligned"), as RXFCG is (_dw1000_rx_stale()): a frame
 * reported, the clear takes the detect bits, and the record stays. The
 * detect bits are read from @p status, not from the mask: SYS_MASK never
 * carries them, and an error stands whatever their mask. */
static bool _dw1000_rx_error_due(uint32_t status, uint32_t mask) {
    const uint32_t detect = DW1000_FLG_SYS_STATUS_RXPRD  |
			    DW1000_FLG_SYS_STATUS_RXSFDD |
			    DW1000_FLG_SYS_STATUS_RXPHD;
    if (status & mask & ((DW1000_MSK_SYS_STATUS_ALL_RX_ERR &
			  ~(uint32_t)DW1000_FLG_SYS_STATUS_RXFCE) |
			 DW1000_MSK_SYS_STATUS_ALL_RX_TO))
	return true;
    return (status & mask & DW1000_FLG_SYS_STATUS_RXFCE) && (status & detect);
}

/* Whether a start's second status read (@p now) shows a receive event
 * the first (@p first) did not: a frame (RXFCG, RXDFR, or double
 * buffered ICRBP moved on, the host's buffer showing the older one), an
 * error or a timeout landed in between. An enable written over it would
 * clear its flags (UM 7.2.17). */
static bool _dw1000_rx_start_landed(uint32_t first, uint32_t now) {
    return ((now & ~first) & (DW1000_FLG_SYS_STATUS_RXFCG     |
			      DW1000_FLG_SYS_STATUS_RXDFR     |
			      DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
			      DW1000_MSK_SYS_STATUS_ALL_RX_TO)) ||
	   ((now ^ first) & DW1000_FLG_SYS_STATUS_ICRBP);
}

/* The start itself. A host's call (host true) speaks for the host: it
 * clears a start recorded over a send, and under rx_keep_on it says
 * the host wants to listen, on the paths that leave the receiver up. The
 * driver's own starts, at the end of a pass and at a WAIT4RESP
 * completion, say nothing of the kind. */
static int _dw1000_rx_start(dw1000_t *dw, int8_t rx_mode, bool host) {
    const bool wanted = host && dw->config->rx_keep_on;

    // Not over a transmission on the air: recorded, and honoured at the
    // end of the completion's dw1000_process_events(). A pending send
    // that is over, or that never began, is cleared here first. A
    // completion standing unprocessed is taken over, as a send takes it
    // (_dw1000_tx_release()): released and counted, or no tx_done and no
    // dw1000_tx_get_consumed() would account for that frame.
    if (_dw1000_tx_on_air(dw)) {
	// Recorded with its delay and its DX_TIME, or the enable at
	// the completion would listen at once. The buffer sync stays
	// the enable's own, which a recorded start does not change.
	if (host) {
	    _dw1000_rx_record(dw, rx_mode, wanted);
	    _dw1000_tx_wake_owed(dw);
	}
	return 0;
    }

    // Not over a receive event its pass has still to report
    // (_dw1000_rx_start_waits_for()): a frame single buffered, an error
    // or a timeout in both modes; nor, double buffered inside rx_ok,
    // over a newer frame held (_dw1000_rx_start_held()). Recorded as
    // over a send, and made by that pass once the event is handled
    // (_dw1000_rx_reconcile()). One status read, paid only while the
    // receiver has been up since the flags were last known clear
    // (dw->rx_exposed): not by the first start after dw1000_txrx_off(),
    // nor single buffered by one made from rx_ok.
    //
    // Over a receiver the state has up the same read says whether it
    // listens (_dw1000_rx_listening()). Listening, no enable is written:
    // an RXENAB clears the flags of a frame, an error or a timeout that
    // lands between the read and the write (UM 7.2.17), which would then
    // be lost unreported and the error's UM 4.1.6 reset skipped. Unless
    // the start has to turn it on afresh: a delayed start, a delayed
    // start written before (rx_delayed) that may still be waiting, the
    // frame wait timeout (RXWTOE), which counts from the enable, or an
    // owed receiver reset. That receiver is taken down first, the events
    // kept, and the status read again, as _dw1000_rx_reset_up() does:
    // with the receiver off nothing more lands. A reception in progress
    // is cut, in those cases only. Stopped, the receiver takes the
    // enable as before: nothing can land on it.
    bool     listening = false;
    uint32_t seen      = 0;     // the status word read before the enable
    if (host && dw->rx_exposed &&
	((_dw1000_rx_start_waits_for(dw) != 0) || _dw1000_rx_up(dw))) {
	uint32_t status =
	    _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
	const uint32_t first = status;
	listening = _dw1000_rx_listening(dw, &status);
	if (listening &&
	    ((rx_mode & DW1000_RX_DELAYED_START) || dw->rx_delayed ||
	     (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_RXWTOE) ||
	     dw->rx_reset_due)) {
	    _dw1000_txrx_off(dw, 0);
	    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
					DW1000_OFF_NONE);
	    listening = false;
	}
	// Read again, the receiver down: an event landed since the first
	// read (_dw1000_rx_start_landed()) is left to its pass, or to a
	// polling host's read, as well, in both modes and whatever its
	// mask: it landed after the start was asked, and the enable would
	// clear it. No read of its own: the one already made.
	if (_dw1000_rx_start_held(dw, status) ||
	    _dw1000_rx_start_landed(first, status)) {
	    _dw1000_rx_record(dw, rx_mode, wanted);
	    return 0;
	}
	seen = status;
    }
    // A start the host makes now supersedes one it recorded over a send.
    // The policy's standing ask is not a recorded start and survives it,
    // unless the policy itself is off, in which case nothing reads it.
    if (host) {
	dw->rx_want = (wanted && (dw->rx_want == DW1000_RX_WANT_KEEP))
	    ? DW1000_RX_WANT_KEEP : DW1000_RX_WANT_NONE;
	dw->rx_want_mode = DW1000_RX_IMMEDIATE;
    }

    // Listening already: booked as started, nothing written
    if (listening) {
	_dw1000_rx_irq_release(dw);
	_dw1000_state_rx_started(dw);
	if (wanted)
	    dw->rx_want = DW1000_RX_WANT_KEEP;
	return 0;
    }

    // A receiver reset owed from an error or timeout handled while a
    // transmission was in flight (UM §4.1.6): applied now that the
    // receiver is being brought up. To a receiver that is down: one the
    // state has up, WAIT4RESP's after a completion taken over just
    // above or the one a double buffered pass enabled, is taken down
    // first, the events kept, as _dw1000_rx_reset_up() does. The manual
    // asks for the reset after the error, the receiver then being off,
    // and says nothing of one applied to a receiver that listens. Under
    // RXAUTR the chip may have the receiver up by itself (UM §7.2.6),
    // whatever the state: taken down as well. Nor beside a frame held
    // (_dw1000_rx_reset_waits()): the start waits for that frame's pass,
    // a host's recorded as over a send.
    if (dw->rx_reset_due) {
	if (_dw1000_rx_up(dw) || dw->config->rxauto)
	    _dw1000_txrx_off(dw, 0);
	if (_dw1000_rx_reset_waits(dw)) {
	    if (host)
		_dw1000_rx_record(dw, rx_mode, wanted);
	    return 0;
	}
	dw->rx_reset_due = 0;
	_dw1000_rx_reset(dw);
    }

    // Sync double buffer unless explicitely disabled
    if (! (rx_mode & DW1000_RX_NO_DBLBUFF_SYNC)) {
	const uint32_t synced = _dw1000_rx_sync_dblbuff(dw);
	if (synced != 0)
	    seen = synced;
    }

    // Single buffered, a frame the word read shows standing, not yet
    // reported (the sync's read, or a host's start's): an enable would
    // clear its flags (UM 7.2.17) and receive over it. Recorded as over
    // an unreported frame, made by that frame's pass once it is read:
    // the closing reconcile of a pass that found it landed included. No
    // read of its own.
    if (! dw->config->dblbuff && _dw1000_rx_frame_due(dw, seen)) {
	_dw1000_rx_record(dw, rx_mode,
			  host ? wanted : (dw->rx_want == DW1000_RX_WANT_KEEP));
	return 0;
    }

    // A start of the driver's own (a restore, the reconcile) over a
    // receive error or timeout the word read shows standing
    // (_dw1000_rx_error_due()) with its interrupt unmasked: recorded, as
    // a host's start over it is, and made by that event's pass, which
    // takes the receiver down and resets it (UM 4.1.6). Masked, no pass
    // may come: enabled as before. No read of its own.
    //
    // Double buffered, the same for an RXFCE never reported whose
    // detect bits a pass's clear took (_dw1000_rx_fce_unreported()): a
    // pass beside a send's completion, the receiver down, toggles onto a
    // failed frame the receiver took before the send. Its unmasked
    // interrupt stands even with the swinging group held out of the
    // mask (the clear beside that completion): the group is released
    // for it, one SYS_MASK write, so that its pass comes.
    //
    // Inside a pass (the reconcile) the whole mask is taken as unmasked,
    // as a host's start takes it (_dw1000_rx_start_waits_for()): a host
    // may hold its interrupts masked through the pass
    // (dw1000_interrupt()) and unmask them at its end, and dw->sys_mask
    // then reads an RXFCE standing as masked.
    if (! host) {
	const uint32_t unmasked = dw->rx_pass ? UINT32_MAX : dw->sys_mask;
	uint32_t mask = unmasked;
	if (dw->rx_irq_held)
	    mask &= ~(uint32_t)_DW1000_MSK_SYS_MASK_SWING;
	const bool fce_unreported =
	    (unmasked & DW1000_FLG_SYS_STATUS_RXFCE) &&
	    _dw1000_rx_fce_unreported(dw, seen);
	if (fce_unreported)
	    _dw1000_rx_irq_release(dw);
	if (fce_unreported || _dw1000_rx_error_due(seen, mask)) {
	    _dw1000_rx_record(dw, rx_mode,
			      dw->rx_want == DW1000_RX_WANT_KEEP);
	    return 0;
	}

	// Double buffered, a good frame due with the pointers apart and
	// a start written over it since it landed (rx_live_kept), its
	// receiver taken down since (an idle, a send's): that receiver
	// may have taken a failed frame in the other buffer, its RXFCE
	// not in this word, and an enable would clear it unreported (UM
	// 7.2.17). Recorded, as the pass holds its own enable off for it
	// (_dw1000_event_rx_frame()): the frame's pass toggles onto that
	// buffer and reports what it holds, and its end makes the start.
	// The swinging group, held out of the mask with the receiver
	// down, is released, or the frame raises no line. One SYS_MASK
	// write, only there; no read of its own.
	if (dw->config->dblbuff && dw->rx_live_kept && ! dw->rx_held &&
	    (unmasked & DW1000_FLG_SYS_STATUS_RXFCG) &&
	    _dw1000_rx_frame_due(dw, seen) &&
	    (((seen & DW1000_FLG_SYS_STATUS_HSRBP) != 0) !=
	     ((seen & DW1000_FLG_SYS_STATUS_ICRBP) != 0))) {
	    _dw1000_rx_irq_release(dw);
	    _dw1000_rx_record(dw, rx_mode,
			      dw->rx_want == DW1000_RX_WANT_KEEP);
	    return 0;
	}
    }

    // Double buffered with RXAUTR clear, not over both buffers held: the
    // pointers on one buffer and a frame due in the word read (the
    // status read of a host's start, or the sync's), ICRBP is back on
    // the host's buffer and a frame the receiver took there would
    // overrun both (UM 4.3.5). The start is recorded as over an
    // unreported frame, made at the end of that frame's pass, after the
    // toggle. A start of the driver's own (the reconcile's) is recorded
    // the same way, the ask it had spent kept. Under RXAUTR the chip
    // enables the receiver itself (UM 7.2.6). Inside rx_ok (rx_held)
    // _dw1000_rx_restore() has asked already. No read of its own.
    if (dw->config->dblbuff && ! dw->rx_held &&
	! (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_RXAUTR) &&
	_dw1000_rx_frame_due(dw, seen) &&
	(((seen & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
	 ((seen & DW1000_FLG_SYS_STATUS_ICRBP) != 0))) {
	_dw1000_rx_record(dw, rx_mode,
			  host ? wanted : (dw->rx_want == DW1000_RX_WANT_KEEP));
	return 0;
    }

    // Double buffered, a good frame the status read shows standing, not
    // yet reported: the enable below comes before its pass samples
    // DRX_RXPACC_NOSAT, DRX_CAR_INT and LDE_THRESH (UM table 7), and the
    // manual does not say what an enable does to them. With the pointers
    // apart and RXAUTR clear it is the last frame to land, the chip idle
    // since, and the three are its own: sampled now, kept for its pass
    // (dw->rx_live_kept), three reads. Under RXAUTR the chip may have
    // taken a failed frame since, which leaves the pointers where they
    // are: that pass reports them lost (dw->rx_enabled_over). With the
    // pointers on one buffer both are held, and that pass reports the
    // older frame's lost as it is. Not inside rx_ok (rx_held), whose
    // frame is sampled already, nor over a frame sampled by an earlier
    // enable (rx_live_kept): the registers may hold a reception taken
    // since. No status read of its own: only a word read already is
    // asked.
    if (dw->config->dblbuff && ! dw->rx_held && _dw1000_rx_frame_due(dw, seen) &&
	(((seen & DW1000_FLG_SYS_STATUS_HSRBP) != 0) !=
	 ((seen & DW1000_FLG_SYS_STATUS_ICRBP) != 0))) {
	if (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_RXAUTR) {
	    dw->rx_enabled_over = 1;
	} else if (! dw->rx_live_kept) {
	    _dw1000_rx_sample_live(dw, false);
	    dw->rx_live_kept = 1;
	}
    }

    // Trigger receiving by writting to SYS_CTRL
    // UM §7.2.15: System Control Register
    // We will just access the 2 lower bytes to
    //  enable radio, and delayed received if requested
    uint16_t sys_ctrl = DW1000_FLG_SYS_CTRL_RXENAB;
    if (rx_mode & DW1000_RX_DELAYED_START) {
        sys_ctrl |= DW1000_FLG_SYS_CTRL_RXDLYE ;
    }
    _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE, sys_ctrl);
    // The chip's RXFCE record stands until the receiver is up, which a
    // delayed start leaves to its time: the mark stays for it
    if (! (rx_mode & DW1000_RX_DELAYED_START))
	dw->rx_fce_handled = 0;
    _dw1000_rx_irq_release(dw);
    _dw1000_state_rx_started(dw);
    dw->rx_delayed = (rx_mode & DW1000_RX_DELAYED_START) ? 1 : 0;

    // Check for errors if delayed start was requested
    if (rx_mode & DW1000_RX_DELAYED_START) {
	// UM §7.2.17: System Event Status Register
	//  => HPDWARN is in the 4th byte
	uint8_t sys_status = _dw1000_reg_read8(dw, DW1000_REG_SYS_STATUS, 3);
        if ((sys_status & (DW1000_FLG_SYS_STATUS_HPDWARN >> 24)) != 0)  {
	    // Too late: back to IDLE, dropping what the receiver raised
	    _dw1000_txrx_off(dw, DW1000_MSK_SYS_STATUS_ALL_RX_GOOD |
			         DW1000_MSK_SYS_STATUS_ALL_RX_ERR  |
			         DW1000_MSK_SYS_STATUS_ALL_RX_TO);
	    // Stay idle if asked: the host did not want the receiver
	    // on at any other time, so it is not wanted either, and a
	    // standing KEEP would reopen it at the next pass
            if (rx_mode & DW1000_RX_IDLE_ON_DELAY_ERROR) {
		dw->rx_want      = DW1000_RX_WANT_NONE;
		dw->rx_want_mode = DW1000_RX_IMMEDIATE;
		return DW1000_RX_ERR_TOO_LATE;
	    }
	    // Fallback to immediate start
	    _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
				DW1000_FLG_SYS_CTRL_RXENAB);
	    dw->rx_fce_handled = 0;
	    _dw1000_rx_irq_release(dw);
	    _dw1000_state_rx_started(dw);
	    dw->rx_delayed = 0;
	    if (wanted)
		dw->rx_want = DW1000_RX_WANT_KEEP;
	    return 1;
        }
    }

    if (wanted)
	dw->rx_want = DW1000_RX_WANT_KEEP;
    return 0;
}

int dw1000_rx_start(dw1000_t *dw, int8_t rx_mode) {
    return _dw1000_rx_start(dw, rx_mode, true);
}

bool _dw1000_rx_reset_up(dw1000_t *dw) {
    const bool w4r = (dw->state == DW1000_STATE_RX_W4R);

    // Down first, the events kept, as dw1000_rx_start() takes down a
    // listening receiver before an owed reset: the manual asks for the
    // reset after the error, the receiver then being off, and says
    // nothing of one applied to a receiver that listens
    _dw1000_txrx_off(dw, 0);
    dw->rx_reset_due = 1;

    // The caller's status read is not the last word: a frame, an error
    // or a timeout can land between it and the TRXOFF. With the
    // receiver off nothing more lands, and the enable below would be
    // written over what did: left down, the reset owed to the next
    // start. One status read.
    if (_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	(DW1000_FLG_SYS_STATUS_RXFCG | DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
	 DW1000_MSK_SYS_STATUS_ALL_RX_TO))
	return false;

    _dw1000_rx_start(dw, DW1000_RX_IMMEDIATE, false);   // applies the reset
    if (dw->rx_reset_due)
	return false;                   // a frame held: left down
    if (w4r)
	_dw1000_state_rx_expects(dw);   // still the chip's own receive
    return true;
}

void _dw1000_rx_release_polled(dw1000_t *dw, uint32_t status) {
    // The chip's record of an earlier reception is no frame
    // (_dw1000_rx_stale()): nothing to release, the flags cleared
    if (_dw1000_rx_stale(status)) {
	_dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			    DW1000_MSK_SYS_STATUS_ALL_RX);
	return;
    }

    // The receiver is up when RXAUTR has enabled it again, and not over
    // a send on the air, which took it down; RXAUTR clear, the chip is
    // idle once the frame is in (UM §7.2.6).
    const bool up = (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_RXAUTR) &&
		    ! _dw1000_tx_pending(dw);

    // Both buffers held: the pointers on one buffer, a newer frame in
    // the other (the pass's both_held)
    const bool both_held =
	((status & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
	((status & DW1000_FLG_SYS_STATUS_ICRBP) != 0);

    // Cleared and released as the good-frame branch of the pass clears
    // and releases them; a third frame that landed since the caller's
    // read is recovered, as the pass recovers it
    _dw1000_rx_frame_clear(dw, DW1000_MSK_SYS_STATUS_ALL_RX, up, both_held);
    (void)_dw1000_rx_release(dw, both_held, NULL);

    // No pass samples a polled frame: the mark is spent with it
    dw->rx_enabled_over = 0;
    dw->rx_live_kept    = 0;
}
