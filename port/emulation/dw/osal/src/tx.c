/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's transmitter: a send started by the host, at once
 * or at the time programmed into DX_TIME, the frame handed to the medium
 * server, and the TX_DONE the server answers with, applied.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <pthread.h>

#include "model.h"


void dw1000_emulation_drop_next_start(struct dw1000_emulation *e) {
    e_lock(e);
    e->drop_next_start = true;
    e_unlock(e);
}

unsigned dw1000_emulation_rf_writes_in_send(struct dw1000_emulation *e) {
    e_lock(e);
    unsigned count = e->rf_writes_in_send;
    e_unlock(e);
    return count;
}


/*-- Transmit ----------------------------------------------------------*/

/* Airtime of the preamble and the SFD, in device clock ticks: what the
 * chip has to already be transmitting before the RMARKER.
 *
 * APS022 5.4 calls it Ton, and UM 3.3 says the chip derives its internal
 * transmitter start time for a delayed send by subtracting exactly this
 * from the programmed time. Read out of TX_FCTRL rather than taken from
 * the driver, which is the point of a register model.
 *
 * The SFD is the standard one, 64 symbols at 110 kbps and 8 otherwise
 * (UM 4.1.3). A host that has selected the proprietary SFD through
 * CHAN_CTRL.DWSFD gets a Ton short by up to 56 symbols here, which moves
 * the TXPUTE boundary and nothing else.
 */
static uint64_t e_tx_ton(struct dw1000_emulation *e) {
    static const uint16_t plen_symbols[16] = {
	   0,   64, 1024, 4096,    0,  128, 1536,    0,
	   0,  256, 2048,    0,    0,  512,    0,    0,
    };

    uint32_t tx_fctrl = E_REG_IC_READ32_KEY(e, TX_FCTRL);
    unsigned plen     = (tx_fctrl >> DW1000_SFT_TX_FCTRL_TXPSR) & 0xF;
    unsigned bitrate  = (tx_fctrl >> DW1000_SFT_TX_FCTRL_TXBR ) & 0x3;
    unsigned prf      = (tx_fctrl >> DW1000_SFT_TX_FCTRL_TXPRF) & 0x3;

    uint64_t symbols  = plen_symbols[plen]
	              + ((bitrate == DW1000_BITRATE_110KBPS) ? 64 : 8);

    return symbols * ((prf == DW1000_PRF_64MHZ) ? E_TICKS_PER_PSYM_64MHZ
		                                : E_TICKS_PER_PSYM_16MHZ);
}

/* Hand the held frame to the medium server. The mutex must NOT be held;
 * the caller has already moved the state and taken its own copy of the
 * packet, which is what keeps the decision to send and the send itself
 * from being separable.
 */
static int e_tx_deliver(struct dw1000_emulation *e,
			struct dw1000_driver_iopkt *pkt, size_t len) {
    E_ASSERT_UNLOCKED(e);
    /* Not const: rsvc_i() takes void*, and adding a cast here to keep a
     * const that the call cannot honour would say less than this does.
     */
    if (rsvc_i(e->rsvc, RSVC_UWB_IO, pkt, len) < 0) {
	/* As for the receiver. The state matters more here: the caller
	 * has already moved the model to TX, and without this it would
	 * sit there waiting for a TX_DONE that cannot come, refusing
	 * every later command on the "transmit in progress" check.
	 */
	if (e_medium_lost(e))
	    EMU_WARNING("the medium server is not answering; this node"
			" hears and says nothing until it does");
	return -1;
    }
    e_medium_ok(e);
    return 0;
}

/* Move to TX and take a copy of the frame, under one hold. */
static int e_tx_engage(struct dw1000_emulation *e) {
    e_lock(e);
    E_SET_STATE(e, TX);
    struct dw1000_driver_iopkt pkt = e->tx_pkt;
    size_t                     len = e->tx_pktlen;
    e_unlock(e);

    return e_tx_deliver(e, &pkt, len);
}

/* The transmitter enable, as the four transmit event flags see it. UM
 * 7.2.17 has TXFRB, TXPRS, TXPHS and TXFRS "automatically cleared at
 * the next transmitter enable"; for a delayed send that enable is the
 * transmitter's start, Ton ahead of the RMARKER (DW1000.md: TXPRS, TXPHS
 * and TXFRS read clear together from there, the PMSC in TX, TXFRB set).
 * TXFRB is then set, the frame beginning. Then IRQS is settled, as the
 * chip would: the flags cleared may have held the line up, and this
 * send's completion must be a rising edge of its own. TXFRB set can
 * raise the line for a host that has unmasked MTXFRB, so the edge is
 * returned for the caller to fire once the mutex is released. The mutex
 * must be held.
 */
static bool e_tx_enable_flags_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    // 40 bits: TXPUTE is bit 34, and the 32-bit accessors would drop it
    uint64_t sys_status = E_REG_IC_READ40_KEY(e, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXFRB);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXPRS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXPHS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXFRS);
    E_REG_IC_WRITE40_KEY(e, sys_status, SYS_STATUS);
    return e_irq_update_locked(e);
}

/* A delayed send has come due, in two phases on the one slot.
 *
 * At the transmitter's start (TX_WAIT): the model enters TX and the
 * transmit flags take the enable (DW1000.md), nothing goes to the
 * medium, and the slot is re-armed for the RMARKER. At the RMARKER (TX,
 * the re-armed slot current): the frame goes to the medium, so that
 * the server sees it at the instant TX_STAMP names. A TRXOFF or a reset
 * between the two disarms the slot, and the second phase sends nothing.
 *
 * The check and the commitment are one hold. Splitting them (test the
 * state, drop the mutex, retake it and move on) left a window in which
 * a TRXOFF could find nothing armed (the slot having already been
 * dequeued), set the model idle, and then have the frame go out anyway
 * behind the host's back.
 */
void e_deadline_fire_tx(struct dw1000_emulation *e, uint64_t seq) {
    E_ASSERT_UNLOCKED(e);
    struct dw1000_driver_iopkt pkt;
    size_t                     len;
    bool                       edge;

    e_lock(e);
    if (!e_deadline_current_locked(e, E_DEADLINE_TX, seq)) {
	// TRXOFF got here first, or this send has already been replaced.
	EMU_DEBUG("tx: delayed send no longer current, dropped");
	e_unlock(e);
	return;
    }
    if (E_IS_STATE(e, TX_WAIT)) {
	E_SET_STATE(e, TX);
	edge = e_tx_enable_flags_locked(e);
	e_deadline_arm_locked(e, E_DEADLINE_TX, e->tx_rmarker, 0);
	e_unlock(e);

	if (edge) e_irq_fire(e);
	return;
    }
    if (!E_IS_STATE(e, TX)) {
	EMU_DEBUG("tx: delayed send no longer current, dropped");
	e_unlock(e);
	return;
    }
    pkt = e->tx_pkt;
    len = e->tx_pktlen;
    e_unlock(e);

    e_tx_deliver(e, &pkt, len);
}


int dw1000_emulation_send(struct dw1000_emulation *e) {
    e_lock(e);

    uint32_t tx_fctrl   = E_REG_IC_READ32_KEY(e, TX_FCTRL);
    uint32_t sys_ctrl   = E_REG_IC_READ32_KEY(e, SYS_CTRL);
    int      len        = DW1000_GET_VAL(tx_fctrl, TX_FCTRL_TFLE_TFLEN);
    int      offset     = DW1000_GET_VAL(tx_fctrl, TX_FCTRL_TXBOFFS   );
    int      ranging    = DW1000_GET_FLG(tx_fctrl, TX_FCTRL_TR        );
    bool     delayed    = DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TXDLYS    );
    /* WAIT4RESP is not read here: it is acted upon when the server
     * reports the frame sent (DW1000_RSVC_TX_DONE).
     */

    /* Asked for by dw1000_emulation_drop_next_start(): the start is
     * taken and nothing happens, as under Errata TX-1.
     */
    if (e->drop_next_start) {
	e->drop_next_start = false;
	EMU_WARNING("transmit start dropped on request");
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
	E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);
	e_unlock(e);
	return 0;
    }

    /* A TXSTRT written while the receiver is on is dropped, no flag
     * raised and nothing sent: measured on ruby-dw1000's bench, 200
     * raw starts into a listening receiver with no traffic, 200
     * dropped (SYS_STATE 0x4x050500 before and after, the chip still
     * receiving), which is also how one send in six thousand was lost
     * with RXAUTR set. The driver's contract is IDLE before a send, and
     * a host that breaks it now loses the frame the way the chip loses
     * it, rather than the run.
     */
    if (E_IS_STATE(e, RX) || E_IS_STATE(e, RX_WAIT)) {
	EMU_WARNING("transmit start dropped (state=%s)", E_GET_STATE_STR(e));
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
	E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);
	e_unlock(e);
	return 0;
    }

    /* A frame that runs past the end of TX_BUFFER (TXBOFFS + TFLEN
     * above 1024): what the chip does with it is not modelled, so the
     * start is dropped like the others the model cannot honour, and
     * the buffer is never read past its end.
     */
    if (offset + len > DW1000_LEN_TX_BUFFER) {
	EMU_WARNING("transmit start dropped (TXBOFFS %d + TFLEN %d runs"
		    " past TX_BUFFER; not modelled)", offset, len);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
	E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);
	e_unlock(e);
	return 0;
    }

    // Sanity check
    DW1000_ASSERT(E_IS_STATE(e, IDLE),
		  "transmit started from idle");
    DW1000_ASSERT(! DW1000_GET_FLG(sys_ctrl, SYS_CTRL_RXENAB),
		  "transmit started with the receiver off");


    uint8_t flags = 0;
    if (ranging) flags |= DW1000_RSVC_FLG_RANGING;


    /* The transmit flags are not touched yet: an immediate send's enable
     * is below, a delayed send's is the transmitter's start, Ton ahead
     * of the programmed instant (e_deadline_fire_tx()).
     */

    // Sys Ctrl
    // - Suppress auto-FCS transmission
    bool sfcst = DW1000_GET_FLG(sys_ctrl, SYS_CTRL_SFCST);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
    E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);

    /* Build the frame now, not when it goes out. The chip reads TX_BUFFER
     * as it transmits, but a host is told not to touch the buffer while a
     * send is pending, so taking a copy here differs from the chip only
     * for a host that has already broken that rule.
     */
    struct dw1000_driver_iopkt *iopkt = &e->tx_pkt;
    memset(iopkt, 0, sizeof(*iopkt));
    iopkt->drvid            = (uintptr_t) e;
    iopkt->type             = DW1000_RSVC_TX;
    iopkt->tx.flags         = flags;
    iopkt->tx.antenna_delay = E_REG_IC_READ16_KEY(e, TX_ANTD);
    e->tx_antd              = iopkt->tx.antenna_delay;
    iopkt->tx.seq           = ++e->tx_seq;

    // Deal with CRC
    DW1000_ASSERT(len >= 2, "frame long enough to hold the FCS");
    uint16_t crc16;
    if (sfcst) {
	// CRC has been provided, copy
	memcpy(iopkt->tx.frame, &E_REG_DATA_KEY(e, TX_BUFFER)[offset], len);
	// memcpy, not a cast: see the receive path for why
	uint16_t fcs;
	memcpy(&fcs, &iopkt->tx.frame[len - 2], sizeof(fcs));
	crc16 = dw1000_le16_to_cpu(fcs);
    } else {
	// Compute CRC16 CCITT
	crc16 = e_crc16_ccitt(&E_REG_DATA_KEY(e, TX_BUFFER)[offset], len - 2);

	// Copy data and CRC
	uint16_t crc16_le = dw1000_cpu_to_le16(crc16);
        memcpy(iopkt->tx.frame, &E_REG_DATA_KEY(e, TX_BUFFER)[offset], len - 2);
	memcpy(&iopkt->tx.frame[len-2], (uint8_t *)&crc16_le, 2);
    }

    e->tx_pktlen  = DW1000_DRIVER_PKTLEN_TX(len);
    e->tx_delayed = delayed;

    EMU_DEBUG("tx_start: %s packet"
	      " (offset=%d, size=%d, auto-crc=%c"
	      " crc16=0x%04" PRIx16 ")",
	      delayed ? "holding" : "sending",
	      offset, len, sfcst ? 'N': 'Y', crc16);

    if (!delayed) {
	e->tx_rawst = 0;
	bool edge = e_tx_enable_flags_locked(e);
	e_unlock(e);

	if (edge) e_irq_fire(e);
	return e_tx_engage(e);
    }

    /* Delayed send. UM 3.3: the programmed time is the RMARKER, "the raw
     * TX time, TX_RAWST ... before the antenna delay is added", its low
     * nine bits ignored. The chip works back from it by Ton to an
     * internal start time, waits for the counter to reach that, and
     * begins preamble.
     */
    uint64_t now   = e_clock_full();
    uint64_t dx    = E_REG_IC_READ40_KEY(e, DX_TIME) & ~0x1FFull;
    uint64_t ton   = e_tx_ton(e);
    uint64_t start = (dx - ton) & E_CLOCK_MASK;

    /* UM 3.3: "it is the internal start time mentioned above that is used
     * when deciding whether to set the HPDWARN event", and UM 7.2.17
     * makes HPDWARN a condition rather than an event, so nothing is
     * set here. e_status_derived_locked() answers it from how far the start
     * time still is, every time SYS_STATUS is read, and TRXOFF clears it
     * by disarming.
     *
     * Neither flag cancels anything. UM 3.3 is explicit that a long delay
     * may be intended, that HPDWARN "can be ignored and the transmission
     * will begin at the allotted time", and that stopping it is the
     * host's move, by TRXOFF. So the send is armed either way and the
     * driver's own policy decides.
     *
     * The lap is chosen on the start time and not on the RMARKER. For a
     * start time just behind us the chip waits almost a whole period for
     * the counter to come round to it, and the RMARKER follows Ton after
     * that, which is a different lap from the one the RMARKER alone
     * would have picked.
     */
    e->tx_start   = e_clock_forward(now, start);
    e->tx_rmarker = e->tx_start + ton;
    e->tx_rawst   = dx;

    E_SET_STATE(e, TX_WAIT);
    e_deadline_arm_locked(e, E_DEADLINE_TX, e->tx_start, 0);

    EMU_DEBUG("tx_start: delayed, preamble in %" PRId64 " ticks,"
	      " RMARKER at 0x%010" PRIx64,
	      (int64_t)(e->tx_start - now), dx);

    e_unlock(e);
    return 0;
}


/* The TX_DONE case of rsvc_uwb_handler(), with the model's mutex held.
 * Returns false when the completion is ignored, the model left as it
 * was and the interrupt line not recomputed.
 */
bool e_tx_done_locked(struct dw1000_emulation *e,
		      struct dw1000_driver_iopkt *iopkt) {
    E_ASSERT_LOCKED(e);
    EMU_DEBUG("RSVC INT <TX_DONE> (ts=0x%010" PRIx64 ", seq=%" PRIu32 ")",
	      (uint64_t)iopkt->tx_done.timestamp,
	      (uint32_t)iopkt->tx_done.seq);

    /* Only if a transmission is actually in progress. A TRXOFF while
     * the frame was on its way to the server aborts it, and the chip
     * then raises no TXFRS and calls nothing back; without this check
     * the late reply would report a frame the host has cancelled, and
     * would drag whatever state the host has since reached (a fresh
     * receive, say) back to IDLE behind its back.
     */
    if (! E_IS_STATE(e, TX)) {
	EMU_WARNING("transmit completion ignored (state=%s)",
		    E_GET_STATE_STR(e));
	return false;
    }
    /* The same, when the host has started another send since: the
     * model is in TX again, but for that send. The late completion
     * of the abandoned one would end it early with the wrong TXFRS
     * and timestamp.
     */
    if (iopkt->tx_done.seq != e->tx_seq) {
	EMU_WARNING("transmit completion ignored (send %" PRIu32
		    ", current %" PRIu32 ")",
		    (uint32_t)iopkt->tx_done.seq, e->tx_seq);
	return false;
    }

    /* The antenna delay this send was built with, the one the server
     * was told and stamped with: a host may rewrite TX_ANTD while the
     * frame is on the air, and the stamps are this send's.
     */
    uint64_t antd = e->tx_antd;
    uint64_t raw;

    if (e->tx_delayed) {
	/* A delayed send does not need to be told when it happened:
	 * UM 3.3 says the chip works its transmitter start time
	 * backwards from the programmed time precisely so that the
	 * RMARKER lands on it, so TX_RAWST *is* DX_TIME with its low
	 * nine bits cleared, and TX_STAMP is that plus the antenna
	 * delay. The server's own stamp is discarded here; it carries
	 * the scheduling jitter of the moment this node got round to
	 * sending the request, which the chip would not have.
	 *
	 * That jitter is not gone, only moved: it is still in the
	 * arrival times the server computes for every *other* node,
	 * which have no such register to be corrected from. Closing
	 * that needs a field on the wire, and the protocol has none;
	 * see port/emulation/README.md.
	 */
	raw = e->tx_rawst;
    } else {
	uint64_t tx_time = dw1000_le64_to_cpu(iopkt->tx_done.timestamp);
	raw = (tx_time - antd) & E_CLOCK_MASK;

	// Assert that the transmission time as been generated
	// taking into account clock transmission at a 512-tick boundary
	DW1000_ASSERT(raw == DW1000_CLOCK_ROUNDUP(raw),
		      "transmit timestamp on a 512-tick boundary");
    }

    E_REG_IC_WRITE40_KEY(e, (raw + antd) & E_CLOCK_MASK,
			 TX_TIME, TX_TIME_TX_STAMP);
    E_REG_IC_WRITE40_KEY(e, raw, TX_TIME, TX_TIME_TX_RAWST);
    e->tx_delayed = false;

    // Mark every part of the packet as transmitted
    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXPRS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXPHS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXFRS);
    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);

    // Check if we need to move to RX or IDLE
    uint32_t sys_ctrl = E_REG_IC_READ32_KEY(e, SYS_CTRL);
    bool rx_enable = DW1000_GET_FLG(sys_ctrl, SYS_CTRL_WAIT4RESP);

    if (rx_enable) {
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_WAIT4RESP);
	E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);
	E_SET_STATE(e, RX);

	/* This is a receiver turn-on like any other, so the timeouts
	 * start counting here too: UM 7.2.14 says the frame wait
	 * timeout starts "each time the receiver is enabled", and
	 * without this a host that armed RX_FWTO and sent with
	 * WAIT4RESP would wait for a reply that never times out.
	 *
	 * W4R_TIM, the programmable turnaround delay of ACK_RESP_T,
	 * is not modelled: the receiver comes on immediately.
	 */
	e_rx_arm_timeouts_locked(e, e_clock_full());
    } else {
	E_SET_STATE(e, IDLE);
    }

    return true;
}
