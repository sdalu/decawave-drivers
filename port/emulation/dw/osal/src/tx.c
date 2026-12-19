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

#include "model.h"


/*-- Transmit ----------------------------------------------------------*/

/* One W4R_TIM unit, in device clock ticks: 128 system clock cycles
 * (UM 7.2.28), a cycle being 4 chips of 499.2 MHz at 128 ticks each. */
#define E_TICKS_PER_W4R		(128 * 4 * 128)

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
static uint64_t e_tx_ton(struct emu_core *c) {
    static const uint16_t plen_symbols[16] = {
	   0,   64, 1024, 4096,    0,  128, 1536,    0,
	   0,  256, 2048,    0,    0,  512,    0,    0,
    };

    uint32_t tx_fctrl = E_REG_IC_READ32_KEY(c, TX_FCTRL);
    unsigned plen     = (tx_fctrl >> DW1000_SFT_TX_FCTRL_TXPSR) & 0xF;
    unsigned bitrate  = (tx_fctrl >> DW1000_SFT_TX_FCTRL_TXBR ) & 0x3;
    unsigned prf      = (tx_fctrl >> DW1000_SFT_TX_FCTRL_TXPRF) & 0x3;

    uint64_t symbols  = plen_symbols[plen]
	              + ((bitrate == DW1000_BITRATE_110KBPS) ? 64 : 8);

    return symbols * ((prf == DW1000_PRF_64MHZ) ? E_TICKS_PER_PSYM_64MHZ
		                                : E_TICKS_PER_PSYM_16MHZ);
}

/* Queue a copy of the held frame for the medium (struct emu_out), in
 * the hold that decided to send it: the decision and the frame that goes
 * out cannot be separated. The entry point that runs the transition
 * takes it out of the queue in the same hold (emu_core_take_tx()) and
 * sends it once the hold is over, so a second frame never finds the
 * first still queued.
 */
static void e_tx_queue_locked(struct emu_core *c) {
    DW1000_ASSERT(!c->out.tx_ready, "one frame queued at a time");
    c->out.tx.pkt   = c->tx_pkt;
    c->out.tx.len   = c->tx_pktlen;
    c->out.tx_ready = true;
}

/* The transmitter enable, as the four transmit event flags see it. UM
 * 7.2.17 has TXFRB, TXPRS, TXPHS and TXFRS "automatically cleared at
 * the next transmitter enable"; for a delayed send that enable is the
 * transmitter's start, Ton ahead of the RMARKER (DW1000.md: TXPRS, TXPHS
 * and TXFRS read clear together from there, the PMSC in TX, TXFRB set).
 * TXFRB is then set, the frame beginning. Then IRQS is settled, as the
 * chip would: the flags cleared may have held the line up, and this
 * send's completion must be a rising edge of its own. TXFRB set can
 * raise the line for a host that has unmasked MTXFRB; the edge is
 * counted with the others.
 */
static void e_tx_enable_flags_locked(struct emu_core *c,
				     emu_time_t now) {
    // 40 bits: TXPUTE is bit 34, and the 32-bit accessors would drop it
    uint64_t sys_status = E_REG_IC_READ40_KEY(c, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXFRB);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXPRS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXPHS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXFRS);
    E_REG_IC_WRITE40_KEY(c, sys_status, SYS_STATUS);
    e_irq_update_locked(c, now);
}

/* A delayed send has come due, in two phases on the one slot.
 *
 * At the transmitter's start (TX_WAIT): the model enters TX and the
 * transmit flags take the enable (DW1000.md), nothing goes to the
 * medium, and the slot is re-armed for the RMARKER. At the RMARKER (TX):
 * the frame goes to the medium, so that the server sees it at the
 * instant TX_STAMP names. A TRXOFF or a reset between the two disarms
 * the slot, and the second phase sends nothing.
 */
void e_fire_tx(struct emu_core *c, emu_time_t now,
	       emu_time_t at, uint64_t arg) {
    (void)at; (void)arg;

    if (E_IS_STATE(c, TX_WAIT)) {
	E_SET_STATE(c, TX, now);
	e_tx_enable_flags_locked(c, now);
	e_deadline_arm_locked(c, E_DEADLINE_TX, c->tx_rmarker, 0);
	return;
    }
    if (!E_IS_STATE(c, TX)) {
	EMU_DEBUG("tx: delayed send no longer current, dropped");
	return;
    }
    e_tx_queue_locked(c);
}


/* TXSTRT, in the hold of the SYS_CTRL write that carries it. */
void e_tx_start_locked(struct emu_core *c, emu_time_t now) {

    uint32_t tx_fctrl   = E_REG_IC_READ32_KEY(c, TX_FCTRL);
    uint32_t sys_ctrl   = E_REG_IC_READ32_KEY(c, SYS_CTRL);
    int      len        = DW1000_GET_VAL(tx_fctrl, TX_FCTRL_TFLE_TFLEN);
    int      offset     = DW1000_GET_VAL(tx_fctrl, TX_FCTRL_TXBOFFS   );
    int      ranging    = DW1000_GET_FLG(tx_fctrl, TX_FCTRL_TR        );
    bool     delayed    = DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TXDLYS    );
    /* WAIT4RESP is not read here: it is acted upon when the server
     * reports the frame sent (DW1000_RSVC_TX_DONE).
     */

    /* Errata 1.4 3.2 (RX-1): the send command, taken or dropped below. */
    e_rx1_send_locked(c);

    /* A host send is no automatic ACK, whatever one a TRXOFF left. */
    c->ack_tx = false;

    /* Asked for by dw1000_emulation_drop_next_start(): the start is
     * taken and nothing happens, as under Errata TX-1.
     */
    if (c->drop_next_start) {
	c->drop_next_start = false;
	EMU_WARNING("transmit start dropped on request");
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
	E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);
	return;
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
    if (E_IS_STATE(c, RX) || E_IS_STATE(c, RX_WAIT)) {
	EMU_WARNING("transmit start dropped (state=%s)", E_GET_STATE_STR(c));
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
	E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);
	return;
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
	E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);
	return;
    }

    /* A frame longer than DW1000_FRAME_MAXSIZE does not fit the wire
     * packet's frame (iopkt->tx.frame), whose layout the medium reads
     * as it stands: the start is dropped like the others.
     */
    if (len > DW1000_FRAME_MAXSIZE) {
	EMU_WARNING("transmit start dropped (TFLEN %d above"
		    " DW1000_FRAME_MAXSIZE %d; not modelled)",
		    len, DW1000_FRAME_MAXSIZE);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
	DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
	E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);
	return;
    }

    // Sanity check
    DW1000_ASSERT(E_IS_STATE(c, IDLE),
		  "transmit started from idle");
    DW1000_ASSERT(! DW1000_GET_FLG(sys_ctrl, SYS_CTRL_RXENAB),
		  "transmit started with the receiver off");


    uint8_t flags = 0;
    if (ranging) flags |= DW1000_RSVC_FLG_RANGING;


    /* The transmit flags are not touched yet: an immediate send's enable
     * is below, a delayed send's is the transmitter's start, Ton ahead
     * of the programmed instant (e_fire_tx()).
     */

    // Sys Ctrl
    // - Suppress auto-FCS transmission
    bool sfcst = DW1000_GET_FLG(sys_ctrl, SYS_CTRL_SFCST);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
    E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);

    /* Build the frame now, not when it goes out. The chip reads TX_BUFFER
     * as it transmits, but a host is told not to touch the buffer while a
     * send is pending, so taking a copy here differs from the chip only
     * for a host that has already broken that rule.
     */
    struct dw1000_driver_iopkt *iopkt = &c->tx_pkt;
    memset(iopkt, 0, sizeof(*iopkt));
    iopkt->type             = DW1000_RSVC_TX;
    iopkt->tx.flags         = flags;
    iopkt->tx.antenna_delay = E_REG_IC_READ16_KEY(c, TX_ANTD);
    c->tx_antd              = iopkt->tx.antenna_delay;
    iopkt->tx.seq           = ++c->tx_seq;

    // Deal with CRC
    DW1000_ASSERT(len >= 2, "frame long enough to hold the FCS");
    uint16_t crc16;
    if (sfcst) {
	// CRC has been provided, copy
	memcpy(iopkt->tx.frame, &E_REG_DATA_KEY(c, TX_BUFFER)[offset], len);
	// memcpy, not a cast: see the receive path for why
	uint16_t fcs;
	memcpy(&fcs, &iopkt->tx.frame[len - 2], sizeof(fcs));
	crc16 = dw1000_le16_to_cpu(fcs);
    } else {
	// Compute CRC16 CCITT
	crc16 = e_crc16_ccitt(&E_REG_DATA_KEY(c, TX_BUFFER)[offset], len - 2);

	// Copy data and CRC
	uint16_t crc16_le = dw1000_cpu_to_le16(crc16);
        memcpy(iopkt->tx.frame, &E_REG_DATA_KEY(c, TX_BUFFER)[offset], len - 2);
	memcpy(&iopkt->tx.frame[len-2], (uint8_t *)&crc16_le, 2);
    }

    c->tx_pktlen  = DW1000_DRIVER_PKTLEN_TX(len);
    c->tx_delayed = delayed;

    EMU_DEBUG("tx_start: %s packet"
	      " (offset=%d, size=%d, auto-crc=%c"
	      " crc16=0x%04" PRIx16 ")",
	      delayed ? "holding" : "sending",
	      offset, len, sfcst ? 'N': 'Y', crc16);

    /* An immediate send: the enable, TX and the frame queued, in this
     * one hold.
     */
    if (!delayed) {
	c->tx_rawst = 0;
	e_tx_enable_flags_locked(c, now);
	E_SET_STATE(c, TX, now);
	e_tx_queue_locked(c);
	return;
    }

    /* Delayed send. UM 3.3: the programmed time is the RMARKER, "the raw
     * TX time, TX_RAWST ... before the antenna delay is added", its low
     * nine bits ignored. The chip works back from it by Ton to an
     * internal start time, waits for the counter to reach that, and
     * begins preamble.
     */
    uint64_t dx    = E_REG_IC_READ40_KEY(c, DX_TIME) & ~0x1FFull;
    uint64_t ton   = e_tx_ton(c);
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
    c->tx_start   = e_clock_forward(now, start);
    c->tx_rmarker = c->tx_start + ton;
    c->tx_rawst   = dx;

    E_SET_STATE(c, TX_WAIT, now);
    e_deadline_arm_locked(c, E_DEADLINE_TX, c->tx_start, 0);

    EMU_DEBUG("tx_start: delayed, preamble in %" PRId64 " ticks,"
	      " RMARKER at 0x%010" PRIx64,
	      (int64_t)(c->tx_start - now), dx);
}


/* The transmit completion of emu_node_tx_done(). Returns false when the
 * completion is ignored, the model left as it was and the interrupt line
 * not recomputed.
 */
bool e_tx_done_locked(struct emu_core *c, emu_time_t now,
		      uint64_t stamp, uint32_t seq) {
    EMU_DEBUG("RSVC INT <TX_DONE> (ts=0x%010" PRIx64 ", seq=%" PRIu32 ")",
	      stamp, seq);

    /* Only if a transmission is actually in progress. A TRXOFF while
     * the frame was on its way to the server aborts it, and the chip
     * then raises no TXFRS and calls nothing back; without this check
     * the late reply would report a frame the host has cancelled, and
     * would drag whatever state the host has since reached (a fresh
     * receive, say) back to IDLE behind its back.
     */
    if (! E_IS_STATE(c, TX)) {
	EMU_WARNING("transmit completion ignored (state=%s)",
		    E_GET_STATE_STR(c));
	return false;
    }
    /* The same, when the host has started another send since: the
     * model is in TX again, but for that send. The late completion
     * of the abandoned one would end it early with the wrong TXFRS
     * and timestamp.
     */
    if (seq != c->tx_seq) {
	EMU_WARNING("transmit completion ignored (send %" PRIu32
		    ", current %" PRIu32 ")",
		    seq, c->tx_seq);
	return false;
    }

    /* The antenna delay this send was built with, the one the server
     * was told and stamped with: a host may rewrite TX_ANTD while the
     * frame is on the air, and the stamps are this send's.
     */
    uint64_t antd = c->tx_antd;
    uint64_t raw;

    if (c->tx_delayed) {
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
	raw = c->tx_rawst;
    } else {
	raw = (stamp - antd) & E_CLOCK_MASK;

	// Assert that the transmission time as been generated
	// taking into account clock transmission at a 512-tick boundary
	DW1000_ASSERT(raw == DW1000_CLOCK_ROUNDUP(raw),
		      "transmit timestamp on a 512-tick boundary");
    }

    E_REG_IC_WRITE40_KEY(c, (raw + antd) & E_CLOCK_MASK,
			 TX_TIME, TX_TIME_TX_STAMP);
    E_REG_IC_WRITE40_KEY(c, raw, TX_TIME, TX_TIME_TX_RAWST);
    c->tx_delayed = false;

    // Mark every part of the packet as transmitted
    uint32_t sys_status = E_REG_IC_READ32_KEY(c, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXPRS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXPHS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXFRS);
    E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);

    /* An automatic ACK sent (UM 5.3): the receiver back on, or the chip
     * idle, as decided at the frame's end (e_rx_complete_locked()). */
    if (c->ack_tx) {
	c->ack_tx = false;
	if (c->ack_rx_after) {
	    E_SET_STATE(c, RX, now);
	    e_rx_arm_timeouts_locked(c, now);
	} else {
	    E_SET_STATE(c, IDLE, now);
	}
	return true;
    }

    // Check if we need to move to RX or IDLE
    uint32_t sys_ctrl = E_REG_IC_READ32_KEY(c, SYS_CTRL);
    bool rx_enable = DW1000_GET_FLG(sys_ctrl, SYS_CTRL_WAIT4RESP);
    uint32_t w4r_tim = E_REG_IC_READ32_KEY(c, ACK_RESP_T) &
		       DW1000_MSK_ACK_RESP_T_W4R_TIM;

    if (rx_enable && (w4r_tim != 0)) {
	/* W4R_TIM, "the turn-around time between TX complete and RX
	 * enable", in "units of approximately 1 us, or 128 system clock
	 * cycles" (UM 7.2.28, p. 103): 128 cycles of 124.8 MHz (UM 1.2,
	 * p. 8), 512 ticks each. WAIT4RESP stays set until the receiver
	 * comes on (UM 7.2.15). The wait is the delayed receive's state,
	 * RX_WAIT: what SYS_STATE reads meanwhile is not documented.
	 */
	E_SET_STATE(c, RX_WAIT, now);
	e_deadline_arm_locked(c, E_DEADLINE_RX,
			      now + (uint64_t)w4r_tim * E_TICKS_PER_W4R,
			      E_RX_ARG_W4R);
    } else if (rx_enable) {
	/* This is a receiver turn-on like any other, so the timeouts
	 * start counting here too: UM 7.2.14 says the frame wait
	 * timeout starts "each time the receiver is enabled", and
	 * without this a host that armed RX_FWTO and sent with
	 * WAIT4RESP would wait for a reply that never times out.
	 */
	e_rx_w4r_on_locked(c, now);
    } else {
	E_SET_STATE(c, IDLE, now);
    }

    return true;
}


/* An automatic ACK goes out (UM 5.3, armed by e_rx_complete_locked()):
 * "the 5-octet MAC acknowledgement frame as defined by IEEE
 * 802.15.4-2011": the frame control of an acknowledgement (type 2, UM
 * table 62), its Frame Pending bit AACKPEND's (UM 5.3.4, p. 53), the
 * acknowledged frame's sequence number (UM 11.3, p. 223), the FCS. The
 * other frame control bits, the frame version among them, are left 0:
 * the manual does not give them. Sent as an immediate send is, its
 * transmit flags and stamps as any send's; the preamble length of UM
 * tables 8 and 9 is not modelled (the wire carries no preamble).
 */
void e_fire_ack(struct emu_core *c, emu_time_t now,
		emu_time_t at, uint64_t arg) {
    (void)at; (void)arg;

    if (!E_IS_STATE(c, TX) || !c->ack_tx) {
	EMU_DEBUG("autoack: no longer current, dropped");
	return;
    }

    const bool pend = DW1000_GET_FLG(E_REG_IC_READ32_KEY(c, SYS_CFG),
				     SYS_CFG_AACKPEND);
    uint8_t ack[5] = { (uint8_t)(0x02 | (pend ? 0x10 : 0)), 0x00, c->ack_seq };
    const uint16_t crc16 = e_crc16_ccitt(ack, 3);
    ack[3] = (uint8_t)crc16;
    ack[4] = (uint8_t)(crc16 >> 8);

    struct dw1000_driver_iopkt *iopkt = &c->tx_pkt;
    memset(iopkt, 0, sizeof(*iopkt));
    iopkt->type             = DW1000_RSVC_TX;
    iopkt->tx.antenna_delay = E_REG_IC_READ16_KEY(c, TX_ANTD);
    c->tx_antd              = iopkt->tx.antenna_delay;
    iopkt->tx.seq           = c->tx_seq;
    memcpy(iopkt->tx.frame, ack, sizeof(ack));
    c->tx_pktlen  = DW1000_DRIVER_PKTLEN_TX(sizeof(ack));
    c->tx_delayed = false;
    c->tx_rawst   = 0;

    EMU_DEBUG("autoack: sending the ACK of #%u", c->ack_seq);
    e_tx_enable_flags_locked(c, now);
    e_tx_queue_locked(c);
}
