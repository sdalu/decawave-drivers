/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The core: the chip as a passive object (core.h). The SPI write with
 * the command it carries, the SPI read, the reset, the inputs from the
 * medium, the knobs' bodies and the takes of what a transition queued.
 * The node (node.c) serialises every call and reads the instant each
 * input happens at; nothing here blocks, reads a clock or takes a lock.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "model.h"


char *e_state[] = {
    [E_STATE_OFF      ] = "OFF",
    [E_STATE_WAKEUP   ] = "WAKEUP",
    [E_STATE_INIT     ] = "INIT",
    [E_STATE_IDLE     ] = "IDLE",
    [E_STATE_SLEEP    ] = "SLEEP",
    [E_STATE_DEEPSLEEP] = "DEEPSLEEP",
    [E_STATE_TX       ] = "TX",
    [E_STATE_RX	      ] = "RX",
    [E_STATE_SNOOZE   ] = "SNOOZE",
    [E_STATE_TX_WAIT  ] = "TX_WAIT",
    [E_STATE_RX_WAIT  ] = "RX_WAIT"
};

/*-- Frame check sequence ----------------------------------------------*/

/* The 802.15.4 FCS, which the chip appends on transmission and checks on
 * reception, and the driver has none of its own.
 * From zephyr lib/crc/crc16_sw.c
 */
uint16_t
e_crc16_ccitt(const uint8_t *src, size_t len)
{
    uint16_t seed = 0x0000;
    for (; len > 0; len--) {
	uint8_t e, f;

	e = seed ^ *src++;
	f = e ^ (e << 4);
	seed = (seed >> 8) ^ ((uint16_t)f << 8) ^ ((uint16_t)f << 3) ^ ((uint16_t)f >> 4);
    }
    return seed;
}

/*-- Reset -------------------------------------------------------------*/

/* The chip's digital part back to its reset state: registers at their
 * reset values, the transceiver idle, nothing programmed. Shared by the
 * RSTn reset and the soft reset (e_soft_reset_locked()).
 */
static void e_digital_reset_locked(struct emu_core *c, emu_time_t now) {
    E_SET_STATE(c, IDLE, now);

    /* Whatever was programmed is gone with the rest. Without this a
     * delayed send armed before the reset would still fire afterwards,
     * into a model that has forgotten it.
     */
    e_deadline_disarm_all_locked(c);
    c->tx_delayed = false;
    c->tx_rawst   = 0;
    c->tx_start   = 0;
    c->tx_rmarker = 0;
    c->tx_pktlen  = 0;

    /* The line is deasserted by the reset, and the model's memory of its
     * level has to go with it: a stale `true` here would swallow the
     * first rising edge after the reset, which is the one that says the
     * chip came back.
     */
    c->irq = false;

    /* Both pointers to set 0 and nothing outstanding. DIS_DRXB is part
     * of the reset SYS_CFG written below, so the model comes up single
     * buffered, which is what the chip does (UM 4.3.1).
     */
    c->dblbuff   = false;
    c->rbp_host = 0;
    c->rbp_ic   = 0;
    c->pending  = 0;
    c->tx_past_127 = false;
    c->rx1_unread  = false;

    // Nothing has been received, so there are no flags of a last one
    e_rx_live_clear_locked(c);

    memset(&c->lde_rx_diag, 0, sizeof(c->lde_rx_diag));
    c->lde_rx_stamp = 0;
    c->lde_rx_rawst = 0;
    c->lde_crc_ok   = false;

    // Clear everything
    for (int i = 0 ; i < DW1000_COUNT_REGISTERS ; i++) {
	struct e_register *r = &c->reg[i];
	if ((r->data[0] != NULL))
	    memset(r->data[0], 0, r->size);
	if ((r->data[1] != NULL) &&
	    (r->data[1] != r->data[0]))
	    memset(r->data[1], 0, r->size);
    }

    E_REG_IC_WRITE32_KEY(c, 0xDECA0130, DEV_ID);

    uint32_t sys_cfg =
	DW1000_FLG_SYS_CFG_DIS_DRXB |
	DW1000_FLG_SYS_CFG_HIRQ_POL ;
    E_REG_IC_WRITE32_KEY(c, sys_cfg, SYS_CFG);

    uint32_t tx_fctrl =
	(127                    << DW1000_SFT_TX_FCTRL_TFLEN  ) |
	(DW1000_BITRATE_850KBPS << DW1000_SFT_TX_FCTRL_TXBR   ) |
	(DW1000_PRF_64MHZ       << DW1000_SFT_TX_FCTRL_TXPRF  ) |
	(DW1000_PLEN_1024       << DW1000_SFT_TX_FCTRL_TXPSR  ) |
	(0                      << DW1000_SFT_TX_FCTRL_TXBOFFS) ;
    E_REG_IC_WRITE32_KEY(c, tx_fctrl, TX_FCTRL);

    uint32_t chan_ctrl =
	(5 << DW1000_SFT_CHAN_CTRL_TX_CHAN) |
	(5 << DW1000_SFT_CHAN_CTRL_RX_CHAN) ;
    E_REG_IC_WRITE32_KEY(c, chan_ctrl, CHAN_CTRL);

    uint32_t gpio_ctrl =
	(DW1000_VAL_GPIO_0_GPIO << DW1000_SFT_GPIO_MSGP0) |
	(DW1000_VAL_GPIO_1_GPIO << DW1000_SFT_GPIO_MSGP1) |
	(DW1000_VAL_GPIO_2_GPIO << DW1000_SFT_GPIO_MSGP2) |
	(DW1000_VAL_GPIO_3_GPIO << DW1000_SFT_GPIO_MSGP3) |
	(DW1000_VAL_GPIO_4_GPIO << DW1000_SFT_GPIO_MSGP4) |
	(DW1000_VAL_GPIO_5_GPIO << DW1000_SFT_GPIO_MSGP5) |
	(DW1000_VAL_GPIO_6_GPIO << DW1000_SFT_GPIO_MSGP6) |
	(DW1000_VAL_GPIO_7_SYNC << DW1000_SFT_GPIO_MSGP7) |
	(DW1000_VAL_GPIO_8_IRQ  << DW1000_SFT_GPIO_MSGP8) ;
    E_REG_IC_WRITE32_KEY(c, gpio_ctrl, GPIO_CTRL);

    /* LDERUNE is the one PMSC_CTRL1 bit the model reads, and it comes
     * up set: the driver sets it nowhere, so a node that loads the LDE
     * gets LDEDONE only because the reset left the run enabled. Left
     * at zero here, every frame would be received as with the LDE off.
     */
    E_REG_IC_WRITE32_KEY(c, DW1000_FLG_PMSC_CTRL1_LDERUNE, PMSC, PMSC_CTRL1);


    uint32_t sys_status = 0;
    DW1000_SET_FLG(sys_status, SYS_STATUS_CPLOCK);

    E_REG_IC_WRITE32_KEY(c, sys_status, SYS_STATUS);
}

/* The chip as RSTn's release leaves it. The reset reads no clock: @p now
 * is the input's instant, which nothing here depends on.
 */
void emu_core_reset(struct emu_core *c, emu_time_t now) {
    (void)now;

    e_digital_reset_locked(c, now);
    c->lde_loaded = false;

    /* No receive plan survives the reset, queued or standing: a plan a
     * step forgot to take back must not follow the chip through a hard
     * reset.
     */
    memset(&c->rx_default, 0, sizeof(c->rx_default));
    c->rx_queue_head = 0;
    c->rx_queue_len  = 0;
}

/* The soft reset of UM 7.2.50.1 (p. 196): PMSC_CTRL0's SOFTRESET, bits
 * 31-28, "cleared to zero to force a reset". "These four bits reset the
 * IC TX, RX, Host Interface and the PMSC itself", and "The AON block is
 * not reset by this activity". So the digital reset of RSTn, AON left
 * as it was. Taken at the write that clears all four; the write that
 * sets them back is stored as any other. What the AON then does on
 * AON_WCFG's configuration is not modelled (AON is storage), nor is any
 * other pattern of the four bits but the receiver-only one, which is
 * counted (e_rx_reset_exposed_locked()) and changes nothing. The
 * receive plans are the test's, not the chip's, and stay.
 */
static void e_soft_reset_locked(struct emu_core *c, emu_time_t now,
				uint8_t reg, size_t offset,
				const uint8_t *data, size_t datalen) {
    const size_t at = DW1000_OFF_PMSC_CTRL0_SOFTRESET;

    if ((reg != DW1000_REG_PMSC) || (offset > at) ||
	(offset + datalen <= at) || ((data[at - offset] & 0xF0) != 0x00))
	return;

    uint8_t aon[sizeof(c->reg_AON)];
    memcpy(aon, c->reg_AON, sizeof(aon));

    EMU_DEBUG("soft reset");
    e_digital_reset_locked(c, now);

    memcpy(c->reg_AON, aon, sizeof(aon));
}

void emu_core_init(struct emu_core *c) {
    E_SET_STATE(c, OFF, 0);
    e_reg_attach(c);
    emu_core_reset(c, 0);
}


void emu_core_reset_line(struct emu_core *c, emu_time_t now, bool held) {
    (void)now;
    c->reset_held = held;
}

bool emu_core_irq_level(const struct emu_core *c) {
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (c->irq_stuck != 0)
	return c->irq_stuck == 2;
#endif
    return c->irq;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
void emu_core_reset_hold_ignore(struct emu_core *c, bool ignore) {
    c->reset_hold_ignored = ignore;
}

void emu_core_spi_fault(struct emu_core *c,
			const struct dw1000_emulation_spi_fault *f) {
    c->spi_fault_on    = f != NULL;
    c->spi_fault_reads = 0;
    if (f != NULL)
	c->spi_fault = *f;
}

void emu_core_irq_stuck(struct emu_core *c, int level) {
    c->irq_stuck = level < 0 ? 0 : level + 1;
}

unsigned emu_core_rx_resets_exposed(const struct emu_core *c) {
    return c->rx_resets_exposed;
}

/* The receiver reset of UM 4.1.6, PMSC_CTRL0 bit 28 written 0 with the
 * three bits above it 1 (0xE0 in the SOFTRESET octet), written while a
 * buffer holds a frame the host has not released or the receiver is
 * enabled: counted, the register taking the write as any other. What
 * the chip does then is not documented, and the model claims nothing of
 * it; the count lets a test say the host never asks. Unreleased frame:
 * double buffered, a buffer pending; single buffered, RXFCG standing. */
static void e_rx_reset_exposed_locked(struct emu_core *c, uint8_t reg,
				      size_t offset, const uint8_t *data,
				      size_t datalen) {
    const size_t at = DW1000_OFF_PMSC_CTRL0_SOFTRESET;

    if ((reg != DW1000_REG_PMSC) || (offset > at) ||
	(offset + datalen <= at) || ((data[at - offset] & 0xF0) != 0xE0))
	return;

    const bool frame = c->dblbuff
	? (c->pending > 0)
	: DW1000_GET_FLG(E_REG_IC_READ32_KEY(c, SYS_STATUS),
			 SYS_STATUS_RXFCG);
    if (frame || E_IS_STATE(c, RX) || E_IS_STATE(c, RX_WAIT))
	c->rx_resets_exposed++;
}

/* The octets a damaged read hands the host, the model left as it is. */
static void e_spi_fault_locked(struct emu_core *c, uint8_t reg,
			       uint8_t *data, size_t datalen) {
    const struct dw1000_emulation_spi_fault *f = &c->spi_fault;

    if (!c->spi_fault_on || (f->reg >= 0 && f->reg != reg))
	return;
    switch (f->when) {
    case DW1000_EMULATION_SPI_FAULT_ALWAYS:
	break;
    case DW1000_EMULATION_SPI_FAULT_RX:
	if (!E_IS_STATE(c, RX))
	    return;
	break;
    case DW1000_EMULATION_SPI_FAULT_TX:
	if (!E_IS_STATE(c, TX))
	    return;
	break;
    }
    if (f->every > 1 && (c->spi_fault_reads++ % f->every) != 0)
	return;
    for (size_t i = 0; i < datalen; i++)
	if ((f->octets == 0) || ((i < 32) && (f->octets & (1ul << i))))
	    data[i] = (uint8_t)((data[i] | f->set) & ~f->clear);
}
#endif


/*-- SPI ---------------------------------------------------------------*/

/* While RSTn is held low the chip does not answer: every SPI read
 * returns 0xff bytes, every write is lost (measured: DEV_ID reads
 * 0xffffffff while held, 0xdeca0130 after release).
 */
static bool e_reset_held_locked(struct emu_core *c) {
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (c->reset_hold_ignored)
	return false;
#endif
    return c->reset_held;
}

/* One transition and one instant for the write, the command it carries,
 * the start, and IRQS; what they queue is taken after it.
 */
void emu_core_spi_write(struct emu_core *c, emu_time_t now, uint8_t reg,
			size_t offset, uint8_t *data, size_t datalen) {
    if (e_reset_held_locked(c))
	return;

    /* The temperature and voltage read writes RF_CONF and TC_SARC,
     * which UM 3.1 has the host configure in IDLE only: not while a send
     * waits for DX_TIME or is on the air. Counted, not refused, so that
     * a test can say a host never did it.
     */
    if ((E_IS_STATE(c, TX_WAIT) || E_IS_STATE(c, TX)) &&
	((reg == DW1000_REG_RF_CONF) ||
	 ((reg == DW1000_REG_TX_CAL) &&
	  (offset < DW1000_OFF_TC_SARC + 2) &&
	  (offset + datalen > DW1000_OFF_TC_SARC))))
	c->rf_writes_in_send++;

    /* With both buffers held the swinging bits of a status write go to
     * the other set (e_status_write_both_held_locked()); the write is
     * patched in a copy, the caller's bytes untouched. */
    uint8_t status[DW1000_LEN_SYS_STATUS];
    if ((reg == DW1000_REG_SYS_STATUS) && (datalen <= sizeof(status))) {
	memcpy(status, data, datalen);
	e_status_write_both_held_locked(c, offset, status, datalen);
	data = status;
    }

#if defined(DW1000_EMULATION_TEST_HOOKS)
    e_rx_reset_exposed_locked(c, reg, offset, data, datalen);
#endif

    E_REG_HOST_WRITE_IDX(c, reg, offset, data, datalen);

    /* Errata 1.4 3.2 (RX-1): "TX data at offsets greater than index
     * 127", one of its conditions (e_rx1_send_locked()). */
    if ((reg == DW1000_REG_TX_BUFFER) && (offset + datalen > 128))
	c->tx_past_127 = true;

    e_soft_reset_locked(c, now, reg, offset, data, datalen);

    /* LDELOAD, OTP_CTRL bit 15 (UM 7.2.46.3, p. 193): "Set LDELOAD to 1
     * to initiate the loading, it will automatically clear when the load
     * is done". The model loads at once. Table 4 of UM 2.5.5.10 has the
     * host set PMSC_CTRL0 to 0x0301 first; the manual does not say what a
     * load without it does, and the model does not check it.
     */
    if ((reg == DW1000_REG_OTP_IF) &&
	(offset <= DW1000_OFF_OTP_CTRL + 1) &&
	(offset + datalen > DW1000_OFF_OTP_CTRL + 1)) {
	uint16_t otp_ctrl = E_REG_IC_READ16_KEY(c, OTP_IF, OTP_CTRL);
	if (otp_ctrl & DW1000_FLG_OTP_CTRL_LDELOAD) {
	    otp_ctrl &= (uint16_t)~DW1000_FLG_OTP_CTRL_LDELOAD;
	    E_REG_IC_WRITE16_KEY(c, otp_ctrl, OTP_IF, OTP_CTRL);
	    c->lde_loaded = true;
	    EMU_DEBUG("lde: microcode loaded");
	}
    }

    /* CALSTART starts a pulse generator measurement and the chip clears
     * it when that is done; the model measures nothing, so the
     * measurement is done as soon as it is started.
     */
    if ((reg == DW1000_REG_TX_CAL) &&
	(offset <= DW1000_OFF_TC_PG_CTRL) &&
	(offset + datalen > DW1000_OFF_TC_PG_CTRL)) {
	uint8_t ctrl;
	e_reg_read(c, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL,
		   &ctrl, 1, true);
	if (ctrl & DW1000_FLG_TC_PG_CTRL_CALSTART) {
	    ctrl &= (uint8_t)~DW1000_FLG_TC_PG_CTRL_CALSTART;
	    e_reg_write(c, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL,
			&ctrl, 1, true);
	}
    }

    /* SAR_CTRL set starts a temperature and voltage reading (UM
     * 7.2.43.1); the model reads nothing, and TC_SARL takes two
     * constants at once, the model's choice: one step above the OTP
     * references the model holds (0), so a reading in range, about
     * 24 C and 3.3 V; neither 0x00 nor 0xFF, which the driver takes
     * for a failed read.
     */
    if ((reg == DW1000_REG_TX_CAL) && (offset == DW1000_OFF_TC_SARC) &&
	(datalen >= 1)) {
	uint8_t sarc;
	e_reg_read(c, DW1000_REG_TX_CAL, DW1000_OFF_TC_SARC, &sarc, 1, true);
	if (sarc & DW1000_FLG_TC_SARC_SAR_CTRL) {
	    uint8_t sarl[2] = { 0x01, 0x01 };
	    e_reg_write(c, DW1000_REG_TX_CAL, DW1000_OFF_TC_SARL,
			sarl, sizeof(sarl), true);
	}
    }

    if (reg == DW1000_REG_SYS_CFG) {
	/* UM 4.3.1: double buffering is DIS_DRXB cleared. Tracked here
	 * rather than read per access, since which set an access uses is
	 * decided before the access happens.
	 */
	uint32_t sys_cfg = E_REG_IC_READ32_KEY(c, SYS_CFG);
	bool     want    = !DW1000_GET_FLG(sys_cfg, SYS_CFG_DIS_DRXB);
	if (want != c->dblbuff) {
	    c->dblbuff = want;
	    EMU_DEBUG("dblbuff: %s", want ? "enabled" : "disabled");
	    e_dblbuff_publish_locked(c);
	}
    }

    if (reg == DW1000_REG_SYS_CTRL) {
	uint32_t sys_ctrl = E_REG_IC_READ32_KEY(c, SYS_CTRL);
	bool     send     = false;
	bool     recv     = false;

	/* HRBPT is a command bit, self-clearing, and independent of the
	 * rest of SYS_CTRL: the driver writes it on its own in the last
	 * byte of the register.
	 */
	if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_HRBPT)) {
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_HRBPT);
	    E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);
	    e_dblbuff_toggle_host_locked(c);
	}

	if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TRXOFF)) {
	    EMU_DEBUG("trxoff");
	    /* Whatever was programmed is off the books: a delayed send or
	     * receive still counting down, and the receive timeout that
	     * would have ended the reception being cancelled here.
	     */
	    e_deadline_disarm_all_locked(c);
	    // Return to IDLE state
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_CANSFCS);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TRXOFF);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_WAIT4RESP);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_RXENAB);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_RXDLYE);

	    E_SET_STATE(c, IDLE, now);
	} else if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TXSTRT)) {
	    send = true;
	} else if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_RXENAB)) {
	    recv = true;
	}
	E_REG_IC_WRITE32_KEY(c, sys_ctrl, SYS_CTRL);

	if (send) e_tx_start_locked(c, now);
	if (recv) e_rx_enable_locked(c, now);
    }

    /* IRQS is derived from SYS_STATUS and SYS_MASK, so recomputing it is
     * a read-modify-write of a register, in the write's own transition:
     * a frame input between the two reads would leave IRQS describing
     * neither status. Before anything the write queued leaves the core.
     */
    e_irq_update_locked(c, now);
}

/* The accumulator as a host reads it.
 *
 * UM 7.2.38: "the first octet output is a dummy octet that should be
 * discarded. This is true no matter what sub-index the read begins at."
 * So a read of @p len octets at @p offset is that octet, then the
 * accumulator from @p offset on, and a whole read is one octet longer
 * than the memory. The model gives the dummy octet the value 0.
 *
 * And what the bench measured (DW1000.md, "The accumulator reads as
 * zeros while the receiver is on"): zeros while the receiver is on, the
 * last frame's CIR when it is off, an enable that received nothing and
 * the TRXOFF after it leaving that CIR in place. "On" is the model's RX
 * state; a delayed receive still waiting for DX_TIME is not one.
 */
static void e_acc_read(struct emu_core *c, size_t offset,
		       uint8_t *data, size_t len) {
    if (len == 0)
	return;
    if ((offset >= DW1000_LEN_ACC_MEM) ||
	(len - 1 > DW1000_LEN_ACC_MEM - offset))
	EMU_FATAL("accumulator read past its end"
		  " (offset=%zu, length=%zu with the dummy octet)",
		  offset, len);

    data[0] = 0;
    if (E_IS_STATE(c, RX))
	memset(data + 1, 0, len - 1);
    else
	memcpy(data + 1, &c->reg_ACC_MEM[offset], len - 1);
}

/* One instant for the whole read: SYS_TIME and the derived bits. */
void emu_core_spi_read(struct emu_core *c, emu_time_t now, uint8_t reg,
		       size_t offset, uint8_t *data, size_t datalen) {
    if (e_reset_held_locked(c)) {
	memset(data, 0xff, datalen);
	return;
    }

    /* SYS_TIME free-runs on the chip, so it is not storage the host wrote
     * and the model happens to keep: it is whatever the clock says at the
     * instant of the read. Sample it here rather than on a tick, which
     * the model has no way to generate. UM 7.2.8: it counts in units of
     * 512, its nine low-order bits always zero.
     */
    if (reg == DW1000_REG_SYS_TIME)
	E_REG_IC_WRITE40_KEY(c, now & E_CLOCK_MASK & ~0x1FFull, SYS_TIME);

    /* Same reasoning for HPDWARN and TXPUTE: they are conditions the
     * chip evaluates, not events it remembers, so they are worked out at
     * the moment the host looks.
     */
    if (reg == DW1000_REG_SYS_STATUS)
	e_status_derived_locked(c, now);

    /* SYS_STATE is the model's own state, spelled the way the chip was
     * seen to spell it. User Manual 2.12 documents none of it (register
     * file 0x19 is reserved there): the values are the chip's, read on the bench:
     * 0x00040001 while a frame goes out, 0x4x050500 with the receiver
     * enabled (traffic or none), 0x00020000 while a delayed send waits
     * for DX_TIME, 0x00010000 idle, and PMSC 3 for the first
     * microseconds after an enable; so PMSC_STATE in bits 16..20 is 4
     * in TX, 5 in RX, 2 in TX_WAIT, 1 idle, TX_STATE in bits 0..3 is 1
     * in TX, RX_STATE in bits 8..12 is 5 in RX. RX_WAIT 3 and INIT 0
     * are this model's own, by analogy.
     */
    if (reg == DW1000_REG_SYS_STATE) {
	uint32_t pmsc = 0, txs = 0, rxs = 0;
	if      (E_IS_STATE(c, IDLE))    pmsc = 1;
	else if (E_IS_STATE(c, TX_WAIT)) pmsc = 2;
	else if (E_IS_STATE(c, RX_WAIT)) pmsc = 3;
	else if (E_IS_STATE(c, TX))    { pmsc = 4; txs = 1; }
	else if (E_IS_STATE(c, RX))    { pmsc = 5; rxs = 5; }
	E_REG_IC_WRITE40_KEY(c, (uint64_t)((pmsc << 16) | (rxs << 8) | txs),
			     SYS_STATE);
    }

    if (reg == DW1000_REG_ACC_MEM)
	e_acc_read(c, offset, data, datalen);
    else
	E_REG_HOST_READ_IDX(c, reg, offset, data, datalen );

    /* Errata 1.4 3.2 (RX-1) corrupts the frame of the second buffer only
     * "before reading the received frame": a host read of RX_BUFFER
     * there is that reading. */
    if ((reg == DW1000_REG_RX_BUFFER) && (E_SWINGSET_HOST(c) == 1))
	c->rx1_unread = false;

    /* And the swinging bits of SYS_STATUS are the chip's flags of its
     * last reception, not the set's storage, whenever the two buffer
     * pointers are on one buffer: patched into the answer on its way
     * out, the storage untouched.
     */
    if (reg == DW1000_REG_SYS_STATUS)
	e_status_live_view_locked(c, offset, data, datalen);

#if defined(DW1000_EMULATION_TEST_HOOKS)
    e_spi_fault_locked(c, reg, data, datalen);
#endif
}


/*-- Inputs from the medium --------------------------------------------*/

bool emu_core_rx_len_ok(size_t len) {
    return (len >= 2) && (len <= DW1000_LEN_RX_BUFFER);
}

void emu_core_rx(struct emu_core *c, emu_time_t now,
		 const struct emu_rx *rx) {
    bool taken = false;

    if (e_rx_arrival_locked(c, now, rx, &taken)) {
	e_irq_update_locked(c, now);
	if (taken)
	    e_dblbuff_advance_ic_locked(c);
    }
}

void emu_core_tx_done(struct emu_core *c, emu_time_t now,
		      uint64_t stamp, uint32_t seq) {
    if (e_tx_done_locked(c, now, stamp, seq))
	e_irq_update_locked(c, now);
}

/* The medium is unreachable. Nothing is on the air any more, and nothing
 * is going to complete: the model says so in its own state rather than
 * sitting in TX or RX waiting for a report that cannot arrive, and the
 * deadlines go with it. A receiver then never hears anything again,
 * which is the truthful model of a radio with nothing on the other end,
 * and a transmitter does not refuse every later command on the
 * "transmit in progress" check. Nothing here depends on @p now.
 */
bool emu_core_rx_state(const struct emu_core *c, emu_time_t now,
		       uint64_t *on_ago, uint64_t *off_ago) {
    *on_ago  = (c->rx_on_at  == 0) ? UINT64_MAX : now - c->rx_on_at;
    *off_ago = (c->rx_off_at == 0) ? UINT64_MAX : now - c->rx_off_at;
    return E_RX_UP(c->state);
}

void emu_core_medium_lost(struct emu_core *c, emu_time_t now) {
    (void)now;
    e_deadline_disarm_all_locked(c);
    E_SET_STATE(c, IDLE, now);
}

/*-- Knobs -------------------------------------------------------------*/

/* Refuse an accumulator content of the wrong length. */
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
 * zero plan.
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
    to->airtime   = plan->airtime;
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (plan->accumulator != NULL)
	memcpy(to->acc, plan->accumulator, sizeof(to->acc));
#endif
}

void emu_core_rx_plan_default(struct emu_core *c,
			      const struct dw1000_emulation_rx_plan *plan) {
    e_rx_plan_check(plan);
    e_rx_plan_copy_locked(&c->rx_default, plan);
}

void emu_core_rx_plan_next(struct emu_core *c,
			   const struct dw1000_emulation_rx_plan *plan) {
    e_rx_plan_check(plan);

    if (c->rx_queue_len >= E_RX_QUEUE_MAX)
	EMU_FATAL("receive plan queue full (%d plans)", E_RX_QUEUE_MAX);
    unsigned tail = (c->rx_queue_head + c->rx_queue_len)
                    % E_RX_QUEUE_MAX;
    e_rx_plan_copy_locked(&c->rx_queue[tail], plan);
    c->rx_queue_len++;
}

void emu_core_drop_next_start(struct emu_core *c) {
    c->drop_next_start = true;
}

void emu_core_drop_next_rx_enable(struct emu_core *c) {
    c->drop_next_rx_enable = true;
}

unsigned emu_core_rf_writes_in_send(const struct emu_core *c) {
    return c->rf_writes_in_send;
}


/*-- Outputs -----------------------------------------------------------*/

/* A transition only adds to struct emu_out; these take it out again. */

unsigned emu_core_irq_edges(const struct emu_core *c) {
    return c->out.irq_edges;
}

bool emu_core_take_irq_edge(struct emu_core *c) {
    if (c->out.irq_edges == 0)
	return false;
    c->out.irq_edges--;
    return true;
}

bool emu_core_take_tx(struct emu_core *c, struct emu_tx *tx) {
    if (!c->out.tx_ready)
	return false;
    *tx = c->out.tx;
    c->out.tx_ready = false;
    return true;
}

unsigned emu_core_take_rx_on(struct emu_core *c) {
    unsigned n = c->out.rx_on;

    c->out.rx_on = 0;
    return n;
}
