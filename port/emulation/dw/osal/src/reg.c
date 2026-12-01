/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's storage: each register's access table, how the
 * registers are attached to the model, and the checked access both
 * sides go through, e_reg_write() and e_reg_read().
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/types.h>

#include "model.h"


E_DEFINE_PASSTHROUGH(SYS_STATUS, 0xff, 0x1b, 0xff, 0xff, 0xff);


/* SYS_STATUS is write-one-to-clear, except where it is not. UM 7.2.17
 * calls five of its bits READ ONLY, each maintained by the chip and each
 * cleared by the chip on its own terms:
 *
 *   IRQS    (0)  "cannot be cleared or overwritten"; it is the OR of the
 *                masked status bits and nothing else.
 *   HPDWARN (27) "will clear when the delayed TX/RX is cancelled or when
 *                the delay remaining is no longer greater than half a
 *                period of the system clock".
 *   HSRBP   (30) reports which set the host is on; moved by the HRBPT
 *   ICRBP   (31) command and by the receiver, not by writing the bit.
 *   TXPUTE  (34) "will clear as soon as the DW1000 begins to send
 *                preamble, (or if the DW1000 is returned to idle)".
 *
 * Byte 0 bit 0, byte 3 bits 3, 6 and 7, byte 4 bit 2.
 */
E_DEFINE_READONLY(SYS_STATUS, 0x01, 0x00, 0x00, 0xc8, 0x04);



E_DEFINE_ACCESS(DEV_ID,     E_ACCESS(   4,  RO  ));
E_DEFINE_ACCESS(EUI,        E_ACCESS(   8,  RW  ));
E_DEFINE_ACCESS(PANADR,     E_ACCESS(   4,  RW  ));
E_DEFINE_ACCESS(SYS_CFG,    E_ACCESS(   4,  RW  ));
E_DEFINE_ACCESS(SYS_TIME,   E_ACCESS(   5,  RW  ));
E_DEFINE_ACCESS(TX_FCTRL,   E_ACCESS(   5,  RW  ));
E_DEFINE_ACCESS(TX_BUFFER,  E_ACCESS(1024,  WO  ));
E_DEFINE_ACCESS(DX_TIME,    E_ACCESS(   5,  RW  ));
E_DEFINE_ACCESS(RX_FWTO,    E_ACCESS(   2,  RW  ));
E_DEFINE_ACCESS(SYS_CTRL,   E_ACCESS(   4, SRW  ));
E_DEFINE_ACCESS(SYS_MASK,   E_ACCESS(   4,  RW  ));
E_DEFINE_ACCESS(SYS_STATUS, E_ACCESS(   5, RWCLR));
E_DEFINE_ACCESS(RX_FINFO,   E_ACCESS(   4,  ROD ));
E_DEFINE_ACCESS(RX_BUFFER,  E_ACCESS(1024,  ROD ));
E_DEFINE_ACCESS(RX_FQUAL,   E_ACCESS(   8,  ROD ));
E_DEFINE_ACCESS(RX_TTCKI,   E_ACCESS(   4,  ROD ));
E_DEFINE_ACCESS(RX_TTCKO,   E_ACCESS(   5,  ROD ));
E_DEFINE_ACCESS(RX_TIME,    E_ACCESS(  14,  ROD ));
E_DEFINE_ACCESS(TX_TIME,    E_ACCESS(  10,  RO  ));
E_DEFINE_ACCESS(TX_ANTD,    E_ACCESS(   2,  RW  ));
E_DEFINE_ACCESS(SYS_STATE,  E_ACCESS(   5,  RO  ));
E_DEFINE_ACCESS(ACK_RESP_T, E_ACCESS(   4,  RW  ));
E_DEFINE_ACCESS(RX_SNIFF,   E_ACCESS(   4,  RW  ));
E_DEFINE_ACCESS(TX_POWER,   E_ACCESS(   4,  RW  ));
E_DEFINE_ACCESS(CHAN_CTRL,  E_ACCESS(   4,  RW  ));
E_DEFINE_ACCESS(USR_SFD,    E_ACCESS(  41,  RW  ));
E_DEFINE_ACCESS(AGC_CTRL,   E_ACCESS(   2, NONE ),  // 0x00 -
		            E_ACCESS(   2,  RW  ),  // 0x02 AGC_CTRL1
		            E_ACCESS(   2,  RW  ),  // 0x04 AGC_TUNE1
		            E_ACCESS(   6, NONE ),  // 0x06 -
                            E_ACCESS(   4,  RW  ),  // 0x0C AGC_TUNE2
		            E_ACCESS(   2, NONE ),  // 0x10 -
		            E_ACCESS(   2,  RW  ),  // 0x12 AGC_TUNE3
		            E_ACCESS(  10, NONE ),  // 0x14 -
		            E_ACCESS(   3,  RO  )); // 0x1E AGC_STAT1
E_DEFINE_ACCESS(EXT_SYNC,   E_ACCESS(   4,  RW  ),  // 0x00 EC_CTRL
		            E_ACCESS(   4,  RO  ),  // 0x04 EC_RXTC
		            E_ACCESS(   4,  RO  )); // 0x08 EC_GOLP
E_DEFINE_ACCESS(ACC_MEM,    E_ACCESS(4064,  RO  ));
E_DEFINE_ACCESS(GPIO_CTRL,  E_ACCESS(   4,  RW  ),  // 0x00 GPIO_MODE
		            E_ACCESS(   4, NONE ),  // 0x04 - (Reserved)
		            E_ACCESS(   4,  RW  ),  // 0x08 GPIO_DIR
		            E_ACCESS(   4,  RW  ),  // 0x0C GPIO_DOUT
		            E_ACCESS(   4,  RW  ),  // 0x10 GPIO_IRQE
		            E_ACCESS(   4,  RW  ),  // 0x14 GPIO_ISEN
		            E_ACCESS(   4,  RW  ),  // 0x18 GPIO_IMODE
		            E_ACCESS(   4,  RW  ),  // 0x1C GPIO_IBES
		            E_ACCESS(   4,  RW  ),  // 0x20 GPIO_ICLR
		            E_ACCESS(   4,  RW  ),  // 0x24 GPIO_IDBE
		            E_ACCESS(   4,  RW  )); // 0x28 GPIO_RAW
E_DEFINE_ACCESS(DRX_CONF,   E_ACCESS(   2, NONE ),  // 0x00 -
		            E_ACCESS(   2,  RW  ),  // 0x02 DRX_TUNE0b
		            E_ACCESS(   2,  RW  ),  // 0x04 DRX_TUNE1a
		            E_ACCESS(   2,  RW  ),  // 0x06 DRX_TUNE1b
		            E_ACCESS(   4,  RW  ),  // 0x08 DRX_TUNE2
		            E_ACCESS(  20, NONE ),  // 0x0C - (Reserved)
		            E_ACCESS(   2,  RW  ),  // 0x20 DRX_SFDTOC
		            E_ACCESS(   2, NONE ),  // 0x22 Reserved
		            E_ACCESS(   2,  RW  ),  // 0x24 DRX_PRETOC
		            E_ACCESS(   2,  RW  ),  // 0x26 DRX_TUNE4H
		            E_ACCESS(   3,  RO  ),  // 0x28 DRX_CAR_INT
		            E_ACCESS(   1, NONE ),  // 0x2B - (Undocumented)
		            E_ACCESS(   2,  RO  )); // 0x2C RXPACC_NOSAT
E_DEFINE_ACCESS(RF_CONF,    E_ACCESS(   4,  RW  ),  // 0x00 RF_CONF
		            E_ACCESS(   7, NONE ),  // 0x04 RF_RES1
		            E_ACCESS(   1,  RW  ),  // 0x0B RF_RXCTRLH
		            E_ACCESS(   3,  RW  ),  // 0x0C RF_TXCTRL
		            E_ACCESS(   1, UNDEF),  // 0x0F - (Undocumented)
		            E_ACCESS(  28,  RW  ),  // 0x10 RF_RES2
		            E_ACCESS(   4,  RO  ),  // 0x2C RF_STATUS
		            E_ACCESS(   5,  RW  )); // 0x30 LDOTUNE
E_DEFINE_ACCESS(TX_CAL,     E_ACCESS(   2,  RW  ),  // 0x00 TC_SARC
		            E_ACCESS(   1, NONE ),  // 0x02 - (Undocumented)
		            E_ACCESS(   3,  RO  ),  // 0x03 TC_SARL
		            E_ACCESS(   2,  RO  ),  // 0x06 TC_SARW
		            E_ACCESS(   1,  RW  ),  // 0x08 TC_PG_CTRL
		            E_ACCESS(   2,  RO  ),  // 0x09 TC_PG_STATUS
		            E_ACCESS(   1,  RW  ),  // 0x0B TC_PGDELAY
		            E_ACCESS(   1,  RW  )); // 0x0C TC_PGTEST
E_DEFINE_ACCESS(FS_CTRL,    E_ACCESS(   7, NONE ),  // 0x00 FS_RES1
		            E_ACCESS(   4,  RW  ),  // 0x07 FS_PLLCFG
		            E_ACCESS(   1,  RW  ),  // 0x0B FS_PPLTUNE
		            E_ACCESS(   2, NONE ),  // 0x0C FS_RES2
		            E_ACCESS(   1,  RW  ),  // 0x0E FS_XTALT
			    E_ACCESS(   6, NONE )); // 0x0F FS_RES3
E_DEFINE_ACCESS(AON,        E_ACCESS(   2,  RW  ),  // 0x00 AON_WCFG
		            E_ACCESS(   1,  RW  ),  // 0x02 AON_CTRL
		            E_ACCESS(   1,  RW  ),  // 0x03 AON_RDAT
		            E_ACCESS(   1,  RW  ),  // 0x04 AON_ADDR
		            E_ACCESS(   1, NONE ),  // 0x05 - (Undocumented)
		            E_ACCESS(   4,  RW  ),  // 0x06 AON_CFG0
			    E_ACCESS(   2,  RW  )); // 0x0A AON_CFG1
E_DEFINE_ACCESS(OTP_IF,     E_ACCESS(   4,  RW  ),  // 0x00 OTP_WDAT
		            E_ACCESS(   2,  RW  ),  // 0x04 OTP_ADDR
		            E_ACCESS(   2,  RW  ),  // 0x06 OTP_CTRL
		            E_ACCESS(   2,  RW  ),  // 0x08 OTP_STAT
		            E_ACCESS(   4,  RO  ),  // 0x0A OTP_RDAT
		            E_ACCESS(   4,  RW  ),  // 0x0E OTP_SRDAT
		            E_ACCESS(   1,  RW  )); // 0x12 OTP_SF
E_DEFINE_ACCESS(LDE_IF,     E_ACCESS(   2,  RO  ),  // 0x0000 LDE_THRESH
		            E_ACCESS(2052, NONE ),  // 0x0002 - (Undocumented)
		            E_ACCESS(   1,  RW  ),  // 0x0806 LDE_CFG1
		            E_ACCESS(2041, NONE ),  // 0x0807 - (Undocumented)
		            E_ACCESS(   2,  RO  ),  // 0x1000 LDE_PPINDX
		            E_ACCESS(   2,  RO  ),  // 0x1002 LDE_PPAMPL
		            E_ACCESS(2048, NONE ),  // 0x1004 - (Undocumented)
		            E_ACCESS(   2,  RW  ),  // 0x1804 LDE_RXANTD
		            E_ACCESS(   2,  RW  ),  // 0x1806 LDE_CFG2
		            E_ACCESS(4092, NONE ),  // 0x1808 - (Undocumented)
		            E_ACCESS(   2,  RW  )); // 0x2804 LDE_REPC
E_DEFINE_ACCESS(DIG_DIAG,   E_ACCESS(   4, SRW  ),  // 0x00 EVC_CTRL
		            E_ACCESS(   2,  RO  ),  // 0x04 EVC_PHE
		            E_ACCESS(   2,  RO  ),  // 0x06 EVC_RSE
		            E_ACCESS(   2,  RO  ),  // 0x08 EVC_FCG
		            E_ACCESS(   2,  RO  ),  // 0x0A EVC_FCE
		            E_ACCESS(   2,  RO  ),  // 0x0C EVC_FFR
		            E_ACCESS(   2,  RO  ),  // 0x0E EVC_OVR
		            E_ACCESS(   2,  RO  ),  // 0x10 EVC_STO
		            E_ACCESS(   2,  RO  ),  // 0x12 EVC_PTO
		            E_ACCESS(   2,  RO  ),  // 0x14 EVC_FWTO
		            E_ACCESS(   2,  RO  ),  // 0x16 EVC_TXFS
		            E_ACCESS(   2,  RO  ),  // 0x18 EVC_HPW
		            E_ACCESS(   2,  RO  ),  // 0x1A EVC_TPW
		            E_ACCESS(   8, NONE ),  // 0x1C EVC_RES1
		            E_ACCESS(   2,  RW  ),  // 0x24 DIAG_TMC
		            E_ACCESS(   3, NONE )); // 0x26 - (Undocumented)
E_DEFINE_ACCESS(PMSC,       E_ACCESS(   4,  RW  ),  // 0x00 PMSC_CTRL0
		            E_ACCESS(   4,  RW  ),  // 0x04 PMSC_CTRL1
		            E_ACCESS(   4, NONE ),  // 0x08 PMSC_RES1
		            E_ACCESS(   1,  RW  ),  // 0x0C PMSC_SNOZT
		            E_ACCESS(   3, NONE ),  // - (Undocumented)
		            E_ACCESS(  22, NONE ),  // 0x10 PMSC_RES2
		            E_ACCESS(   2,  RW  ),  // 0x26 PMSC_TXSEQ
		            E_ACCESS(   4,  RW  )); // 0X28 PMSC_LEDC


void
e_reg_sanitize(struct dw1000_emulation *e,
	       int idx, size_t length, size_t offset) {
    if (idx >= DW1000_COUNT_REGISTERS) {
	EMU_FATAL("writing beyond register address space");
    }
    struct e_register *reg = &e->reg[idx];
    if (reg->data[0] == NULL || reg->data[1] == NULL) {
	EMU_FATAL("register 0x%02x not allocated", idx);
    }
    if (offset + length > reg->size) {
	EMU_FATAL("register 0x%02x overflow"
		    " (off=%zu + size=%zu > reg-size=%u)",
		    idx, offset, length, reg->size);
    }
}

static int
e_reg_seek_segment(struct e_register *reg, int idx, size_t offset,
		   size_t *reg_start) {
    int seg_idx = 0;

    // Find first segment containing the offset
    for (seg_idx = 0 ; reg->access[seg_idx].length ; seg_idx++) {
	if (offset < *reg_start + reg->access[seg_idx].length)
	    break;
	*reg_start += reg->access[seg_idx].length;
    }

    // Sanity check (should already be catched by e_reg_sanitize())
    if (reg->access[seg_idx].length == 0)
	EMU_FATAL("offset outside register size"
		    " (register 0x%02x)", idx);

    return seg_idx;
}

void e_reg_write(struct dw1000_emulation *e, int idx, size_t offset,
		 uint8_t *data, size_t length, bool system) {
    e_reg_sanitize(e, idx, length, offset);

    struct e_register *reg        = E_REG(e, idx);
    int                side       = E_SWINGSET(e, system);
    uint8_t           *reg_data_c = reg->data[side];
    uint8_t           *reg_data_o = reg->data[(side + 1) % 2];
    size_t             reg_start  = 0;
    size_t             reg_end    = offset + length;
    int                seg_idx    =
	e_reg_seek_segment(reg, idx, offset, &reg_start);

    // Check and copy for various segments
    do {
	DW1000_ASSERT(reg->access[seg_idx].length > 0,
		      "register segment has a length");

	// Restrict offset/length to the current segment
	size_t s_offset = EMU_MAX(offset, reg_start);
	size_t s_length = EMU_MIN(reg_start + reg->access[seg_idx].length
				  - s_offset,
				  reg_end - s_offset);

	// Access validation
	if (!system && !reg->access[seg_idx].mode.write) {
	    EMU_FATAL("trying to write to read-only part"
			" (register=0x%02x, offset=%zu, length=%zu)",
			idx, s_offset, s_length);
	}

	// COPY or CLEAR
	if (!system && reg->access[seg_idx].mode.clear) {
	    for (size_t i = 0 ; i < s_length ; i++) {
		/* Write-one-to-clear, minus the bits the chip owns: a
		 * host write leaves those exactly as they were.
		 */
		uint8_t bits = data[i];
		if (reg->readonly)
		    bits &= ~reg->readonly[s_offset + i];
		reg_data_c[s_offset + i] &= ~bits;
	    }
	} else {
	    memcpy(&reg_data_c[s_offset], data, s_length);
	}
	// Passthrough as some register have only few bits part of a swing-set
	if (reg->passthrough) {
	    for (size_t i = s_offset ; i < s_offset + s_length ; i++) {
		reg_data_o[i] = (reg_data_o[i] & ~reg->passthrough[i]) |
		                (reg_data_c[i] &  reg->passthrough[i]) ;
	    }
	}

	// Move segment start
	reg_start += reg->access[seg_idx].length;

	// Move to next segment
	seg_idx += 1;

	// Reducing data source
	data   += s_length;
	length -= s_length;

	//
	/* The cast is what lets the author's check survive -Wextra: on a
	 * size_t, `>= 0` is always true and gcc says so. The point is
	 * that the running count did not wrap below zero.
	 */
	DW1000_ASSERT((ssize_t)length >= 0,
		      "remaining length did not wrap");
    } while(reg_start < reg_end);
}




void e_reg_read(struct dw1000_emulation *e, int idx,  size_t offset,
		uint8_t *data, size_t length,  bool system) {
    e_reg_sanitize(e, idx, length, offset);


    struct e_register *reg       = E_REG(e, idx);
    uint8_t           *reg_data  = reg->data[E_SWINGSET(e, system)];
    size_t             reg_start = 0;
    size_t             reg_end   = offset + length;
    int                seg_idx   =
	e_reg_seek_segment(reg, idx, offset, &reg_start);

    // Check and copy for various segments
    do {
	DW1000_ASSERT(reg->access[seg_idx].length > 0,
		      "register segment has a length");

	// Restrict offset/length to the current segment
	size_t s_offset = EMU_MAX(offset, reg_start);
	size_t s_length = EMU_MIN(reg_start + reg->access[seg_idx].length
				  - s_offset,
				  reg_end - s_offset);

	if (system || reg->access[seg_idx].mode.read) {
	    memcpy(data, &reg_data[s_offset], s_length);
	} else {
	    EMU_FATAL("trying to read to write-only part"
			" (register=0x%02x, offset=%zu, length=%zu)",
			idx, s_offset, s_length);
	}

	// Move segment start
	reg_start += reg->access[seg_idx].length;

	// Move to next segment
	seg_idx += 1;

	// Reducing data source
	data   += s_length;
	length -= s_length;

	//
	/* The cast is what lets the author's check survive -Wextra: on a
	 * size_t, `>= 0` is always true and gcc says so. The point is
	 * that the running count did not wrap below zero.
	 */
	DW1000_ASSERT((ssize_t)length >= 0,
		      "remaining length did not wrap");
    } while(reg_start < reg_end);
}



void
e_reg_attach(struct dw1000_emulation *e) {
    E_REG_ATTACH(e, SYS_TIME,    SINGLE); // refreshed on every read
    E_REG_ATTACH(e, DX_TIME,     SINGLE); // delayed send and receive
    E_REG_ATTACH(e, RX_FWTO,     SINGLE); // frame wait timeout
    E_REG_ATTACH(e, DEV_ID,      SINGLE);
    E_REG_ATTACH(e, SYS_CFG,     SINGLE); // DIS_DRXB, RXWTOE, RXAUTR
    E_REG_ATTACH(e, TX_FCTRL,    SINGLE); // todo
    E_REG_ATTACH(e, TX_BUFFER,   SINGLE);
    E_REG_ATTACH(e, SYS_CTRL,    SINGLE);
    E_REG_ATTACH(e, SYS_MASK,    SINGLE);
    E_REG_ATTACH(e, SYS_STATUS,  DOUBLE);
    E_REG_ATTACH(e, RX_FINFO,    DOUBLE);
    E_REG_ATTACH(e, RX_BUFFER,   DOUBLE);
    E_REG_ATTACH(e, RX_FQUAL,    DOUBLE);
    E_REG_ATTACH(e, RX_TTCKI,    DOUBLE);
    E_REG_ATTACH(e, RX_TTCKO,    DOUBLE);
    E_REG_ATTACH(e, RX_TIME,     DOUBLE);
    E_REG_ATTACH(e, TX_TIME,     SINGLE);
    E_REG_ATTACH(e, TX_ANTD,     SINGLE); // todo
    E_REG_ATTACH(e, TX_POWER,    SINGLE); // todo
    E_REG_ATTACH(e, CHAN_CTRL,   SINGLE); // ignored
    E_REG_ATTACH(e, USR_SFD,     SINGLE); // ignored
    E_REG_ATTACH(e, AGC_CTRL,    SINGLE); // ignored
    E_REG_ATTACH(e, EXT_SYNC,    SINGLE); // ignored
    E_REG_ATTACH(e, GPIO_CTRL,   SINGLE);
    E_REG_ATTACH(e, DRX_CONF,    SINGLE); // RXPACC_NOSAT, DRX_CAR_INT, DRX_PRETOC, DRX_TUNE2
    E_REG_ATTACH(e, RF_CONF,     SINGLE); // ignored
    E_REG_ATTACH(e, TX_CAL,      SINGLE); // #define DW1000_OFF_TC_SARC : SAR_LTEMP / SAR_LVBAT
    E_REG_ATTACH(e, FS_CTRL,     SINGLE); // ignored
    E_REG_ATTACH(e, AON,         SINGLE); // ignored
    E_REG_ATTACH(e, OTP_IF,      SINGLE); // ignored
    E_REG_ATTACH(e, LDE_IF,      SINGLE);
    E_REG_ATTACH(e, PMSC,        SINGLE); // PMSC_CTRL1 LDERUNE only

    E_REG_ATTACH(e, EUI,         SINGLE);
    E_REG_ATTACH(e, PANADR,      SINGLE);
    E_REG_ATTACH(e, SYS_STATE,   SINGLE);
    E_REG_ATTACH(e, RX_SNIFF,    SINGLE);
    E_REG_ATTACH(e, ACK_RESP_T,  SINGLE);
    E_REG_ATTACH(e, ACC_MEM,     SINGLE); // read through e_acc_read()
    E_REG_ATTACH(e, DIG_DIAG,    SINGLE);


    e->reg[DW1000_REG_SYS_STATUS].passthrough = reg_p_SYS_STATUS;
    e->reg[DW1000_REG_SYS_STATUS].readonly    = reg_ro_SYS_STATUS;
}
