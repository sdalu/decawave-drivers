/*
 * Copyright (c) 2018-2024,2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */


/*
 * References to the decawave documentation is provided through
 * the code using:
 *  DS  = Datasheet
 *  UM  = User Manual (2.08)
 *  APS = Application Note
 *  MN  = MyNewt Decawave driver
 * 
 * Some references are also made to the official decawave driver:
 *  deca_device.c
 */



/*
 * TODO: Range bias
 *
 * For example see:
 *   https://github.com/bitcraze/libdw1000/blob/master/src/libdw1000.c
 */

// APS011: Sources of error in DW1000 based TWR schemes

// UM §8.3.1:
// For enhanced ranging accuracy the ranging software can adjust the
// antenna delay to compensate for changes in temperature. Typically
// the reported range will vary by 2.15 mm / 0°C and by 5.35 cm / Vbatt.

// UM §2.3.2 : For delayed TX/RX the receiver stays in IDLE mode
//             until transmission/reception time has been reached


/**
 * @file    dw1000.c
 * @brief   DW1000 low level driver source.
 *
 * @addtogroup DW1000
 * @{
 */


/*
 * UM §9.3  : Data rate, preamble length, PRF
 * UM §4.1.1: Preamble detection
 *
 * PLEN (Preamble length) / PAC (Preamble Acquisition Chunk)
 *   tx_plen: 64 | 128 | 256 | 512 | 1024 | 1536 | 2048 | 4096
 *   rx_pac : 8  | 8   | 16  | 16  | 32   | 64   | 64   | 64
 *
 * Bitrate / preamble length
 *  6800 kbps :   64 or  128 or  256
 *   850 kbps :  256 or  512 or 1024
 *   110 kbps : 2048 or 4096
 *
 * "UWB microsecond" unit is = 512/499Mhz = 1.026... µs 
 */




#include <math.h>
#include <string.h>
#include <inttypes.h>
#include "dw1000/osal.h"
#include "dw1000/dw1000.h"

#if DW1000_WITH_PROFILING_SPI
#include <limits.h>
#include <stdarg.h>
#include <stdio.h>
#endif


/*===========================================================================*/
/* Local definitions                                                         */
/*===========================================================================*/

/*
 * Maximum header size for SPI transaction
 */
#define DW1000_SPI_HEADER_MAX_LENGTH 3

/*
 * Identification for DW1000 device
 */
#define DW1000_ID_DEVICE   0xDECA0130

/*
 * Clock configuration
 */
#define DW1000_CLOCK_SEQUENCING            0
#define DW1000_CLOCK_SYS_XTI               1
#define DW1000_CLOCK_SYS_PLL               2
#define DW1000_CLOCK_TX_CONTINOUSFRAME     3
#define DW1000_CLOCK_LDE_LOAD              4
#define DW1000_CLOCK_ACC_READ              5
#define DW1000_CLOCK_ACC_DONE              6



/*===========================================================================*/
/* Local variables and types                                                 */
/*===========================================================================*/

// Information tables
//----------------------------------------------------------------------

// Channel mapping to table index
static const int8_t channel_table_mapping[] = {
    -1, 0, 1, 2, 3, 4, -1, 5
};

#if 0
// Parameters according to channel
// UM §10.5: DW1000 has a maximum receive bandwith of 900 MHz
//           Channel 4 has a bandwith of 1331 MHz
//           Channel 7 has a bandwith of 1081 MHz
//           Other channels have a bandwith of 499 MHz
struct channel_table {
    uint16_t frequency;       // In 0.1MHz step
    uint16_t bandwidth;       // In 0.1MHz step
    uint8_t  pcode_16mhz[2];  // Recommended preambles for 16 MHz PRF
    uint8_t  pcode_64mhz[4];  // Recommended preambles for 64 MHz PRF
};
static const struct channel_table channel_table[] = {
    { 34944,  4992, {1,2}, { 9,10,11,12} }, // 1
    { 39936,  4992, {3,4}, { 9,10,11,12} }, // 2
    { 44928,  4992, {5,6}, { 9,10,11,12} }, // 3
    { 39936, 13312, {7,8}, {17,18,19,20} }, // 4
    { 64896,  4992, {3,4}, { 9,10,11,12} }, // 5
    { 64896, 10816, {7,8}, {17,18,19,20} }, // 7
};

// Allowed preamble code for "dynamic preamble select" for 64 MHz PRF
// UM §10.5: UWB channels and preamble codes
static const uint8_t pcode_64mhz_dps[] = {
    13, 14, 15, 16, 21, 22, 23, 24
};
#endif


// Preamble symbol duration, in device clock ticks
//----------------------------------------------------------------------

// UM table 60: the preamble symbol lasts 993.59ns at 16MHz PRF and
// 1017.63ns at 64MHz. Held in picoseconds so the conversion to ticks of
// DW1000_TIME_CLOCK_HZ stays integer; it truncates, which is the safe
// direction for a lead time the caller adds a margin to anyway.
#define _DW1000_PSYM_TICKS(ps)						\
    ((uint32_t)(((uint64_t)(ps) * DW1000_TIME_CLOCK_HZ) / 1000000000000ull))
#define DW1000_TICKS_PER_PSYM_16MHZ _DW1000_PSYM_TICKS( 993590)
#define DW1000_TICKS_PER_PSYM_64MHZ _DW1000_PSYM_TICKS(1017630)


// Internal calibration tables
//----------------------------------------------------------------------

// UM §8.3.1: Calibration method
//  -> Power at -41.3dBm and 0dBi antenna
struct _channel_prf_calibration { // [channel][DW1000_PRF_{4,16,64}MHZ]
    uint8_t  power;       // Power at receiver input (dBm/MHz) 
    uint16_t separation;  // Antenna separation in centimeters
};
static const struct _channel_prf_calibration channel_prf_calibration[6][3] = {
    // Note: 4MHz PRF is unsupported by DW1000
    //  4MHz  ,   16MHz      ,   64MHz
    { { 0, 0 }, { 108, 1475 }, { 104,  930 } }, // 1
    { { 0, 0 }, { 108, 1290 }, { 104,  814 } }, // 2
    { { 0, 0 }, { 108, 1147 }, { 104,  724 } }, // 3
    { { 0, 0 }, { 104,  868 }, { 104,  868 } }, // 4
    { { 0, 0 }, { 108,  794 }, { 104,  501 } }, // 5
    { { 0, 0 }, { 104,  534 }, { 104,  534 } }, // 7
};

// Internal tunning tables
//----------------------------------------------------------------------

// UM §7.2.31.4: Transmit Power Control Reference Values
struct _tx_power {
    uint16_t prf_16mhz;
    uint16_t prf_64mhz;
};
static const struct _tx_power manual_tx_power[] = {
    { 0x7575, 0x6767 }, // Channel 1
    { 0x7575, 0x6767 }, // Channel 2
    { 0x6F6F, 0x8B8B }, // Channel 3
    { 0x5F5F, 0x9A9A }, // Channel 4
    { 0x4848, 0x8585 }, // Channel 5
    { 0x9292, 0xD1D1 }, // Channel 7
};

// Tunning according to channel
// UM §7.2.44.2: Frequency synthesiser - PLL configuration
// UM §7.2.44.3: Frequency synthesiser - PLL tuning
// UM §7.2.41.3: Value for RF_RXCTRLH
// UM §7.2.41.4: Value for RF_TXCTRL
// UM §7.2.43.6: Pulse Generator Delay
struct _channel_tunning {
    uint32_t fs_pll_cfg;      // Frequency synthesiser - PLL configuration
    uint8_t  fs_pll_tune;     // Frequency synthesiser – PLL Tuning
    uint32_t rf_txctrl;       // RF configuration for TX
    uint8_t  rf_rxctrlh;      // RF configuration for RX
    uint8_t  tc_pgdelay;      // Pulse Generator Delay
};
/* Channel 5 carries the values of the CURRENT manual, which are not the
 * ones every other DW1000 driver ships. Both were changed after UM 2.12
 * and both changes are deliberate here:
 *
 *   RF_TXCTRL  0x001E3FE0 -> 0x001E3FE3   UM 2.16, table 38
 *   TC_PGDELAY       0xC0 -> 0xB5         UM 2.18, table 40
 *
 * The first is a real defect in the old value, not a preference.
 * Decawave's own issue tracker carries it (uwb-dw1000 issue 2): the old
 * setting produces about 2 dB of spurs in the channel 5 transmit
 * spectrum, which "can cause regulatory issues when using channel 5,
 * meaning a lower TX power has to be used to meet regulation". That
 * issue is still open and its pull request unmerged, so uwb-dw1000
 * carrying 0x001E3FE0 is neglect rather than a considered choice, and
 * matching it would be matching a bug. Note 2.18 still draws the old
 * ...E0 in the bit diagram below table 38, and typesets the table cell
 * as "0x00 1E3FE3" with a stray space; the table is the normative one.
 *
 * The second comes with 2.18's change log entry, "TC_PGDELAY setting for
 * channel 5 updated to 0xB5, maximising power in CH B/W". TC_PGDELAY
 * sets the pulse width and so the occupied bandwidth.
 *
 * Measured on the bench, channel 5, matched runs:
 *
 *   received signal power   -80.98 dBm -> -81.59 dBm   (-0.61 dB)
 *   SDS-TWR distance         73.2 cm   ->  68.6 cm     (-4.5 cm)
 *
 * The distance is a BIAS shift, not an accuracy gain: there is no ground
 * truth in that measurement. Changing the pulse width changes the
 * effective antenna delay, so cfg->tx_antenna_delay and
 * cfg->rx_antenna_delay calibrated against 0xC0 no longer hold, and a
 * node keeping its old calibration reads about 4 cm short on channel 5.
 * Re-calibrate after taking this driver, and do not compare distances
 * measured across the change.
 */
static const struct _channel_tunning channel_tunning[] = {
    { 0x09000407, 0x1E, 0x00005C40, 0xD8, 0xC9 }, // Channel 1
    { 0x08400508, 0x26, 0x00045CA0, 0xD8, 0xC2 }, // Channel 2
    { 0x08401009, 0x56, 0x00086CC0, 0xD8, 0xC5 }, // Channel 3
    { 0x08400508, 0x26, 0x00045C80, 0xBC, 0x95 }, // Channel 4
    { 0x0800041D, 0xBE, 0x001E3FE3, 0xD8, 0xB5 }, // Channel 5 (UM 2.16/2.18)
    { 0x0800041D, 0xBE, 0x001E7DE0, 0xBC, 0x93 }, // Channel 7
};

// Tunning according to PRF
// UM §7.2.47.6: LDE_CFG2
// UM §7.2.36.3: AGC_TUNE1
// UM §7.2.40.3: DRX_TUNE1a
// UM §7.2.40.5: DRX_TUNE2
struct _prf_tunning {
    uint16_t lde_cfg2;     // LDE config
    uint16_t agc_tune1;    // AGC tunning
    uint16_t drx_tune1a;   // DRX tunning
    uint32_t drx_tune2[4]; // DRX tunning depending of PAC
};
static const struct _prf_tunning prf_tunning[] = {
    //  4MHz (unsupported by DW1000) [DW1000_PRF_4MHZ ]
    {      0,      0,      0, {          0,         0,         0,         0 } },
    // 16MHz                         [DW1000_PRF_16MHZ]
    { 0x1607, 0x8870, 0x0087, { 0x311A002D,0x331A0052,0x351A009A,0x371A011D } },
    // 64MHz                         [DW1000_PRF_64MHZ]
    { 0x0607, 0x889B, 0x008D, { 0x313B006B,0x333B00BE,0x353B015E,0x373B0296 } }
};

// Tunning according to bitrate
// UM §7.2.40.2: DRX_TUNE0b
// UM §7.2.34  : User defined SFD sequence
struct _bitrate_tunning {
    uint16_t drx_tune0b;
    struct {
	uint16_t drx_tune0b;
	uint8_t  usr_sfd_len;
    } proprietary_sfd;
};
static const struct _bitrate_tunning bitrate_tunning[] = {
    { 0x000A, { 0x0016, 64 } }, //  110Kb/s
    { 0x0001, { 0x0006, 16 } }, //  850Kb/s
    { 0x0001, { 0x0002,  8 } }  // 6800Kb/s
};

// UM §7.2.47.7: LDE REPC
static const uint16_t lde_repc_tunning[] = {
    0, // No preamble code 0
    0x5998, 0x5998, 0x51EA, 0x428E, 0x451E, 0x2E14,
    0x8000, 0x51EA, 0x28F4, 0x3332, 0x3AE0, 0x3D70,
    0x3AE0, 0x35C2, 0x2B84, 0x35C2, 0x3332, 0x35C2,
    0x35C2, 0x47AE, 0x3AE0, 0x3850, 0x30A2, 0x3850
};

/* The computed SFD timeout is the only user of the PAC table below, and
 * of the check that the enum values still index it the way it is laid
 * out. With DW1000_WITH_SFD_TIMEOUT_DEFAULT there is nothing to compute,
 * so leave it out rather than carry an unused table, and a
 * -Wunused-const-variable warning, into every image built that way.
 * The preamble table that follows it is needed either way, the transmit
 * airtime being computed from it unconditionally. */
#if !DW1000_WITH_SFD_TIMEOUT_DEFAULT

// PAC symbol size
#if (DW1000_PAC8  != 0) || (DW1000_PAC16 != 1) ||	\
    (DW1000_PAC32 != 2) || (DW1000_PAC64 != 3)
#error "unexpected DW1000_PACx value for pac_size table"
#endif
static const uint8_t pac_symbol_size[] = {
    8, 16, 32, 64
};

#endif // !DW1000_WITH_SFD_TIMEOUT_DEFAULT

// PLEN symbol size
#if                               (DW1000_PLEN_64     != 0x1)  ||	\
                                  (DW1000_PLEN_1024   != 0x2)  ||	\
                                  (DW1000_PLEN_4096   != 0x3)  ||	\
    (defined(DW1000_PLEN_128 ) && (DW1000_PLEN_128    != 0x5)) ||	\
    (defined(DW1000_PLEN_1536) && (DW1000_PLEN_1536   != 0x6)) ||	\
    (defined(DW1000_PLEN_256 ) && (DW1000_PLEN_256    != 0x9)) ||	\
    (defined(DW1000_PLEN_2048) && (DW1000_PLEN_2048   != 0xA)) ||	\
    (defined(DW1000_PLEN_512 ) && (DW1000_PLEN_512    != 0xD))
#error "unexpected DW1000_PLEN_xxx value for plen_size table"
#endif
static const uint16_t plen_symbol_size[] = {
       0, // 0x0
      64, // 0x1
    1024, // 0x2
    4096, // 0x3
#if DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH
       0, // 0x4
     128, // 0x5
    1536, // 0x6
       0, // 0x7
       0, // 0x8
     256, // 0x9
    2048, // 0xA
       0, // 0xB
       0, // 0xC
     512, // 0xD
#endif
};

/* UM 2.12 Table 32: DRX_TUNE1b by bit rate and preamble length, its
 * three rows and no others, the manual warning that another value "may
 * cause the DW1000 to malfunction". 0 where no row covers the pair
 * (850 kbps at 64 symbols, 110 kbps at 1024 or fewer, the two faster
 * rates above 1024), which dw1000_radio_is_valid() refuses: the driver
 * would otherwise have to choose a value the manual does not give.
 * @p radio's bit rate and preamble length are valid indices. */
static uint16_t
_dw1000_drx_tune1b(const struct dw1000_radio *radio)
{
    const uint16_t symbols = plen_symbol_size[radio->tx_plen];

    switch (radio->bitrate) {
    case DW1000_BITRATE_110KBPS:
	return symbols > 1024 ? 0x0064 : 0;
    case DW1000_BITRATE_850KBPS:
	return (symbols >= 128 && symbols <= 1024) ? 0x0020 : 0;
    case DW1000_BITRATE_6800KBPS:
	if (symbols == 64)
	    return 0x0010;
	return (symbols >= 128 && symbols <= 1024) ? 0x0020 : 0;
    default:
	return 0;
    }
}



/*===========================================================================*/
/* Local functions                                                           */
/*===========================================================================*/

/**
 * @internal
 * @brief Compute SPI header for DW1000 register access
 *
 * @note hdr *must* have a storage size of DW1000_SPI_HEADER_MAX_LENGTH
 *
 * @param[in]  reg      register [0..63]
 * @param[in]  offset   offset to access inside the register
 * @param[in]  write    is it in write mode?
 * @param[out] hdr      buffer where to write the header
 * @param[out] hlen     size of the constructed header
 */
static inline
void _dw1000_spi_header(uint8_t reg,  size_t offset, bool write,
			uint8_t *hdr, size_t *hlen) {
    DW1000_ASSERT(reg    <= 0x3F,    "invalid register number");
    DW1000_ASSERT(offset <= 0x7FFFu, "out of range offset");

    // Start by assuming register with offset 0
    //  and compute additionnal header bytes due to offset
    *hlen  = 1;
    hdr[0] = reg & 0x3F;

    if (offset != 0) {
	hdr[0] |= 0x40;
	
	hdr[1]   = offset & 0x7F;
	*hlen    = 2;
	offset >>= 7;
	
	if (offset != 0) {
	    hdr[1] |= 0x80;
	    hdr[2]  = offset & 0xFF;
	    *hlen   = 3;
	}
    }

    // Toggle write flag
    if (write) {
	hdr[0] |= 0x80;
    }
}


/**
 * @internal
 * @brief Clear bits for clearing register
 *
 * @param[in]  dw       driver context
 */
static inline
void _dw1000_reg_clear32(dw1000_t *dw,
			uint8_t reg, size_t offset, uint32_t value) {
    uint32_t val = _dw1000_reg_read32(dw, reg, offset);
    _dw1000_reg_write32(dw, reg, offset, val & ~value);
}


/**
 * @internal
 * @brief  Set clocks for appropriate mode
 *
 * @param[in]  dw       driver context
 * @param[in]  mode     mode for which to set the clocks
 *                       - DW1000_CLOCK_SEQUENCING
 *                       - DW1000_CLOCK_SYS_XTI
 *                       - DW1000_CLOCK_SYS_PLL
 *                       - DW1000_CLOCK_TX_CONTINOUSFRAME
 *                       - DW1000_CLOCK_LDE_LOAD
 */
static
void _dw1000_clocks(dw1000_t *dw, int mode) {
    /* PMSC CTRL0 is a 4-byte length field.
     * Byte 0 holds the sys/tx/rx clock selections, and byte 1 holds the
     * LDECLK bit that UM §2.5.5.10 (table 4) requires set while the LDE
     * microcode is copied from ROM to RAM. Both are read-modify-written,
     * so bits no mode touches keep their value, except the high byte
     * during DW1000_CLOCK_LDE_LOAD, which table 4 pins to an exact value.
     */

    // Read current value
    uint8_t pmsc_ctrl0[2];
    _dw1000_reg_read(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0, pmsc_ctrl0, 2);

    // Change value according to mode
    switch(mode) {
    case DW1000_CLOCK_SEQUENCING:
	// UM §2.5.5.10 (table 4, step L-3): 0x0200 once the LDE load is done
	pmsc_ctrl0[0] &= ~DW1000_MSK_PMSC_CTRL0_SYSCLKS;
	pmsc_ctrl0[1] &= ~(DW1000_FLG_PMSC_CTRL0_LDECLK >> 8);
	break;

    case DW1000_CLOCK_SYS_XTI:
	pmsc_ctrl0[0] &= ~DW1000_MSK_PMSC_CTRL0_SYSCLKS;
	pmsc_ctrl0[0] |=  DW1000_VAL_PMSC_CTRL0_SYSCLKS_19M;
        break;

    case DW1000_CLOCK_SYS_PLL:
	pmsc_ctrl0[0] &= ~DW1000_MSK_PMSC_CTRL0_SYSCLKS;
	pmsc_ctrl0[0] |=  DW1000_VAL_PMSC_CTRL0_SYSCLKS_125M;
        break;

    case DW1000_CLOCK_TX_CONTINOUSFRAME:
	pmsc_ctrl0[0] = 0x22 | (pmsc_ctrl0[0] & 0xCC);	
        break;

    case DW1000_CLOCK_LDE_LOAD:
	// UM §2.5.5.10 (table 4, step L-1): PMSC_CTRL0[15:0] = 0x0301, ie:
	// system clock forced to the 19.2MHz XTI *and* LDECLK enabled.
	// LDECLK (bit 8) is marked reserved in UM §7.2.50.1 and has no
	// mnemonic there, but table 4 requires it set while the microcode is
	// copied from ROM to RAM; deca_device.c sets it too, in
	// _dwt_enableclocks(FORCE_LDE). Without it the microcode is not
	// copied, the LDE runs on an empty RAM (LDERUNE defaults to 1), and
	// RX_STAMP never gets its leading edge correction.
	// The high byte is assigned, not or-ed: the table prescribes the
	// exact value, and or-ing would make the sequence depend on bit 9
	// still holding its reset value.
	pmsc_ctrl0[0] &= ~DW1000_MSK_PMSC_CTRL0_SYSCLKS;
	pmsc_ctrl0[0] |=  DW1000_VAL_PMSC_CTRL0_SYSCLKS_19M;
	pmsc_ctrl0[1]  =  0x03;
        break;

    case DW1000_CLOCK_ACC_READ:
	// UM §7.2.38 leaves the accumulator readable only while its memory
	// is clocked, which the sequencer does not arrange on its own. The
	// receiver clock is forced to the 125MHz PLL, and FACE and AMCE
	// (§7.2.50.1) put the analog and the accumulator memory clocks on.
	// deca_device.c does the same three in _dwt_enableclocks(READ_ACC_ON).
	pmsc_ctrl0[0] &= ~DW1000_MSK_PMSC_CTRL0_RXCLKS;
	pmsc_ctrl0[0] |=  DW1000_VAL_PMSC_CTRL0_RXCLKS_125M
	                      << DW1000_OFF_PMSC_CTRL0_RXCLKS;
	pmsc_ctrl0[0] |=  DW1000_FLG_PMSC_CTRL0_FACE;
	pmsc_ctrl0[1] |=  DW1000_FLG_PMSC_CTRL0_AMCE >> 8;
	break;

    case DW1000_CLOCK_ACC_DONE:
	// The three back off again. RXCLKS_AUTO being 0, clearing the mask
	// is what returns the receiver clock to the sequencer.
	pmsc_ctrl0[0] &= ~DW1000_MSK_PMSC_CTRL0_RXCLKS;
	pmsc_ctrl0[0] &= ~DW1000_FLG_PMSC_CTRL0_FACE;
	pmsc_ctrl0[1] &= ~(DW1000_FLG_PMSC_CTRL0_AMCE >> 8);
#if DW1000_WITH_TEST_FORCE
	// A receive clock dw1000_test_force() holds stays held.
	if (dw->test_forced & DW1000_TEST_FORCE_RX)
	    pmsc_ctrl0[0] |= DW1000_VAL_PMSC_CTRL0_RXCLKS_125M
		                 << DW1000_OFF_PMSC_CTRL0_RXCLKS;
#endif
	break;

    default:
        break;
    }

    // Force sending lower byte (ie: sys/tx/rx clocks) first
    _dw1000_reg_write(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0,
		     &pmsc_ctrl0[0], 1);
    _dw1000_reg_write(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0 + 1,
		     &pmsc_ctrl0[1], 1);
}


/**
 * @internal
 * @brief  Force the transmitter clock on, or return it to sequencing
 *
 * @details Errata 1.4 §3.1 (TX-1): for a delayed transmit whose send
 *          time falls between the TXPUTE window and "time OK", the
 *          frame is not sent and *neither* HPDWARN nor TXPUTE is
 *          raised, so dw1000_tx_start() cannot tell the failure from a
 *          success and no TX done event ever follows. The workaround
 *          the erratum gives is to force the TX clock on before the
 *          delayed TX command is issued ("PMSC_CTRL0 bits 5,4 set to
 *          1,0"); returning it to automatic sequencing once the frame
 *          is out is this driver's own doing, so that the forced clock
 *          costs power only while a delayed send is pending.
 *
 * @note    PMSC_CTRL0 byte 0 holds SYSCLKS, RXCLKS and TXCLKS; it is
 *          read-modify-written so the other selections keep their value.
 *
 * @param[in]  dw       driver context
 * @param[in]  force    true to force the clock on, false to release it
 */
void _dw1000_tx_clock_force(dw1000_t *dw, bool force) {
    uint8_t pmsc_ctrl0 =
	_dw1000_reg_read8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);

    pmsc_ctrl0 &= ~DW1000_MSK_PMSC_CTRL0_TXCLKS;
    pmsc_ctrl0 |= (force ? DW1000_VAL_PMSC_CTRL0_TXCLKS_125M
		         : DW1000_VAL_PMSC_CTRL0_TXCLKS_AUTO)
	          << DW1000_OFF_PMSC_CTRL0_TXCLKS;

    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0,
		       pmsc_ctrl0);

    dw->tx_clk_forced = force ? 1 : 0;
}


void _dw1000_tx_clock_release(dw1000_t *dw) {
    if (dw->tx_clk_forced)
	_dw1000_tx_clock_force(dw, false);
}


#if DW1000_WITH_TEST_FORCE
/**
 * @internal
 * @brief Write the forced blocks, the others back to the sequencer
 *
 * @details Both registers read-modify-written: TXCLKS, which the
 *          delayed send forces (_dw1000_tx_clock_force()), and the
 *          other RF_CONF fields keep their value.
 */
static
void _dw1000_test_force_write(dw1000_t *dw, uint8_t force) {
    uint8_t pmsc_ctrl0 =
	_dw1000_reg_read8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);
    pmsc_ctrl0 &= ~(DW1000_MSK_PMSC_CTRL0_SYSCLKS |
		    DW1000_MSK_PMSC_CTRL0_RXCLKS);
    if (force & DW1000_TEST_FORCE_SYS)
	pmsc_ctrl0 |= DW1000_VAL_PMSC_CTRL0_SYSCLKS_125M
	                  << DW1000_OFF_PMSC_CTRL0_SYSCLKS;
    if (force & DW1000_TEST_FORCE_RX)
	pmsc_ctrl0 |= DW1000_VAL_PMSC_CTRL0_RXCLKS_125M
	                  << DW1000_OFF_PMSC_CTRL0_RXCLKS;
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0,
		       pmsc_ctrl0);

    uint32_t rf_conf =
	_dw1000_reg_read32(dw, DW1000_REG_RF_CONF, DW1000_OFF_RF_CONF);
    rf_conf &= ~(DW1000_MSK_RF_CONF_PLLFEN | DW1000_MSK_RF_CONF_LDOFEN);
    if (force & DW1000_TEST_FORCE_PLL)
	rf_conf |= DW1000_MSK_RF_CONF_PLLFEN;
    if (force & DW1000_TEST_FORCE_LDO)
	rf_conf |= DW1000_MSK_RF_CONF_LDOFEN;
    _dw1000_reg_write32(dw, DW1000_REG_RF_CONF, DW1000_OFF_RF_CONF,
			rf_conf);

    dw->test_forced = force;
}


bool dw1000_test_force(dw1000_t *dw, uint8_t force) {
    if ((force & ~DW1000_TEST_FORCE_ALL) || _dw1000_tx_pending(dw))
	return false;
    _dw1000_test_force_write(dw, force);
    return true;
}


void dw1000_test_force_read(dw1000_t *dw, uint8_t *pmsc_ctrl0,
			    uint32_t *rf_conf) {
    if (pmsc_ctrl0)
	*pmsc_ctrl0 = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
					DW1000_OFF_PMSC_CTRL0);
    if (rf_conf)
	*rf_conf    = _dw1000_reg_read32(dw, DW1000_REG_RF_CONF,
					 DW1000_OFF_RF_CONF);
}
#endif


/**
 * @internal
 * @brief Perform software reset of the DW1000
 *
 * @pre The SPI interface must have been initialized to call this
 *      function.
 *
 * @param[in]  dw       driver context
 */
static
void _dw1000_softreset(dw1000_t *dw) {
#if DW1000_WITH_TEST_FORCE
    // The manual does not say whether the reset clears RF_CONF: the
    // forced blocks are given back by hand, before it.
    if (dw->test_forced)
	_dw1000_test_force_write(dw, 0);
#endif

    // Switch to XTAL
    _dw1000_clocks(dw, DW1000_CLOCK_SYS_XTI);

    // Disable PKTSEQ
    //  (default value for the other bits of the 16-bit word are 0 anyway)
    _dw1000_reg_write16(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL1, 0x0000); 

    // Clear AON auto download (as reset will trigger AON download)
    _dw1000_reg_write16(dw, DW1000_REG_AON, DW1000_OFF_AON_WCFG, 0x0000);
    // Clear wake-up configuration
    _dw1000_reg_write8 (dw, DW1000_REG_AON, DW1000_OFF_AON_CFG0, 0x00);
    // Upload new configuration
    _dw1000_reg_write8 (dw, DW1000_REG_AON, DW1000_OFF_AON_CTRL,
			DW1000_FLG_AON_CTRL_SAVE);
    // UM §2.4.1.2: the AON array copy takes about 7µs, and SPI access
    // must be avoided while it runs. At 3MHz the next transaction nearly
    // covers it on its own, but nothing in the driver caps the SPI clock,
    // so wait rather than rely on the port being slow.
    _dw1000_delay_usec(10); // Be large, using 10µs instead of 7µs

    // Reset All (HIF, TX, RX, PMSC) (put flags to 0)
    _dw1000_reg_write8 (dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
			0x00);
    // DW1000 takes 10µs to lock clock PLL after reset (automatic after reset)
    _dw1000_delay_usec(12); // Be large, using 12µs instead of 10µs
    // Clear reset (put flags to 1)
    _dw1000_reg_write8 (dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
			0xF0);
    
    // Reset internal flags
    //   Every one that describes the chip goes with it: no receiver, no
    //   send, no start waiting, and SYS_STATUS 0 (UM §7.2.17, its reset
    //   value). rx_pass and rx_held describe a pass and an rx_ok callback
    //   of the caller's own, still running when this is reached from
    //   one, and stay.
    _dw1000_state_off(dw);
    dw->tx_clk_forced = 0;
    dw->tx_wake       = 0;
    dw->tx_delayed    = 0;
    dw->tx_kept       = 0;
    dw->sys_mask      = 0;              // UM §7.2.16: 0 at reset
    dw->rx_irq_held   = 0;
    dw->rx_reset_due  = 0;
    dw->rx_exposed    = 0;
    dw->rx_enabled_over = 0;
    dw->rx_fce_handled  = 0;        // no RXFCE record left to stand for
    dw->rx_live_kept    = 0;
    dw->rx_off_status   = 0;
    dw->rx_delayed    = 0;
    dw->rx_want       = DW1000_RX_WANT_NONE;
    dw->rx_want_mode  = DW1000_RX_IMMEDIATE;
    dw->tx_suspect    = 0;
    dw->tx_consumed   = 0;
#if DW1000_WITH_DEBUG
    dw->tx_late_flags = 0;
    dw->dbg_lde_cuts  = 0;
#endif
}


/**
 * @internal
 * @brief Tune the DW1000 radio
 *
 * @note  Magic is in the air!
 *
 * @param[in]  dw        driver context
 */
static inline
void _dw1000_radio_tuning(dw1000_t *dw) {
    /* The driver's own copy, already validated by dw1000_radio_is_valid()
     * and stored by dw1000_configure() before this is called.
     */
    const struct dw1000_radio *radio = &dw->radio;


    /* Retrieve channel/PRF/Bitrate table helpers
     */
    const struct _channel_tunning *ci = &channel_tunning
	                                [channel_table_mapping[radio->channel]];
    const struct _prf_tunning     *pi = &prf_tunning[radio->prf];   
    const struct _bitrate_tunning *bi = &bitrate_tunning[radio->bitrate];
  
    
    /* Configure LDE
     */
    // UM §7.2.47.2: A value of 12 or 13 for NTM, and a value of 3 for PMULT
    //               has been found to work well
    const uint8_t  lde_cfg1 = (3 << 5) | (13);   // PMULT = 3 / NTM = 13 

    // UM §7.2.47.6: LDE_CFG2
    //  (Using prf_tunning)
    const uint16_t lde_cfg2 = pi->lde_cfg2;

    // UM §7.2.47.7: LDE_REPC must be divided by 8 for 110Kb/s bitrate
    //  (Using lde_repc_tunning)
    uint16_t lde_repc = lde_repc_tunning[radio->rx_pcode];
    if (radio->bitrate == DW1000_BITRATE_110KBPS)
	lde_repc >>= 3;


    /* Configure FS_CTRL
     *  (Using channel_tunning)
     */
    const uint32_t fs_pll_cfg  = ci->fs_pll_cfg;
    const uint8_t  fs_pll_tune = ci->fs_pll_tune;

    
    /* Configure RF_CONF
     *  (Using channel_tunning)
     */
    const uint8_t  rf_rxctrlh  = ci->rf_rxctrlh;
    const uint32_t rf_txctrl   = ci->rf_txctrl;

    
    /* Configure TC_PGDELAY
     *  (Using channel_tunning)
     */
    const uint8_t  tc_pgdelay  = ci->tc_pgdelay;


    /* Configure TX_POWER
     *  (Using manual_tx_power)
     * XXX: this assume Smart Power is *disabled* (DIS_STXP),
     *      this is the case as this library is in Smart Power Disable
     *      by default, and doesn't support changing it for now
     */
    if (radio->tx_power & DW1000_TX_POWER_FLG_MANUAL) {
	// UM 2.18 §7.2.31.1: "The gain control range is 30.5 dB consisting
	// of 32 fine (mixer gain) control steps of 0.5 dB and 7 coarse (DA
	// gain) steps of 2.5 dB", ie 61 half-dB steps: 15 dB coarse
	// + 15.5 dB fine.
	//  NOTE: 2.12 reads 33.5 dB and 3 dB coarse steps, which 2.18
	//        corrects. A node calibrated against the 2.12 mapping is
	//        off by 0.5 dB per coarse step.
	uint8_t power_05db = radio->tx_power & DW1000_TX_POWER_MSK_MANUAL;
	if (power_05db > 61) power_05db = 61;
	// UM §7.2.31.4: power = coarse (DA, 2.5dB = 5 x 0.5dB steps)
	//                     + fine (mixer, 0.5dB steps, 0..31)
	// Coarse field is (6 - coarse) and is 3-bit encoded (110..000)
	//  Coarse is taken first, as UM §7.2.31.1 asks for the best
	//  spectral shape, with the remainder left to the fine steps.
	uint8_t coarse = power_05db / 5;
	if (coarse > 6) coarse = 6;
	uint8_t fine   = power_05db - coarse * 5;
	uint8_t power  = ((6 - coarse) << 5) | (fine);
	dw->tx_power = (power << 16) | (power << 8);
    } else {
	const struct _tx_power *tp =
	    &manual_tx_power[channel_table_mapping[radio->channel]];
	dw->tx_power = ((radio->prf == DW1000_PRF_64MHZ)
			  ? tp->prf_64mhz   // NOTE: PRF 4MHz is unsupported
			  : tp->prf_16mhz   //       by the DW1000
			) << 8;
    }
    
    /* Configure DRX Tune
     */
    // UM §7.2.40.2: DRX_TUNE0b
    //  (Using bitrate_tunning)
    uint16_t drx_tune0b = bi->drx_tune0b;
#if DW1000_WITH_PROPRIETARY_SFD
    if (radio->proprietary.sfd)
	drx_tune0b = bi->proprietary_sfd.drx_tune0b;
#endif
    
    // UM §7.2.40.3: DRX_TUNE1a
    //  (Using prf_tunning)
    const uint16_t drx_tune1a = pi->drx_tune1a;
	
    // UM §7.2.40.4: DRX_TUNE1b, Table 32's row for the pair; a pair
    //  with no row was refused by dw1000_radio_is_valid(). See AUDIT.md.
    const uint16_t drx_tune1b = _dw1000_drx_tune1b(radio);

    // UM §7.2.40.5: DRX_TUNE2
    //  (Using prf_tunning)
    const uint32_t drx_tune2 = pi->drx_tune2[radio->rx_pac];

    // Preamble and SFD lengths, in symbols. Used by the SFD timeout just
    // below, and by the transmit airtime cached at the end of this
    // function; computed unconditionally so that both have them whatever
    // DW1000_WITH_SFD_TIMEOUT* select.
    //
    // UM §4.1.3: SFD detection
    //  In the standard, the SFD is 64 symbols long for 110Kb/s,
    //  and 8 symbols for other bitrate (8500Kb/s, 6.8Mb/s)
    const uint16_t plen_symbols = plen_symbol_size[radio->tx_plen];
    const uint16_t sfd_symbols  =
#if DW1000_WITH_PROPRIETARY_SFD
	radio->proprietary.sfd
	? bitrate_tunning[radio->bitrate].proprietary_sfd.usr_sfd_len
	:
#endif
	  ((radio->bitrate == DW1000_BITRATE_110KBPS) ? 64 : 8);

    // UM §7.2.40.7: DRX_SFDTOC
    // Timeout value of 0 is forbidden, so guess the optimal timeout
    // SFD timeout is in symbol unit.
    // It seems to be possible to compute optimal timeout value
    //    1
    //  + Preamble length
    //  + SFD length (SFD = Start of Frame Delimiter)
    //  - PAC size   (PAC = Preamble Acquisition Chunk)
    const uint16_t drx_sfdtoc =
#if DW1000_WITH_SFD_TIMEOUT
	radio->sfd_timeout ? radio->sfd_timeout
	                   :
#endif
#if DW1000_WITH_SFD_TIMEOUT_DEFAULT
        DW1000_SFD_TIMEOUT_DEFAULT
#else
	(1 + plen_symbols + sfd_symbols - pac_symbol_size[radio->rx_pac])
#endif
	;
    
    // UM §7.2.40.10: DRX_TUNE4H
    const uint16_t drx_tune4h = radio->tx_plen == DW1000_PLEN_64
	                      ? 0x0010  // For preample length == 64
	                      : 0x0028; // For preample length >= 128


    /* Configure AGC Tune (UM §7.2.36)
     */
    // UM §7.2.36.3: AGC_TUNE1
    //  (Using prf_tunning)
    const uint16_t agc_tune1 = pi->agc_tune1;

    // UM §7.2.36.5: AGC_TUNE2
    const uint32_t agc_tune2 = 0x2502A907;

    // UM §7.2.36.7: AGC_TUNE3
    const uint16_t agc_tune3 = 0x0035;
    
#if DW1000_WITH_PROPRIETARY_SFD
    /* Configure USR_SFD
     */
    // UM §7.2.34: User defined SFD sequence
    // In our case we are only dealing with decawave configuration
    //   which impact SFD_LENGTH (ie: when DWSFD of CHAN_CTRL is set)
    uint8_t usr_sfd_len = bi->proprietary_sfd.usr_sfd_len;
#endif


    /* Save RXPACC adjustement
     */
    // We are only dealing with Standard or Decawave SFD (no user defined)
    // UM §7.2.18: [Table 18]: RXPACC Adjustement by SFD code
    //  Norm         | SFD length | Adjustement | Bitrate
    //               |            | to RXPACC   | (recommanded for SFD)
    //  -------------+------------+-------------+----------------------
    //  Standard     |  8         |  -5         | 6800k or 850k
    //               | 64         | -64         |  110k 
    //  -------------+--------------------------+----------------------
    //  Decawave     |  8         | -10         | 6800k
    //   proprietary | 16         | -18         |  850k
    //               | 64         | -82         |  110k
#if DW1000_WITH_PROPRIETARY_SFD
    /* SETTLED at 6.8 Mbps, by measurement. The DWSFD field text
     * (UM §7.2.32) ends "(For 6.8 Mbps the standard 8-symbol SFD)",
     * which read one way would make the standard-8 adjustment (-5) the
     * right one there, and the Decawave-8 row of table 18 (-10) wrong.
     *
     * It is the other reading: the Decawave SFD is 8 symbols long at
     * 6.8 Mbps, and DWSFD still selects it. Measured on the bench
     * (6.8 Mbps, 40 frames per run, the
     * matched runs interleaved with the crossed ones so a dead link
     * could not be mistaken for a result):
     *
     *   transmitter  receiver   frames heard
     *   DWSFD set    set        40, 40
     *   DWSFD clear  clear      40, 40
     *   DWSFD set    clear       0
     *   DWSFD clear  set         0, 0
     *
     * Setting DWSFD changes the sequence on the air at 6.8 Mbps: a node
     * with it set cannot hear a node without it, either way round. And
     * UM 2.15 §7.2.32 says DWSFD takes precedence, TNSSFD and RNSSFD
     * being ignored while it is set, so the sequence it selects cannot
     * be the user-defined SFD of table 22 (whose bytes this driver never
     * programs anyway). What is left is the Decawave SFD, so the
     * Decawave-8 adjustment is the correct one and the driver keeps it.
     *
     * The measurement is not of RXPACC itself, the direct check, but
     * of which sequence goes on the air, which is the fact the
     * adjustment depends on.
     */
    if (radio->proprietary.sfd) {
	switch(usr_sfd_len) {
	case  8: dw->rxpacc_adj = -10; break;
	case 16: dw->rxpacc_adj = -18; break;
	case 64: dw->rxpacc_adj = -82; break;
	default: DW1000_ASSERT(0, "unexpected proprietary SFD length");
	}
    } else {
#endif
	// UM §4.1.3: SFD detection
	//  SFD is 64 symbols for 110k bitrate, otherwise it is 8 symbols
	dw->rxpacc_adj = (radio->bitrate == DW1000_BITRATE_110KBPS) ? -64 : -5;
#if DW1000_WITH_PROPRIETARY_SFD
    }
#endif

    /* Transmit airtime of the preamble and SFD (Ton)
     *
     * APS022 §5.4 and its figure 5: for a delayed send the programmed
     * time, which is the RMARKER, has to be later than the moment the
     * TXSTRT command is issued *plus* Ton, because the RMARKER marks the
     * end of the SFD and the chip must already be transmitting preamble
     * by then. Cached here in device clock ticks so that
     * dw1000_tx_extended_vsendv() can size its default delay and refuse
     * a lead that cannot be met.
     *
     * At 4096+64 symbols and 65024 ticks a symbol this is about 2.7e8
     * ticks, comfortably inside a uint32_t (~4.3e9, ie ~67 ms).
     */
    dw->tx_ton = (uint32_t)(plen_symbols + sfd_symbols)
	       * ((radio->prf == DW1000_PRF_64MHZ)
		  ? DW1000_TICKS_PER_PSYM_64MHZ
		  : DW1000_TICKS_PER_PSYM_16MHZ);

    
    /* Apply configurations
     */
    // Apply LDE_IF
    _dw1000_reg_write16(dw, DW1000_REG_LDE_IF,   DW1000_OFF_LDE_REPC,
		       lde_repc);
    _dw1000_reg_write8 (dw, DW1000_REG_LDE_IF,   DW1000_OFF_LDE_CFG1,
		       lde_cfg1);
    _dw1000_reg_write16(dw, DW1000_REG_LDE_IF,   DW1000_OFF_LDE_CFG2,
		       lde_cfg2);
    
    // Apply FS_CTRL
    _dw1000_reg_write32(dw, DW1000_REG_FS_CTRL,  DW1000_OFF_FS_PLLCFG,
		       fs_pll_cfg);
    _dw1000_reg_write8 (dw, DW1000_REG_FS_CTRL,  DW1000_OFF_FS_PLLTUNE,
		       fs_pll_tune);

    // Apply RF_CONF
    _dw1000_reg_write8 (dw, DW1000_REG_RF_CONF,  DW1000_OFF_RF_RXCTRLH,
		       rf_rxctrlh);
    _dw1000_reg_write32(dw, DW1000_REG_RF_CONF,  DW1000_OFF_RF_TXCTRL,
		       rf_txctrl);

    // Apply TC_PGDELAY
    _dw1000_reg_write8 (dw, DW1000_REG_TX_CAL,   DW1000_OFF_TC_PGDELAY,
		       tc_pgdelay);

    // Apply TX_POWER
    _dw1000_reg_write32(dw, DW1000_REG_TX_POWER, DW1000_OFF_NONE,
		       dw->tx_power);

    // Apply AGC_CTRL
    _dw1000_reg_write16(dw, DW1000_REG_AGC_CTRL, DW1000_OFF_AGC_TUNE1,
		       agc_tune1);
    _dw1000_reg_write32(dw, DW1000_REG_AGC_CTRL, DW1000_OFF_AGC_TUNE2,
		       agc_tune2);
    _dw1000_reg_write16(dw, DW1000_REG_AGC_CTRL, DW1000_OFF_AGC_TUNE3,
		       agc_tune3);

    // Apply DRX_CONF
    _dw1000_reg_write16(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_TUNE0B,
		       drx_tune0b);
    _dw1000_reg_write16(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_TUNE1A,
		       drx_tune1a);
    _dw1000_reg_write16(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_TUNE1B,
		       drx_tune1b);
    _dw1000_reg_write32(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_TUNE2,
		       drx_tune2);
    _dw1000_reg_write16(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_TUNE4H,
		       drx_tune4h);
    _dw1000_reg_write16(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_SFDTOC,
		       drx_sfdtoc);

    // Apply USR_SFD
#if DW1000_WITH_PROPRIETARY_SFD
    if (radio->proprietary.sfd) {
	_dw1000_reg_write8 (dw, DW1000_REG_USR_SFD,  DW1000_OFF_USR_SFD_LENGTH,
			   usr_sfd_len);
    }
#endif   
    
    // HOTFIX: From the official deca_device.c:
    // "The SFD transmit pattern is initialised by the DW1000 upon a
    //  user TX request, but (due to an IC issue) it is not done for an
    //  auto-ACK TX. The SYS_CTRL write below works around this issue,
    //  by simultaneously initiating and aborting a transmission, which
    //  correctly initialises the SFD after its configuration or
    //  reconfiguration.  This issue is not documented at the time of
    //  writing this code. It should be in next release of DW1000 User
    //  Manual (v2.09, from July 2016)."
    // It is documented since UM 2.12, §5.3.1.2 (p. 52).
    // => Request "TX start" and "TRX off" at the same time
    _dw1000_reg_write8 (dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_TRXOFF);
    // The TRXOFF stops whatever the transceiver was doing, and nothing
    // of it may stand afterwards. A listening receiver: a state still
    // reading RX would have the rx_keep_on reconcile see it up, start
    // nothing, and the next frame would be lost. A pending send, which
    // it cancels with no TXFRS ever raised (UM §7.2.15): a state still
    // reading TX would refuse the next send until the dropped-send
    // check gave up on it and reported it through tx_dropped, the TX
    // clock forced on for it (Errata 1.4 §3.1) all that while. A frame
    // received and not yet reported is dropped with every receive
    // event: its report would use the new configuration's constants
    // (_dw1000_rx_configure_drops()).
    _dw1000_trxoff_tail(dw, _dw1000_rx_configure_drops(dw), 0);
}


void _dw1000_rx_reset(dw1000_t *dw) {
    // Trigger reset for RX by creating a 0 pulse
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		      0xE0);
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		      0xF0);
}


/**
 * @internal
 * @brief Read the carrier recovery integrator off the chip
 *
 * @param[in]  dw       driver context
 *
 * @return the 21-bit integrator, sign-extended
 */
int32_t _dw1000_rx_read_car_int(dw1000_t *dw) {
    // UM §7.2.40.11: 3 octets, 21 bits signed. Read exactly 3: the octet
    // after it (0x27:2B) is undocumented.
    uint8_t  b[DW1000_LEN_DRX_CAR_INT];
    _dw1000_reg_read(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_CAR_INT,
		     b, sizeof(b));
    uint32_t x = ((uint32_t)b[0]       | ((uint32_t)b[1] <<  8) |
		  ((uint32_t)b[2] << 16)) & DW1000_MSK_DRX_CAR_INT;
    // Sign extending, as dw1000_rx_get_time_tracking() does for RXTOFS
    const int32_t m = 1U << 20;
    return ((int32_t)x ^ m) - m;
}


/**
 * @internal
 * @brief Get the frame's RXPACC, raw
 *
 * @param[in]  dw       driver context
 *
 * @return RX_FINFO.RXPACC, unadjusted
 */
static inline
uint16_t _dw1000_rx_read_rxpacc(dw1000_t *dw) {
    // UM §7.2.18: RX Frame Information Register (RXPACC field)
    return (uint16_t)
	((_dw1000_reg_read32(dw, DW1000_REG_RX_FINFO, DW1000_OFF_NONE) &
	  DW1000_MSK_RX_FINFO_RXPACC) >> DW1000_SFT_RX_FINFO_RXPACC);
}


/**
 * @internal
 * @brief Get the frame's DRX_RXPACC_NOSAT
 *
 * @param[in]  dw       driver context
 *
 * @return DRX_RXPACC_NOSAT, the frame's own in double buffered mode
 */
static inline
uint16_t _dw1000_rx_read_rxpacc_nosat(dw1000_t *dw) {
    // UM table 7 lists RX_FINFO (and so RXPACC) among the double
    // buffered registers, but not DRX_RXPACC_NOSAT. In double buffered
    // mode the live register may already describe the *next* frame, so
    // use the value dw1000_process_events() sampled for this one.
    return dw->config->dblbuff
	? dw->rxpacc_nosat
	: _dw1000_reg_read16(dw, DW1000_REG_DRX_CONF,
			     DW1000_OFF_DRX_RXPACC_NOSAT);
}


/**
 * @internal
 * @brief Get the preamble accumulation count
 *
 * @param[in]  dw       driver context
 *
 * @return the preamble acculumation count
 */
static inline
uint16_t _dw1000_rx_get_pacc_count(dw1000_t *dw) {
    // Get Preamble accumulation count... and adjust it
    uint16_t rxpacc       = _dw1000_rx_read_rxpacc(dw);
    uint16_t rxpacc_nosat = _dw1000_rx_read_rxpacc_nosat(dw);
    if (rxpacc == rxpacc_nosat) {
	// The SFD adjustment is negative; clamp at 0 instead of
	// wrapping the unsigned count when the accumulation was
	// shorter than the adjustment
	int32_t adjusted = (int32_t)rxpacc + dw->rxpacc_adj;
	rxpacc = (adjusted > 0) ? adjusted : 0;
    }

    return rxpacc;
}


#if DW1000_WITH_PROFILING_SPI
// The cycle clock at the start of a transfer, read only when the
// transfer counts in a path (DW1000_WITH_PROFILING_SPI).
static inline uint32_t
_dw1000_spi_profile_start(const dw1000_t *dw)
{
    return dw->spi_timed ? _dw1000_cycles_get() : 0;
}

// The transfer started at @p t0, of @p octets octets (SPI header and
// data), is over: its time, one access and its octets to the tally of
// the path it counts in. spi_at is the one the start read: nothing a
// transfer runs opens or closes a path.
static inline void
_dw1000_spi_profile_stop(dw1000_t *dw, uint32_t t0, size_t octets)
{
    if (! dw->spi_timed)
	return;

    const uint32_t t1 = _dw1000_cycles_get();
    const uint32_t dt = (uint32_t)(t1 - t0);  // modulo 2^32: the clock wraps

    if (dw->spi_at != DW1000_SPI_AT_NONE) {
	dw1000_spi_tally_t *t = &dw->spi_tally[dw->spi_at - 1];

	t->cycles += dt;
	t->count++;
	t->octets += (uint32_t)octets;
    }
}
#endif


/*===========================================================================*/
/* Exported functions                                                        */
/*===========================================================================*/

// Registers (read/write)
//----------------------------------------------------------------------

void _dw1000_reg_read(dw1000_t *dw,
    uint8_t reg, size_t offset, void* data, size_t length) {
    DW1000_ASSERT(reg    <= 0x3F,               "invalid register number");
    DW1000_ASSERT(offset <= 0x7FFFu,            "out of range offset");
    DW1000_ASSERT(length <= (0x8000u - offset), "out of range length");

    // Build SPI header
    uint8_t hdr[DW1000_SPI_HEADER_MAX_LENGTH];
    size_t hdrlen;
    _dw1000_spi_header(reg, offset, false, hdr, &hdrlen);

#if DW1000_WITH_PROFILING_SPI
    const uint32_t t0 = _dw1000_spi_profile_start(dw);
#endif
    _dw1000_spi_recv(dw->config->spi, hdr, hdrlen, data, length);
#if DW1000_WITH_PROFILING_SPI
    _dw1000_spi_profile_stop(dw, t0, hdrlen + length);
#endif
#if DW1000_WITH_SPI_COUNT
    dw->spi_octets   += (uint32_t)(hdrlen + length);
    dw->spi_accesses += 1;
#endif
}


void _dw1000_reg_write(dw1000_t *dw,
    uint8_t reg, size_t offset, void* data, size_t length) {
    DW1000_ASSERT(reg    <= 0x3F,               "invalid register number");
    DW1000_ASSERT(offset <= 0x7FFFu,            "out of range offset");
    DW1000_ASSERT(length <= (0x8000u - offset), "out of range length");

    // Build SPI header
    uint8_t hdr[DW1000_SPI_HEADER_MAX_LENGTH];
    size_t hdrlen;
    _dw1000_spi_header(reg, offset, true, hdr, &hdrlen);

#if DW1000_WITH_PROFILING_SPI
    const uint32_t t0 = _dw1000_spi_profile_start(dw);
#endif
    _dw1000_spi_send(dw->config->spi, hdr, hdrlen, data, length);
#if DW1000_WITH_PROFILING_SPI
    _dw1000_spi_profile_stop(dw, t0, hdrlen + length);
#endif
#if DW1000_WITH_SPI_COUNT
    dw->spi_octets   += (uint32_t)(hdrlen + length);
    dw->spi_accesses += 1;
#endif
}


// OTP (read)
//----------------------------------------------------------------------

void dw1000_otp_read(dw1000_t *dw,
		     uint16_t address, uint32_t *data, size_t length) {
    DW1000_ASSERT(address <= 0x07FFu, "address is 11-bit encoded");
    DW1000_ASSERT(length  <= (0x0800u - address), "out of range");

    // Assuming we have exclusive use of the OTP_CTRL,
    // so we don't care about previously assigned value

    // UM §6.3.2 (table 13): each word is read by writing the address,
    // then OTPREAD|OTPRDEN, then clearing OTP_CTRL, and only then
    // reading OTP_RDAT. OTPREAD is self clearing, OTPRDEN is not, so
    // leaving it asserted across the read departs from the documented
    // sequence (and from deca_device.c's _dwt_otpread()).
    const uint16_t otp_ctrl = DW1000_FLG_OTP_CTRL_OTPREAD |
	                      DW1000_FLG_OTP_CTRL_OTPRDEN;
    for ( ; length-- > 0 ; address++, data++) {
	// Write the address to read
	_dw1000_reg_write16(dw, DW1000_REG_OTP_IF, DW1000_OFF_OTP_ADDR,
			   address);
	// Perform reading by asserting OTP Read (self clearing)
	// and having OTP Read Enable set
	_dw1000_reg_write16(dw, DW1000_REG_OTP_IF, DW1000_OFF_OTP_CTRL,
			   otp_ctrl);
	// Clear OTP_CTRL (OTPRDEN is not self clearing)
	_dw1000_reg_write16(dw, DW1000_REG_OTP_IF, DW1000_OFF_OTP_CTRL,
			   0x0000);
	// Read Value
	*data = _dw1000_reg_read32(dw, DW1000_REG_OTP_IF, DW1000_OFF_OTP_RDAT);
    }
}


// Setup helpers
//----------------------------------------------------------------------

bool
dw1000_get_calibration(uint8_t channel, uint8_t prf,
		       uint8_t *power, uint16_t *separation) {
    if ((channel < 1) || (channel > 7) || (channel == 6)) {
	return false;
    }

    switch(prf) {
    case DW1000_PRF_16MHZ:
    case DW1000_PRF_64MHZ:
	break;
    case DW1000_PRF_4MHZ:
    default:
	return false;
    }
    
    // Retrieve calibration information
    const struct _channel_prf_calibration *calib =
	&channel_prf_calibration[ channel_table_mapping[channel] ][ prf ];

    // Save calibration information
    if (power) {
	*power      = calib->power;
    }
    if (separation) {
	*separation = calib->separation;
    }

    return true;
}


// Initialisation
//----------------------------------------------------------------------

void dw1000_init(dw1000_t *dw, const dw1000_config_t *cfg) {
    memset(dw, 0, sizeof(*dw));
    dw->config = cfg;
#if DW1000_WITH_PROFILING
    dw->tx_latency.min = UINT32_MAX;   // no sample yet
#if DW1000_WITH_PROFILING_TXSTRT
    dw->tx_latency_to_txstrt.min = UINT32_MAX;
#endif
#endif
#if DW1000_WITH_PROFILING_SPI
    dw1000_spi_profile_reset(dw);      // no sample yet
#endif
}

void dw1000_hardreset(dw1000_t *dw) {
    if (dw->config->reset == DW1000_IOLINE_NONE)
	return;

    // Perform hard reset
    // Datasheet §5.6.3.1: RSTn is pulled low at least T_RST_OK (10 ns),
    // then released to high impedance; it is never driven high.
    _dw1000_ioline_pull_low(dw->config->reset);
    _dw1000_delay_usec(1); // Be large, using 1µs instead of 10ns
    _dw1000_ioline_release(dw->config->reset);
    dw->sys_mask = 0;                   // UM §7.2.16: 0 at reset
    dw->rx_irq_held = 0;

    // Ensure wake up after reset
    if (dw->config->wakeup != DW1000_IOLINE_NONE)
	_dw1000_ioline_set(dw->config->wakeup);

    // Seems that 5ms should be enough to have the chip running
    // but not quite sure about it see UM §2.4
    _dw1000_delay_msec(8);  // Be large, using 8ms instead of 5ms
}


int dw1000_hardreset_check(dw1000_t *dw, uint32_t *held_id,
			   uint32_t *after_id) {
    const dw1000_config_t *cfg = dw->config;
    uint32_t held, after;

    if (cfg->reset == DW1000_IOLINE_NONE)
	return -3;

    _dw1000_spi_low_speed(cfg->spi);

    // Held long enough that the read below is surely inside it.
    _dw1000_ioline_pull_low(cfg->reset);
    _dw1000_delay_msec(1);
    held = _dw1000_reg_read32(dw, DW1000_REG_DEV_ID, 0);
    _dw1000_ioline_release(cfg->reset);
    dw->sys_mask = 0;                   // UM §7.2.16: 0 at reset
    dw->rx_irq_held = 0;

    if (cfg->wakeup != DW1000_IOLINE_NONE)
	_dw1000_ioline_set(cfg->wakeup);

    // As dw1000_hardreset(): 5 ms is the manual's, 8 ms the margin.
    _dw1000_delay_msec(8);
    after = _dw1000_reg_read32(dw, DW1000_REG_DEV_ID, 0);

    if (held_id  != NULL) *held_id  = held;
    if (after_id != NULL) *after_id = after;

    if (held == DW1000_ID_DEVICE)
	return -1;
    if (after != DW1000_ID_DEVICE)
	return -2;
    return 0;
}

int dw1000_initialise(dw1000_t *dw) {
    // We won't bother to read default register value. We assume
    // values are at their defaults due to reset performed inside

    const dw1000_config_t *cfg = dw->config;

    // Double buffering with nowhere to report an overrun is a receiver
    // that stops for good on the first one. dw1000_process_events()
    // recovers the chip (transceiver off, receiver reset, pointers
    // re-aligned) but leaves the re-arming to the host, as it does for
    // every other receive error, and the rx_error callback is how the
    // host is asked to do it. With none registered the recovery runs to
    // completion and nothing ever enables the receiver again.
    //
    // Refused rather than papered over. A driver that re-armed by itself
    // here would hide the frames an overrun means were lost, which is
    // exactly what a host measuring distances cannot afford not to know.
    // And refused at initialisation rather than at the overrun, because
    // it is a property of the configuration: this is the cheapest moment
    // to say so, and it is before any SPI traffic.
    //
    // It is also what lets the MRXOVRR line below be conditioned on
    // cfg->dblbuff alone and still match the rest of that block, every
    // other line of which is conditioned on the callback that consumes
    // the event.
    if (cfg->dblbuff && (cfg->cb.rx_error == NULL))
	return -1;

    // A crystal trim the 5 bits of FS_XTALT cannot hold is refused, not
    // cut to another trim with dw->xtrim reporting the one asked for
    if (cfg->xtrim > 0x1F)
	return -1;

    // Start SPI at low speed
    _dw1000_spi_low_speed(cfg->spi);
    
    // Read and validate device ID
    dw->id.device = _dw1000_reg_read32(dw, DW1000_REG_DEV_ID, 0);
    if (dw->id.device != DW1000_ID_DEVICE) {
        return -1;
    }

    // Ensure reset state
    _dw1000_softreset(dw);
    
    // Clock need to be running at XTAL value for safe reading of OTP
    // or loading microcode (see MN: _dw1000_phy_load_microcode)
    _dw1000_clocks(dw, DW1000_CLOCK_SYS_XTI);

    // Retrieve Chip and Lot identification
    // UM 6.3.1: OTP memory map
    dw->id.chip = dw1000_otp_get(dw, DW1000_OTP_CHIP_ID) & DW1000_MSK_CHIP_ID;
    dw->id.lot  = dw1000_otp_get(dw, DW1000_OTP_LOT_ID ) & DW1000_MSK_LOT_ID;
    
    // Clock PLL lock detect tune.
    //  (Default value for the WAIT register is 0)
    // UM §7.2.37.1: Ensure reliable operation of the clock PLL lock
    //               detect flags.
    _dw1000_reg_write32(dw, DW1000_REG_EXT_SYNC, DW1000_OFF_EC_CTRL,
		       DW1000_FLG_EC_CTRL_PLLLDT);

    // Read OTP reference volatage / temperature
    uint32_t vbat = dw1000_otp_get(dw, DW1000_OTP_VBAT);
    uint32_t temp = dw1000_otp_get(dw, DW1000_OTP_TEMP);
    dw->ref_vbat_33  = vbat & 0xFF;
    dw->ref_vbat_37  = (vbat >> 8) & 0xFF;
    dw->ref_temp_23  = temp & 0xFF;
    dw->ref_temp_ant = (temp >> 8) & 0xFF;
    
    // Read OTP revision number, and XTAL trim value
    // UM §6.3.1: OTP memory map
    uint32_t rev_trim = dw1000_otp_get(dw, DW1000_OTP_REV_XTRIM);
    dw->otp_rev = (rev_trim >> 8) & 0xFF;
    dw->xtrim   = (rev_trim >> 0) & 0x1F;

    // Replace OTP XTRAL trim value if there is a user defined
    if (cfg->xtrim) {
	dw->xtrim = cfg->xtrim;
    }
    
    // If no calibration value, set to mid-range
    if (!dw->xtrim) {
        dw->xtrim = DW1000_XTRIM_MIDRANGE; 
    }

    // Configure XTAL trim (5 bits)
    // UM §7.2.44.5: bits 7/6/5 must be kept at 0/1/1
    _dw1000_reg_write8(dw, DW1000_REG_FS_CTRL, DW1000_OFF_FS_XTALT,
		       (3 << 5) | (dw->xtrim & 0x1F));

    // Automatically load LDO tune from OTP and kick it
    // UM §2.4.1.3: Only first byte of OTP_LDOTUNE need to be checked 
    uint32_t ldo_tune = dw1000_otp_get(dw, DW1000_OTP_LDO_TUNE);
    if (ldo_tune & 0xFF) {
	// Kick LDO
	_dw1000_reg_write8(dw, DW1000_REG_OTP_IF, DW1000_OFF_OTP_SF,
			   DW1000_FLG_OTP_SF_LDO_KICK); 
	// Remain us, that sleep mode must kick LDO tune at wake-up
	dw->sleep_mode |= DW1000_FLG_AON_WCFG_ONW_LLDO;
    }

    // Dealing with LDE (leading edge detect) code
    // UM §7.2.46.3: Load code or clear run bit
    if (cfg->lde_loading) { //-> Loading of LDE code
	// UM §2.5.5.10 (table 4, step L-1): the load only happens with
	// PMSC_CTRL0[15:0] at 0x0301; step L-3 (back to 0x0200) is done by
	// the DW1000_CLOCK_SEQUENCING switch below.
	_dw1000_clocks(dw, DW1000_CLOCK_LDE_LOAD);

	// Start the LDE load (table 4, step L-2)
	_dw1000_reg_write16(dw, DW1000_REG_OTP_IF, DW1000_OFF_OTP_CTRL,
			    DW1000_FLG_OTP_CTRL_LDELOAD);

	// Official deca_device.c says that loading code can take up to 120 µs
	_dw1000_delay_usec(150); // Be large, using 150µs instead of 120µs
    
	// Remain us, that sleep mode must load the LDE code at wake-up
        dw->sleep_mode |= DW1000_FLG_AON_WCFG_ONW_LLDE;
    } else {                       //-> Disable LDE running (as no code loaded)
	_dw1000_reg_clear32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL1,
			    DW1000_FLG_PMSC_CTRL1_LDERUNE);
    }

    // Return clocks to default behaviour
    _dw1000_clocks(dw, DW1000_CLOCK_SEQUENCING); 

    // According to official deca_device.c:
    //   The 3 bits in AON CFG1 register must be cleared
    //   to ensure proper operation of the DW1000 in DEEPSLEEP mode.
    // UM §7.2.45.8: Other bits defaults to 0
    _dw1000_reg_write16(dw, DW1000_REG_AON, DW1000_OFF_AON_CFG1, 0x0000);
    
    // Read system register / store local copy.
    //   Configuring: double buffer / smart power / irq polarity
    //
    // UM §7.2.6: the reserved bits should always be set to 0
    //  
    // WARN: Disabling Smart Power by default, as Smart Power can impact
    //       ranging calculation when applying correction bias
    uint32_t sys_cfg = _dw1000_reg_read32(dw, DW1000_REG_SYS_CFG, 0) &
	               DW1000_MSK_SYS_CFG;
    if (cfg->dblbuff) { sys_cfg &= ~DW1000_FLG_SYS_CFG_DIS_DRXB; }
    else              { sys_cfg |=  DW1000_FLG_SYS_CFG_DIS_DRXB; }
    if (cfg->rxauto)  { sys_cfg |=  DW1000_FLG_SYS_CFG_RXAUTR;   }
    sys_cfg |=  DW1000_FLG_SYS_CFG_HIRQ_POL;
    sys_cfg |=  DW1000_FLG_SYS_CFG_DIS_STXP;   // Disable Smart Power
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE, sys_cfg);
    dw->reg.sys_cfg = sys_cfg;
    
    // Switch SPI to high speed (if supported)
    _dw1000_spi_high_speed(cfg->spi);

    // GPIO for LEDs
    if (cfg->leds) {
	// Ensure kHZ clock is running and enable de-bouncing clock.
	// XXX: seems to be mandatory?!
	uint32_t pmsc_ctrl0 =
	    _dw1000_reg_read32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);
	pmsc_ctrl0 |= DW1000_FLG_PMSC_CTRL0_GPDCE    |
	              DW1000_FLG_PMSC_CTRL0_KHZCLKEN ;
	_dw1000_reg_write32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0,
			   pmsc_ctrl0);

	// Configure GPIO for LED mode
        uint32_t gpio_mode =
	    _dw1000_reg_read32(dw, DW1000_REG_GPIO_CTRL, DW1000_OFF_GPIO_MODE);
        gpio_mode &= ~(DW1000_MSK_GPIO_MSGP0 | DW1000_MSK_GPIO_MSGP1 |
		       DW1000_MSK_GPIO_MSGP2 | DW1000_MSK_GPIO_MSGP3);
	if (cfg->leds & DW1000_LED_RXOK)
	    gpio_mode |= DW1000_VAL_GPIO_0_RXOKLED << DW1000_SFT_GPIO_MSGP0;
	if (cfg->leds & DW1000_LED_SFD )
	    gpio_mode |= DW1000_VAL_GPIO_1_SFDLED  << DW1000_SFT_GPIO_MSGP1;
	if (cfg->leds & DW1000_LED_RX  )
	    gpio_mode |= DW1000_VAL_GPIO_2_RXLED   << DW1000_SFT_GPIO_MSGP2;
	if (cfg->leds & DW1000_LED_TX  )
	    gpio_mode |= DW1000_VAL_GPIO_3_TXLED   << DW1000_SFT_GPIO_MSGP3;
        _dw1000_reg_write32(dw, DW1000_REG_GPIO_CTRL, DW1000_OFF_GPIO_MODE,
			   gpio_mode);

        // Enable LEDs to blink and set default blink time.
        uint32_t pmsc_ledc = DW1000_FLG_PMSC_LEDC_BLNKEN | cfg->leds_blink_time;
        _dw1000_reg_write32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_LEDC,
			   pmsc_ledc);
    }

    // GPIO (IRQ)
    uint32_t gpio_mode =
	_dw1000_reg_read32(dw, DW1000_REG_GPIO_CTRL, DW1000_OFF_GPIO_MODE);
    gpio_mode &= ~(DW1000_MSK_GPIO_MSGP8);
    gpio_mode |= ((cfg->irq == DW1000_IOLINE_NONE)
		  ? DW1000_VAL_GPIO_8_GPIO
		  : DW1000_VAL_GPIO_8_IRQ) << DW1000_SFT_GPIO_MSGP8;
    _dw1000_reg_write32(dw, DW1000_REG_GPIO_CTRL, DW1000_OFF_GPIO_MODE,
		       gpio_mode);

    // Antenna delay
    _dw1000_reg_write16(dw, DW1000_REG_LDE_IF,  DW1000_OFF_LDE_RXANTD,
		       cfg->rx_antenna_delay);
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE,
		       cfg->tx_antenna_delay);

    // By default enable interrupt corresponding to the registered callbacks
    uint32_t sys_mask = 0;
    if (cfg->cb.tx_done   ) { sys_mask |= DW1000_FLG_SYS_MASK_MTXFRS;     }
    if (cfg->cb.rx_timeout) { sys_mask |= DW1000_MSK_SYS_MASK_ALL_RX_TO;  }
    if (cfg->cb.rx_error  ) { sys_mask |= DW1000_MSK_SYS_MASK_ALL_RX_ERR; }
    if (cfg->cb.rx_bad_frame) { sys_mask |= DW1000_FLG_SYS_MASK_MRXFCE;   }
    if (cfg->cb.rx_ok     ) { sys_mask |= DW1000_FLG_SYS_MASK_MRXFCG;     }
    // Double buffering holds one frame while the next lands in the other
    // buffer; a third arriving before the host has freed one is an
    // overrun. dw1000_process_events() recovers from it, but only gets
    // the chance if the overrun raises an interrupt: RXOVRR is absent
    // from ALL_RX_ERR, so a double buffered host that does not unmask it
    // here stays in the errored state of UM §4.3.5 instead of recovering.
    if (cfg->dblbuff      ) { sys_mask |= DW1000_FLG_SYS_MASK_MRXOVRR;    }
    dw1000_interrupt(dw, sys_mask, true);

    return 0;
}


/*
 * Check a radio configuration against what the DW1000 accepts; public,
 * documented in <dw1000/dw1000.h>.
 *
 * Every field checked here indexes a tuning table, so a bad value is an
 * out of range read and not merely a wrong setting: a channel of 0 or 6
 * makes channel_table_mapping[] yield -1, and channel_tunning[-1] and
 * manual_tx_power[-1] are then read out of bounds.
 *
 * It is a function, and not DW1000_ASSERT inside dw1000_configure():
 * that maps to assert() / __ASSERT / osalDbgAssert on four of the five
 * ports, and vanishes under NDEBUG, without CONFIG_ASSERT, or without
 * CH_DBG_ENABLE_ASSERTS: exactly the builds that ship.
 *
 */
bool dw1000_radio_is_valid(dw1000_radio_t radio) {
    if (radio == NULL)
	return false;

    /* Values must be in range, each one is a table index
     */
    switch (radio->bitrate) {
    case DW1000_BITRATE_110KBPS:
    case DW1000_BITRATE_850KBPS:
    case DW1000_BITRATE_6800KBPS:
	break;
    default:
	return false;
    }

    switch (radio->channel) {
    case 1: case 2: case 3: case 4: case 5: case 7:
	break;
    default:                    // 0, 6, and anything above 7
	return false;
    }

    switch (radio->rx_pac) {
    case DW1000_PAC8:  case DW1000_PAC16:
    case DW1000_PAC32: case DW1000_PAC64:
	break;
    default:
	return false;
    }

    switch (radio->tx_plen) {
    case DW1000_PLEN_64:
    case DW1000_PLEN_1024:
    case DW1000_PLEN_4096:
#if DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH
    case DW1000_PLEN_128:
    case DW1000_PLEN_256:
    case DW1000_PLEN_512:
    case DW1000_PLEN_1536:
    case DW1000_PLEN_2048:
#endif
	break;
    default:
	return false;
    }

    if ((radio->tx_pcode < 1) || (radio->tx_pcode > 24) ||
	(radio->rx_pcode < 1) || (radio->rx_pcode > 24))
	return false;

    /* Values must be supported by the DW1000
     *  (4MHz PRF is accepted by the API but not by the receiver)
     */
    // UM §10.5: preamble codes 1..8 go with 16MHz PRF, 9..24 with 64MHz
    switch (radio->prf) {
    case DW1000_PRF_16MHZ:
	if ((radio->tx_pcode > 8) || (radio->rx_pcode > 8))
	    return false;
	break;
    case DW1000_PRF_64MHZ:
	if ((radio->tx_pcode < 9) || (radio->rx_pcode < 9))
	    return false;
	break;
    case DW1000_PRF_4MHZ:
	// FALLTHROUGH
    default:
	return false;
    }

    // radio->proprietary.sfd is a one bit field, it cannot be out of range

    // UM Table 32: the bit rate and the preamble length must have a
    // DRX_TUNE1b row (_dw1000_drx_tune1b())
    if (_dw1000_drx_tune1b(radio) == 0)
	return false;

    return true;
}


/* The PHY header and the data are BPM/BPSK at a bit time that is a whole
 * number of 499.2 MHz chips, 128 device clock ticks each (UM 2.12 §10.2):
 * 64 chips a bit at 6.8 Mbps, 512 at 850 kbps, 4096 at 110 kbps, the
 * quoted rates being 0.87 of these to allow for the Reed-Solomon code.
 * The header goes at the 850 kbps coding for both of the faster rates
 * (UM §4.1.4, "just less than 980 kbps") and at the 110 kbps coding for
 * that rate. The data carries the code's parity, 48 bits for every block
 * of up to 330 data bits (RS6(63,55): 55 information and 8 parity
 * symbols of six bits).
 */
#define _DW1000_CHIP_TICKS      (DW1000_TIME_CLOCK_HZ / 499200000ull)
#define _DW1000_PHR_BITS        21
#define _DW1000_RS_BLOCK_BITS   330
#define _DW1000_RS_PARITY_BITS  48

uint64_t dw1000_tx_get_frame_airtime(dw1000_t *dw, size_t length) {
    uint64_t phr_chips, data_chips;

    switch (dw->radio.bitrate) {
    case DW1000_BITRATE_110KBPS:  phr_chips = 4096; data_chips = 4096; break;
    case DW1000_BITRATE_850KBPS:  phr_chips =  512; data_chips =  512; break;
    case DW1000_BITRATE_6800KBPS: phr_chips =  512; data_chips =   64; break;
    default:
	// dw1000_configure() refuses any other
	DW1000_ASSERT(0, "configured bit rate is one of the three");
	return UINT32_MAX;
    }

    const uint64_t bits   = (uint64_t)length * 8;
    const uint64_t blocks = (bits + _DW1000_RS_BLOCK_BITS - 1)
			  / _DW1000_RS_BLOCK_BITS;
    const uint64_t coded  = bits + blocks * _DW1000_RS_PARITY_BITS;
    const uint64_t ticks  = (uint64_t)dw->tx_ton +
	(_DW1000_PHR_BITS * phr_chips + coded * data_chips) * _DW1000_CHIP_TICKS;

    return ticks;
}


int dw1000_configure(dw1000_t *dw, dw1000_radio_t radio) {
    /* Guard against out of range and unsupported values.
     * Checked in every build: on failure nothing is written to the chip
     * and dw->radio is left alone, so the driver keeps whatever
     * configuration it already had.
     */
    if (! dw1000_radio_is_valid(radio))
	return -1;

    /* Configure SYS_CFG
     */
    // Use driver reference value
    uint32_t sys_cfg = dw->reg.sys_cfg;

    // Using Long Frames mode (ie: proprietary PHR mode)
    sys_cfg &= ~DW1000_MSK_SYS_CFG_PHR_MODE;
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
    if (radio->proprietary.long_frames) {
	sys_cfg |=
	    DW1000_VAL_SYS_CFG_PHR_MODE_EXT << DW1000_SFT_SYS_CFG_PHR_MODE;
    }
#endif
    
    // UM §4.1.3: SFD detection
    // Bitrate at 110Kb/s need RXM110K flag (this will set the SFD length)
    // In the standard, the SFD is 64 symbols long for 110Kb/s,
    // and 8 symbols for other bitrate (8500Kb/s, 6.8Mb/s)
    sys_cfg &= ~DW1000_FLG_SYS_CFG_RXM110K;
    if (radio->bitrate == DW1000_BITRATE_110KBPS)
        sys_cfg |=  DW1000_FLG_SYS_CFG_RXM110K;


    /* Configure CHAN CTRL (UM §7.2.32)
     */
    // Same channel is used for TX/RX
    // Deal with proprietary decawave SFD
    //  The DWSFD will trigger reading of USR_SFD#SFD_LENGTH
    const uint32_t chan_ctrl =
	// Channel
	((uint32_t)radio->channel  << DW1000_SFT_CHAN_CTRL_TX_CHAN ) |
	((uint32_t)radio->channel  << DW1000_SFT_CHAN_CTRL_RX_CHAN ) |
	// PRF
	((uint32_t)radio->prf      << DW1000_SFT_CHAN_CTRL_RXPRF   ) |
#if DW1000_WITH_PROPRIETARY_SFD
	// SFD
	//   UM 2.15 §7.2.32 states that DWSFD takes precedence and that
	//   TNSSFD/RNSSFD are then ignored, so setting DWSFD alone is
	//   enough. Both Decawave drivers (deca_device.c dwt_configure(),
	//   uwb-dw1000 dw1000_mac_config()) set the three together; do the
	//   same, so that a reader comparing the drivers has one less
	//   difference to account for.
	((uint32_t)radio->proprietary.sfd << DW1000_SFT_CHAN_CTRL_DWSFD ) |
	((uint32_t)radio->proprietary.sfd << DW1000_SFT_CHAN_CTRL_TNSSFD) |
	((uint32_t)radio->proprietary.sfd << DW1000_SFT_CHAN_CTRL_RNSSFD) |
#endif
	// Preamble code (TX/RX)
	((uint32_t)radio->tx_pcode << DW1000_SFT_CHAN_CTRL_TX_PCODE) |
	((uint32_t)radio->rx_pcode << DW1000_SFT_CHAN_CTRL_RX_PCODE) ;
    

    /* Configure TX FCTRL (UM §7.2.10)
     */
    // UM §7.2.10
    // Below is shorted to 4 bytes out of 5 (byte 5 is delay)
    // Set up TX Preamble Size, PRF and Bit Rate
    // NOTE: tx_plen value is encoding TXPSR and PE
    const uint32_t tx_fctrl =
	(radio->tx_plen << DW1000_SFT_TX_FCTRL_PLEN ) |
	(radio->prf     << DW1000_SFT_TX_FCTRL_TXPRF) |
	(radio->bitrate << DW1000_SFT_TX_FCTRL_TXBR ) ;


    /* Save radio and some register settings to driver memory
     */
    dw->radio        = *radio;   
    dw->reg.tx_fctrl = tx_fctrl;
    dw->reg.sys_cfg  = sys_cfg;


    /* Apply
     */
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG,  DW1000_OFF_NONE, sys_cfg  );
    _dw1000_reg_write32(dw, DW1000_REG_CHAN_CTRL,DW1000_OFF_NONE, chan_ctrl);
    _dw1000_reg_write32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE, tx_fctrl );

    
    /* Perform radio tuning...
     */
    _dw1000_radio_tuning(dw);

    /* The tuning ends on a TRXOFF, which takes a listening receiver
     * down and cancels a pending send, raising no event for either: no
     * pass is due to bring back a receiver the host wants (rx_keep_on,
     * or a start recorded over the send cancelled), so it is brought
     * back here. Nothing without one wanted, as at the first
     * configuration. */
    _dw1000_rx_restore(dw, false);

    return 0;
}


// System
//----------------------------------------------------------------------

bool dw1000_read_temp_vbat(dw1000_t *dw, int16_t *temp, uint16_t *vbat) {
    // Refused while a send waits for DX_TIME or is on the air, a case
    // never measured and not worth a send's risk. A refusal, not an
    // assertion: a dropped send stays pending until sighted, and a host
    // reading then is not in error
    if (_dw1000_tx_pending(dw))
	return false;
    DW1000_SPI_ERROR_CLEAR(dw->config->spi);

    // Refused while the receiver is up (PMSC_STATE RX or RX WAIT, one
    // SYS_STATE read): the read then gives VBAT some 400 to 650 mV low
    // and the temperature 1.7 to 3.4 °C high, the chip's offset rather
    // than the die's or the supply's (DW1000.md). A failed SYS_STATE
    // read goes on to the read, which the transfer check below refuses
    const uint32_t pmsc =
	(_dw1000_reg_read32(dw, DW1000_REG_SYS_STATE, DW1000_OFF_NONE) &
	 DW1000_MSK_SYS_STATE_PMSC_STATE) >> DW1000_SFT_SYS_STATE_PMSC_STATE;
    if ((pmsc == DW1000_VAL_SYS_STATE_PMSC_RX) ||
	(pmsc == DW1000_VAL_SYS_STATE_PMSC_RX_WAIT))
	return false;

    // From official deca_device.c (undocummented, part of RF_RES2)
    //   These writes should be single writes and in sequence
    // Enable TLD Bias
    _dw1000_reg_write8(dw, DW1000_REG_RF_CONF, 0x11, 0x80);
    // Enable TLD Bias and ADC Bias
    _dw1000_reg_write8(dw, DW1000_REG_RF_CONF, 0x12, 0x0A);
    // Enable Outputs (only after Biases are up and running)
    _dw1000_reg_write8(dw, DW1000_REG_RF_CONF, 0x12, 0x0F);

    // Mark as read
    _dw1000_reg_write16(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_SARC, 0);
    // Enable reading of new value
    _dw1000_reg_write16(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_SARC,
			DW1000_FLG_TC_SARC_SAR_CTRL);

    // UM 7.2.43.1: TC_SARC
    //   The enable should set for a minimum of 2.5 μs to allow the SAR
    //   time to complete its reading.
    _dw1000_delay_usec(4); // Be large using 4µs instead of 2.5µs

    // Reading voltage and temperature at once
    uint8_t tempvbat[2];
    _dw1000_reg_read(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_SARL,
		     &tempvbat, sizeof(tempvbat));

    // Mark as read, terminate SAR
    _dw1000_reg_write16(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_SARC, 0);

    // A transfer the port reports failed (DW1000_SPI_ERROR), whichever:
    // a write lost before the read leaves a reading that looks sound.
    // Both octets 0x00 is what the port returns for a failed read (the
    // OSAL contract), both 0xFF a bus returning all ones: either would
    // read as an ordinary temperature and voltage
    if (DW1000_SPI_ERROR(dw->config->spi))
	return false;
    if ((tempvbat[0] == tempvbat[1]) &&
	((tempvbat[0] == 0x00) || (tempvbat[0] == 0xFF)))
	return false;

    // UM §7.2.43.2: TC_SARL
    if (temp) *temp = 2300 + ((tempvbat[1] - dw->ref_temp_23) * 114);
    if (vbat) *vbat = 3300 + ((tempvbat[0] - dw->ref_vbat_33) * 1000) / 173;
    return true;
}


void dw1000_leds_blink(dw1000_t *dw, uint8_t leds) {
    const uint32_t pmsc_ledc =
	_dw1000_reg_read32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_LEDC);
    const uint32_t mask = DW1000_MSK_PMSC_LEDC_BLNKNOW &
	(leds << DW1000_SFT_PMSC_LEDC_BLNKNOW);

    _dw1000_reg_write32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_LEDC,
		       pmsc_ledc |  mask);
    _dw1000_reg_write32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_LEDC,
		       pmsc_ledc & ~mask);
}


// Reception (RX): the frame read out
//----------------------------------------------------------------------

inline
void dw1000_rx_read_frame_data(dw1000_t *dw,
			       uint8_t *data, size_t length, size_t offset) {
    // Protect device from overreading the buffer
    //  (Computed without overflow to avoid bypassing the clamp)
    if (offset >= 1024)
	return;
    if (length > 1024 - offset)
	length = 1024 - offset;

    // Read data
    _dw1000_reg_read(dw, DW1000_REG_RX_BUFFER, offset, data, length);
}


void dw1000_rx_get_info(dw1000_t *dw, dw1000_rxinfo_t *rxinfo) {
    // First path index (UM §7.2.23)
    rxinfo->first_path =
	_dw1000_reg_read16(dw, DW1000_REG_RX_TIME, DW1000_OFF_RX_TIME_FP_INDEX);

    // Standard deviation of noise (UM §7.2.20)
    rxinfo->std_noise =
	_dw1000_reg_read16(dw, DW1000_REG_RX_FQUAL, DW1000_OFF_RX_FQUAL_STD_NOISE);

    // LDE threshold (UM §7.2.47.1)
    rxinfo->max_noise = dw1000_rx_get_lde_threshold(dw);
}


uint16_t dw1000_rx_get_lde_threshold(dw1000_t *dw) {
    // Not part of the double buffered swinging set of UM table 7: in
    // double buffered mode the receiver is re-enabled before the
    // callback runs, so the live register may already hold the next
    // frame's LDE result. Use the value sampled for this frame, as
    // _dw1000_rx_get_pacc_count() does for DRX_RXPACC_NOSAT.
    return dw->config->dblbuff
	? dw->lde_thresh
	: _dw1000_reg_read16(dw, DW1000_REG_LDE_IF, DW1000_OFF_LDE_THRESH);
}


void dw1000_rx_get_diagnostics(dw1000_t *dw, dw1000_rxdiag_t *diag) {
    // The registers dw1000_rx_get_power_estimate() reads, read as it
    // does, and left raw
    diag->rxpacc       = _dw1000_rx_read_rxpacc(dw);
    diag->rxpacc_nosat = _dw1000_rx_read_rxpacc_nosat(dw);

    // UM §7.2.23: Receive Time Stamp
    diag->fp_index =
	_dw1000_reg_read16(dw, DW1000_REG_RX_TIME, DW1000_OFF_RX_TIME_FP_INDEX);
    diag->fp_ampl1 =
	_dw1000_reg_read16(dw, DW1000_REG_RX_TIME, DW1000_OFF_RX_TIME_FP_AMPL1);

    // UM §7.2.20: RX Frame Quality Information
    diag->std_noise =
	_dw1000_reg_read16(dw, DW1000_REG_RX_FQUAL, DW1000_OFF_RX_FQUAL_STD_NOISE);
    diag->fp_ampl2  =
	_dw1000_reg_read16(dw, DW1000_REG_RX_FQUAL, DW1000_OFF_RX_FQUAL_FP_AMPL2);
    diag->fp_ampl3  =
	_dw1000_reg_read16(dw, DW1000_REG_RX_FQUAL, DW1000_OFF_RX_FQUAL_FP_AMPL3);
    diag->cir_pwr   =
	_dw1000_reg_read16(dw, DW1000_REG_RX_FQUAL, DW1000_OFF_RX_FQUAL_CIR_PWR);
}


void dw1000_rx_get_time_tracking(dw1000_t *dw,
				 int32_t *offset, uint32_t *interval) {
    // UM §7.2.21: Receiver Time Tracking Interval
    if (interval) {
	*interval =
	    _dw1000_reg_read32(dw, DW1000_REG_RX_TTCKI, DW1000_OFF_NONE);
    }

    // UM §7.2.22: Receiver Time Tracking Offset. Positive when the local
    // clock runs fast, whatever the worked example there says (DW1000.md).
    if (offset) {
	// Sign extending see:
	//   http://graphics.stanford.edu/~seander/bithacks.html#FixedSignExtend
	//
	//   unsigned b; // number of bits representing the number in x
	//   int x;      // sign extend this b-bit number to r
	//   int r;      // resulting sign-extended number
	//   int const m = 1U << (b - 1); 
	//
	//   x = x & ((1U << b) - 1); 
	//   r = (x ^ m) - m;
	//
	int32_t x =
	    _dw1000_reg_read32(dw, DW1000_REG_RX_TTCKO, DW1000_OFF_NONE) &
	       DW1000_MSK_RX_TTCKO_RXTOFS;
	const int32_t m = 1U << (DW1000_LEN_RX_TTCKO_RXTOFS-1);
	*offset = (x ^ m) - m;
    }
}


int32_t dw1000_rx_get_carrier_integrator(dw1000_t *dw) {
    // Not in the swinging set (UM table 7): in double buffered mode the
    // live register may already describe the next frame, so use the
    // value dw1000_process_events() sampled for this one.
    return dw->config->dblbuff ? dw->car_int : _dw1000_rx_read_car_int(dw);
}


double dw1000_rx_get_carrier_drift(dw1000_t *dw) {
    // UM §7.2.40.11:
    //   Foffset = Cint * 2^-17 / (2 * Nsamples / Fs)    in Hz
    //   ppm     = -1e6 * Foffset / Fc
    // with Fs = 998.4 MHz, Nsamples 8192 at 110 kbps and 1024 otherwise,
    // and Fc the channel's centre frequency (UM §10.5, table 61).
    // Table 35 tabulates the product for channels 2, 3 and 5: on
    // channel 5 at 6.8 Mbps, -0.5731e-3 ppm per step.
    //
    // The minus sign is the manual's. With it, a positive result means
    // the transmitter runs fast, as dw1000_rx_get_clock_drift() has it:
    // the integrator is positive when the local clock runs faster
    // (deca_device.c says so, and the probe's timestamps agree, both
    // ways round: DW1000.md).
    // With RXAUTR, double buffered, the chip clears the integrator
    // before a host can read it: 0 on 220 frames of 220, against
    // readings with the bit clear (DW1000.md). A 0 would read as "no
    // offset", so say there is none. Single buffered, RXAUTR re-enables
    // after a failure only (UM §7.2.6), so a good frame's integrator
    // stands until the host re-enables.
    if (dw->config->rxauto && dw->config->dblbuff)
	return NAN;
    // Reported with both buffers held, the frame's integrator is lost
    // (_dw1000_rx_sample_live()): 0 would read as "no offset"
    if (dw->config->dblbuff && dw->rx_live_lost)
	return NAN;

    double fc;
    switch (dw->radio.channel) {
    case 1:  fc = 3494.4e6; break;
    case 2:
    case 4:  fc = 3993.6e6; break;
    case 3:  fc = 4492.8e6; break;
    case 5:
    case 7:  fc = 6489.6e6; break;
    default: return 0.0;    // unreachable: dw1000_configure() refused it
    }
    const double fs       = 998.4e6;
    const double nsamples =
	(dw->radio.bitrate == DW1000_BITRATE_110KBPS) ? 8192.0 : 1024.0;
    const double foffset  =
	(double)dw1000_rx_get_carrier_integrator(dw) / 131072.0
	/ (2.0 * nsamples / fs);
    return -foffset / fc;
}


void dw1000_rx_get_power_estimate(dw1000_t *dw,
				  double *signal, double *firstpath) {
    // PRF of 4MHZ is unsupported by DW1000
    DW1000_ASSERT((dw->radio.prf == DW1000_PRF_16MHZ) ||
		  (dw->radio.prf == DW1000_PRF_64MHZ),
		  "unsupported PRF value");

    // UM §4.7.1/§4.7.2: "A = is the constant 113.77 for a PRF of 16 MHz,
    // or, the constant 121.74 for a PRF of 64 MHz" (unchanged in UM 2.05,
    // 2.09 and 2.15).
    //  PRF     4   16        64
    //  A       -   113.77    121.74
    double N  = (double) _dw1000_rx_get_pacc_count(dw);
    double A  = dw->radio.prf == DW1000_PRF_16MHZ ? 113.77 : 121.74;

    // Reported with both buffers held, the frame's DRX_RXPACC_NOSAT is
    // lost (_dw1000_rx_sample_live()), and with it whether N takes the
    // SFD adjustment: no usable estimate either. So under RXAUTR, double
    // buffered, on every frame: the chip's re-enable clears the register
    // (DW1000.md), and assuming no saturation would rest on what the
    // manual leaves unsaid.
    if (dw->config->dblbuff && (dw->rx_live_lost || dw->config->rxauto))
	N = 0.0;

    // N divides both estimates below. The SFD adjustment in
    // _dw1000_rx_get_pacc_count() can legitimately leave it at 0, and so
    // can a failed SPI read (the OSAL contract zeroes the buffer). 0 here
    // would yield +inf / NaN, which is worse than an obvious sentinel:
    // every comparison against NaN is false, so dw1000_rx_power_correction()
    // would hand it straight back and the caller would see it as a reading.
    if (N < 1.0) {
	if (signal)    *signal    = -INFINITY;
	if (firstpath) *firstpath = -INFINITY;
	return;
    }

    // Firstpath power
    if (firstpath) {
        // UM §7.2.23: Receive Time Stamp
	// UM §7.2.20: RX Frame Quality Information
	double F1 = (double) _dw1000_reg_read16(dw,
			DW1000_REG_RX_TIME,  DW1000_OFF_RX_TIME_FP_AMPL1);
	double F2 = (double) _dw1000_reg_read16(dw,
			DW1000_REG_RX_FQUAL, DW1000_OFF_RX_FQUAL_FP_AMPL2);
	double F3 = (double) _dw1000_reg_read16(dw,
			DW1000_REG_RX_FQUAL, DW1000_OFF_RX_FQUAL_FP_AMPL3);
	*firstpath= 10.0 * log10((F1*F1 + F2*F2 + F3*F3) / (N*N)) - A;
    }

    // Signal power
    if (signal) {
	double C  = (double) _dw1000_reg_read16(dw,DW1000_REG_RX_FQUAL,
						   DW1000_OFF_RX_FQUAL_CIR_PWR);
	*signal   = 10.0 * log10((C * 131072.0) / (N * N)) - A;
    }
}


double dw1000_rx_power_correction(dw1000_t *dw, double p) {
    // UM §4.7: [Figure 22]: Estimated RX level versus actual RX level
    switch (dw->radio.prf) {
    case DW1000_PRF_16MHZ:
	// Approximated by segment:
	// Estimated: -105 / -88 / -81
	// Real     : -105 / -88 / -65
	if (p > -88) p += (p + 88) * 2.2857;
	break;
	
    case DW1000_PRF_64MHZ:
	// Approximated by segment:
	// Estimated: -105 / -88 / -81 / -79
	// Real     : -105 / -88 / -78 / -66.5
	if (p > -88) p += (p + 88) * 0.42857;
	if (p > -78) p += (p + 78) * 3.0;
	break;

    case DW1000_PRF_4MHZ:
	// PRF of 4MHZ is unsupported by DW1000
	// FALLTHROUGH
    default:
	DW1000_ASSERT(0, "unsupported PRF value");
	break;
    }

    // XXX: is it better or worst to trim it?
    if (p > -60)
	p = -60;

    return p;
}


#if DW1000_WITH_EVENT_COUNTERS
/*===========================================================================*/
/* Event counters                                                            */
/*===========================================================================*/

void dw1000_event_counters_start(dw1000_t *dw) {
    // UM §7.2.48.1: the bits are self-clearing and the register takes a
    // two-byte minimum write, "if a one-byte write is made to this
    // register, the bits will not clear as expected".
    _dw1000_reg_write16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_CTRL,
			DW1000_FLG_EVC_CTRL_EVC_EN);
}


void dw1000_event_counters_clear(dw1000_t *dw) {
    // UM §7.2.48.1 prescribes the order: EVC_CLR does nothing while
    // EVC_EN stands, so 0x02 stops the counters and zeroes them, then
    // 0x01 starts them again. There is no third state; counting cannot
    // be turned off once it has been turned on, only cleared.
    _dw1000_reg_write16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_CTRL,
			DW1000_FLG_EVC_CTRL_EVC_CLR);
    _dw1000_reg_write16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_CTRL,
			DW1000_FLG_EVC_CTRL_EVC_EN);
}


void dw1000_event_counters_read(dw1000_t *dw, dw1000_event_counters_t *evc) {
    DW1000_ASSERT(evc, "no event counter structure");

    // The twelve counters run contiguously from EVC_PHE to EVC_TPW, so
    // one transaction takes the lot and all twelve agree on when they
    // were sampled. Each is a 12-bit value in a little endian 16-bit
    // field (UM §7.2.48), read-only, and not cleared by being read.
    uint8_t buf[DW1000_OFF_EVC_TPW + 2 - DW1000_OFF_EVC_PHE];
    _dw1000_reg_read(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_PHE,
		     buf, sizeof(buf));

    uint16_t *out[] = {
	&evc->phe,  &evc->rse,  &evc->fcg, &evc->fce,
	&evc->ffr,  &evc->ovr,  &evc->sto, &evc->pto,
	&evc->fwto, &evc->txfs, &evc->hpw, &evc->tpw,
    };

    for (size_t i = 0 ; i < (sizeof(out) / sizeof(out[0])) ; i++) {
	uint16_t v = (uint16_t)buf[2*i] | ((uint16_t)buf[2*i + 1] << 8);
	*out[i] = v & DW1000_MSK_EVC_COUNT;
    }
}
#endif



#if DW1000_WITH_ACCUMULATOR
/*===========================================================================*/
/* Accumulator (CIR)                                                         */
/*===========================================================================*/

size_t dw1000_rx_read_accumulator(dw1000_t *dw, uint16_t index,
				  uint8_t *data, size_t size) {
    DW1000_ASSERT(data, "no accumulator buffer");

    // One octet of every transaction is spent on the dummy below, so a
    // one byte buffer carries no sample at all.
    if ((size < 2) || (index >= DW1000_LEN_ACC_MEM))
	return 0;

    // Never read past the end of the accumulator, and never write past
    // the end of the caller's buffer: the shorter of the two wins.
    size_t avail = (size_t)DW1000_LEN_ACC_MEM - index;
    if ((size - 1) > avail)
	size = avail + 1;

    // UM §7.2.38 leaves the accumulator readable only while its memory
    // is clocked, which the sequencer does not arrange on its own.
    _dw1000_clocks(dw, DW1000_CLOCK_ACC_READ);
    _dw1000_reg_read(dw, DW1000_REG_ACC_MEM, index, data, size);
    _dw1000_clocks(dw, DW1000_CLOCK_ACC_DONE);

    // UM §7.2.38: "Because of an internal memory access delay when
    // reading the accumulator the first octet output is a dummy octet
    // that should be discarded. This is true no matter what sub-index
    // the read begins at." Dropped here rather than left to the caller,
    // so that data[0] is the octet at `index` and the buffer is indexed
    // the way the accumulator is. deca_device.c leaves it in place and
    // documents the off-by-one into its callers instead.
    memmove(data, data + 1, size - 1);

    return size - 1;
}
#endif



#if DW1000_WITH_TEMP_COMPENSATION
/*===========================================================================*/
/* Temperature corrections                                                   */
/*===========================================================================*/

/* Transmit power droops as the die warms, near enough linearly. APS023
 * Part 2 §5.3 gives the slope, from testing over a number of parts:
 * 0.035 dB/°C on channel 2 and 0.065 dB/°C on channel 5. No figure is
 * published for any other channel, and none is invented here.
 *
 * Held as half-dB steps per hundredth of a degree, scaled by 10000, so
 * that the correction is integer throughout: 0.035 dB/°C is 0.07 half-dB
 * per °C is 7/10000 half-dB per 1/100 °C. The unit is that of
 * dw1000_read_temp_vbat(), so the difference of two of its readings is
 * this function's argument unconverted.
 */
#define DW1000_TEMP_COMP_05DB_CH2                 7
#define DW1000_TEMP_COMP_05DB_CH5                13
#define DW1000_TEMP_COMP_SCALE                10000

/* UM §7.2.31.1: the gain control range is 30.5 dB, which is 61 half-dB
 * steps, of 6 coarse (DA) steps of 2.5 dB and 31 fine (mixer) steps of
 * 0.5 dB. */
#define DW1000_TX_POWER_05DB_MAX                 61


/**
 * @internal
 * @brief Whether a transmit power octet turns the output off
 *
 * @details UM §7.2.31.1: a coarse field of 111 is the output off, not a
 *          seventh gain step; (6 - coarse) would wrap on it.
 */
static inline
bool _dw1000_tx_power_octet_is_off(uint8_t octet) {
    return ((octet >> 5) & 0x07) == 0x07;
}


/**
 * @internal
 * @brief One transmit power octet, as a level in half-dB steps
 *
 * @details UM §7.2.31.1 (figure 26): bits 7:5 carry the coarse gain as
 *          (6 - coarse) and bits 4:0 the fine gain. The same encoding
 *          _dw1000_radio_tuning() builds and dw1000_tx_power_to_05db()
 *          reads, spelt once more here because this works octet by
 *          octet where that takes the register's word. An octet that
 *          turns the output off has no level and is not passed here
 *          (_dw1000_tx_power_octet_is_off()).
 */
static inline
uint8_t _dw1000_tx_power_octet_to_05db(uint8_t octet) {
    uint8_t coarse = 6 - ((octet >> 5) & 0x07);
    uint8_t fine   = octet & 0x1F;
    uint8_t level  = coarse * 5 + fine;

    return level > DW1000_TX_POWER_05DB_MAX
	       ? DW1000_TX_POWER_05DB_MAX : level;
}


/**
 * @internal
 * @brief A level in half-dB steps, as a transmit power octet
 *
 * @details The coarse steps are taken before the remainder goes to the
 *          fine ones: UM §7.2.31.1 asks for the coarse gain to be
 *          adjusted first, for the best spectral shape.
 */
static inline
uint8_t _dw1000_tx_power_05db_to_octet(uint8_t level) {
    if (level > DW1000_TX_POWER_05DB_MAX)
	level = DW1000_TX_POWER_05DB_MAX;

    uint8_t coarse = level / 5;
    if (coarse > 6)
	coarse = 6;
    uint8_t fine   = level - coarse * 5;

    return (uint8_t)(((6 - coarse) << 5) | fine);
}


uint32_t dw1000_tx_power_temp_correction(dw1000_t *dw, uint32_t txpower,
					 int16_t delta_temp) {
    int32_t slope;

    switch (dw->radio.channel) {
    case 2:  slope = DW1000_TEMP_COMP_05DB_CH2; break;
    case 5:  slope = DW1000_TEMP_COMP_05DB_CH5; break;
    // No published slope for the others: hand back the reference rather
    // than guess at one.
    default: return txpower;
    }

    /* APS023 Part 2 §5.3 step 2: the temperature difference against the
     * channel's slope gives the power difference. Rounded to nearest and
     * away from zero, so that warming and cooling by the same amount
     * undo one another rather than both losing half a step.
     */
    int32_t num = (int32_t)delta_temp * slope;
    int32_t adj = (num >= 0)
	        ? (num + DW1000_TEMP_COMP_SCALE / 2) / DW1000_TEMP_COMP_SCALE
	        : (num - DW1000_TEMP_COMP_SCALE / 2) / DW1000_TEMP_COMP_SCALE;

    if (adj == 0)
	return txpower;

    /* Step 3: the difference applied to the reference setting. UM §7.2.31
     * has the register as "four octets each of which specifies a separate
     * transmit power setting", so each is moved on its own. An octet
     * whose coarse field is 111 is the output off and stays so: read as
     * a gain it would come back on near the top of the range. An octet
     * of 0x00 is not off but the 15 dB coarse setting, moved like any
     * other.
     */
    uint32_t out = 0;
    for (int i = 0 ; i < 4 ; i++) {
	uint8_t octet = (txpower >> (i * 8)) & 0xFF;

	if (! _dw1000_tx_power_octet_is_off(octet)) {
	    int32_t level =
		(int32_t)_dw1000_tx_power_octet_to_05db(octet) + adj;

	    // Clamped, not wrapped: the range is the part's, and a level
	    // outside it is a request for the nearest one inside.
	    if (level < 0)
		level = 0;
	    if (level > DW1000_TX_POWER_05DB_MAX)
		level = DW1000_TX_POWER_05DB_MAX;

	    octet = _dw1000_tx_power_05db_to_octet((uint8_t)level);
	}

	out |= ((uint32_t)octet) << (i * 8);
    }

    return out;
}




void dw1000_tx_set_power(dw1000_t *dw, uint32_t txpower) {
    dw->tx_power = txpower;
    _dw1000_reg_write32(dw, DW1000_REG_TX_POWER, DW1000_OFF_NONE, txpower);
}


/**
 * @internal
 * @brief Take the pulse generator out of the sequencer's hands
 *
 * @details The calibration below runs with the packet sequencer off and
 *          the analog blocks it would have driven held on by hand. Both
 *          calibration entry points save what they change and put it
 *          back, so the transceiver is as they found it; both therefore
 *          require it to have been idle to begin with.
 */
struct _pg_cal_saved {
    uint8_t  pmsc0;
    uint16_t pmsc1;
    uint32_t rf_conf;
    uint8_t  pgdelay;   // every trial writes it, and it sets the bandwidth
    uint8_t  pg_ctrl;   // every trial leaves CALSTART and TMEAS in it
};

static
void _dw1000_pg_cal_enter(dw1000_t *dw, struct _pg_cal_saved *saved) {
    saved->pmsc0   = _dw1000_reg_read8 (dw, DW1000_REG_PMSC,
					DW1000_OFF_PMSC_CTRL0);
    saved->pmsc1   = _dw1000_reg_read16(dw, DW1000_REG_PMSC,
					DW1000_OFF_PMSC_CTRL1);
    saved->rf_conf = _dw1000_reg_read32(dw, DW1000_REG_RF_CONF,
					DW1000_OFF_RF_CONF);
    saved->pgdelay = _dw1000_reg_read8 (dw, DW1000_REG_TX_CAL,
					DW1000_OFF_TC_PGDELAY);
    saved->pg_ctrl = _dw1000_reg_read8 (dw, DW1000_REG_TX_CAL,
					DW1000_OFF_TC_PG_CTRL);

    // APS023 Part 2 §4.2 gives these four writes exactly: 0x01 to
    // PMSC_CTRL0, 0x0000 to PMSC_CTRL1, 0x001FA700 to RF_CONF, 0x22 to
    // PMSC_CTRL0. Crystal first, so the sequencer stops from a known
    // clock.
    _dw1000_clocks(dw, DW1000_CLOCK_SYS_XTI);

    // UM §7.2.50.2: writing 0 to PKTSEQ hands the analog RF subsystems
    // back from the PMSC. Restored from the saved word, not from the
    // 0xE7 the manual gives for enabling, so that nothing else in the
    // register is disturbed.
    _dw1000_reg_write16(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL1, 0x0000);

    // With the sequencer off, the LDOs and the pulse generator have to
    // be held on explicitly (UM §7.2.41.1).
    _dw1000_reg_write32(dw, DW1000_REG_RF_CONF, DW1000_OFF_RF_CONF,
			DW1000_MSK_RF_CONF_TXPOW |
			DW1000_MSK_RF_CONF_PGMIXBIASEN);

    // System and transmit clocks on the 125MHz PLL, which is what the
    // counter below is clocked from.
    _dw1000_clocks(dw, DW1000_CLOCK_TX_CONTINOUSFRAME);
}


/**
 * @internal
 * @brief Give it back, exactly as it was
 */
static
void _dw1000_pg_cal_leave(dw1000_t *dw, const struct _pg_cal_saved *saved) {
    // The calibration registers first, while the clocks the trials ran
    // on are still up; a TC_PGDELAY left at the last trial would
    // transmit with a bandwidth nobody configured.
    _dw1000_reg_write8 (dw, DW1000_REG_TX_CAL,  DW1000_OFF_TC_PG_CTRL,
			saved->pg_ctrl);
    _dw1000_reg_write8 (dw, DW1000_REG_TX_CAL,  DW1000_OFF_TC_PGDELAY,
			saved->pgdelay);
    _dw1000_reg_write8 (dw, DW1000_REG_PMSC,    DW1000_OFF_PMSC_CTRL0,
			saved->pmsc0);
    _dw1000_reg_write16(dw, DW1000_REG_PMSC,    DW1000_OFF_PMSC_CTRL1,
			saved->pmsc1);
    _dw1000_reg_write32(dw, DW1000_REG_RF_CONF, DW1000_OFF_RF_CONF,
			saved->rf_conf);
}


/**
 * @internal
 * @brief One pulse generator calibration, returning its count
 */
static
uint16_t _dw1000_pg_measure(dw1000_t *dw, uint8_t pg_delay) {
    const uint8_t ctrl = DW1000_FLG_TC_PG_CTRL_DIR_CONV |
	                 DW1000_MSK_TC_PG_CTRL_TMEAS;

    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PGDELAY, pg_delay);
    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL, ctrl);
    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL,
		       ctrl | DW1000_FLG_TC_PG_CTRL_CALSTART);

    // The two writes are the app note's 0xBC then 0xBD (§4.2). CALSTART
    // clears itself when the measurement is done; §4.3 waits "~10us"
    // and deca_device.c a whole millisecond, so a hundred microseconds
    // sits an order of magnitude above the one and well under the other.
    _dw1000_delay_usec(100);

    return _dw1000_reg_read16(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_STATUS)
	& DW1000_MSK_TC_PG_STATUS_DELAY;
}


uint16_t dw1000_tx_get_pg_count(dw1000_t *dw, uint8_t pg_delay) {
    struct _pg_cal_saved saved;

    _dw1000_pg_cal_enter(dw, &saved);

    // Averaged over ten, as deca_device.c does, the count being noisy
    // enough that a single reading makes a poor reference.
    uint32_t sum = 0;
    for (int i = 0 ; i < 10 ; i++)
	sum += _dw1000_pg_measure(dw, pg_delay);

    _dw1000_pg_cal_leave(dw, &saved);

    return (uint16_t)(sum / 10);
}


uint8_t dw1000_tx_calibrate_pg_delay(dw1000_t *dw, uint16_t target_count) {
    struct _pg_cal_saved saved;

    _dw1000_pg_cal_enter(dw, &saved);

    // APS023 Part 2 §4.3: start PG_DELAY at 0x80 and walk down the bits,
    // keeping a bit set where the count read exceeds the reference and
    // clearing it where it falls short, while recording the delay whose
    // count came closest. Closest rather than last because the search can
    // step past the reference on its final move. The starting window of
    // 300 is deca_device.c's, not the app note's, and doubles as a
    // refusal: a part that never comes within it leaves best at zero.
    uint8_t  best      = 0;
    uint8_t  current   = 0x80;
    uint8_t  bit       = 0x80;
    int32_t  closest   = 300;

    for (int i = 0 ; i < 7 ; i++) {
	bit    >>= 1;
	current |= bit;

	uint16_t count = _dw1000_pg_measure(dw, current);

	int32_t delta = (int32_t)count - (int32_t)target_count;
	if (delta < 0)
	    delta = -delta;
	if (delta < closest) {
	    closest = delta;
	    best    = current;
	}

	// A count above the target means the bandwidth was low, which a
	// longer pulse generator delay raises.
	if (count > target_count) current |=  bit;
	else                      current &= ~bit;
    }

    _dw1000_pg_cal_leave(dw, &saved);

    return best;
}
#endif


#if DW1000_WITH_PROFILING_SPI
// SPI profile (DW1000_WITH_PROFILING_SPI)
//----------------------------------------------------------------------

uint8_t
_dw1000_spi_profile_open(dw1000_t *dw, uint8_t at)
{
    const uint8_t outer = dw->spi_at;

    dw->spi_tally[at - 1] = (dw1000_spi_tally_t){ 0 };
    if (at == DW1000_SPI_AT_PASS) {
	dw->spi_tally[DW1000_SPI_AT_RX_OK - 1] = (dw1000_spi_tally_t){ 0 };
	dw->spi_rx_frame = 0;
	dw->spi_rx_psdu  = 0;
	dw->spi_tx_done  = 0;
	dw->spi_tx_psdu  = 0;
    }
    dw->spi_at = at;
    dw->spi_timed = 1;
    return outer;
}

// Cycles to nanoseconds, saturating; exact below 2^64 / 10^9 cycles,
// which no frame comes near
static uint64_t
_dw1000_spi_profile_ns(uint64_t cycles)
{
    const uint64_t hz = _dw1000_cycles_hz();

    if (cycles > UINT64_MAX / 1000000000u)
	return UINT64_MAX;
    return (cycles * 1000000000u) / hz;
}

// One frame into @p p: @p all its transfers, @p cb those of them made
// inside rx_ok. Not once frames has reached UINT32_MAX: the path stops
// as a unit, so the ranks stay those of the buckets.
static void
_dw1000_spi_profile_add(dw1000_spi_path_t *p, const dw1000_spi_tally_t *all,
			const dw1000_spi_tally_t *cb, size_t psdu)
{
    if (p->frames == UINT32_MAX)
	return;

    const uint64_t ns    = _dw1000_spi_profile_ns(all->cycles);
    const uint64_t cb_ns = _dw1000_spi_profile_ns(cb->cycles);
    const uint32_t s     = (ns > UINT32_MAX) ? UINT32_MAX : (uint32_t)ns;
    const uint32_t len   = (psdu > UINT32_MAX) ? UINT32_MAX : (uint32_t)psdu;
    const uint64_t b     = ns >> DW1000_SPI_PROFILE_SHIFT;

    p->frames++;
    if (all->count < p->count_min) p->count_min = all->count;
    if (all->count > p->count_max) p->count_max = all->count;
    if (all->octets < p->octets_min) p->octets_min = all->octets;
    if (all->octets > p->octets_max) p->octets_max = all->octets;
    if (len < p->psdu_min) p->psdu_min = len;
    if (len > p->psdu_max) p->psdu_max = len;
    if (s > p->time_max) p->time_max = s;
    p->count     += all->count;
    p->octets    += all->octets;
    p->time      += ns;
    p->cb_count  += cb->count;
    p->cb_octets += cb->octets;
    p->cb_time   += cb_ns;
    if (b < DW1000_SPI_PROFILE_BUCKETS)
	p->bucket[b]++;
    else
	p->overflow++;
}

void
_dw1000_spi_profile_close_pass(dw1000_t *dw, uint8_t outer)
{
    static const dw1000_spi_tally_t none = { 0 };
    const dw1000_spi_tally_t *pass = &dw->spi_tally[DW1000_SPI_AT_PASS  - 1];
    const dw1000_spi_tally_t *cb   = &dw->spi_tally[DW1000_SPI_AT_RX_OK - 1];

    dw->spi_at = outer;
    dw->spi_timed = (outer != DW1000_SPI_AT_NONE);

    // A frame and a completion in one pass: an rx sample, completion
    // included
    if (dw->spi_rx_frame) {
	const dw1000_spi_tally_t all = {
	    .cycles = pass->cycles + cb->cycles,
	    .count  = pass->count  + cb->count,
	    .octets = pass->octets + cb->octets,
	};
	_dw1000_spi_profile_add(&dw->spi_profile.rx, &all, cb,
				dw->spi_rx_psdu);
    } else if (dw->spi_tx_done) {
	_dw1000_spi_profile_add(&dw->spi_profile.done, pass, &none,
				dw->spi_tx_psdu);
    } else if (dw->spi_profile.other_passes != UINT32_MAX) {
	dw->spi_profile.other_passes++;
    }
}

void
_dw1000_spi_profile_close_send(dw1000_t *dw, uint8_t outer,
			       bool sent, size_t psdu)
{
    static const dw1000_spi_tally_t none = { 0 };

    dw->spi_at = outer;
    dw->spi_timed = (outer != DW1000_SPI_AT_NONE);

    if (! sent) {
	if (dw->spi_profile.refused_sends != UINT32_MAX)
	    dw->spi_profile.refused_sends++;
	return;
    }
    _dw1000_spi_profile_add(&dw->spi_profile.tx,
			    &dw->spi_tally[DW1000_SPI_AT_SEND - 1], &none,
			    psdu);
}

// Nanoseconds to microseconds, rounded up
static unsigned long
_dw1000_spi_profile_us_ceil(uint64_t ns)
{
    return (unsigned long)(ns / 1000 + (ns % 1000 != 0));
}

// Nanoseconds to microseconds, rounded to the nearest
static unsigned long
_dw1000_spi_profile_us(uint64_t ns)
{
    return (unsigned long)(ns / 1000 + (ns % 1000 >= 500));
}

// The bucket holding the frame of the given rank (1 based), as its upper
// edge in microseconds, never above the exact max; the max itself when
// the rank lies in the overflow
static unsigned long
_dw1000_spi_profile_rank_us(const dw1000_spi_path_t *p, uint32_t rank)
{
    uint32_t seen = 0;

    for (size_t b = 0 ; b < DW1000_SPI_PROFILE_BUCKETS ; b++) {
	seen += p->bucket[b];
	if (seen >= rank) {
	    uint64_t edge = (uint64_t)(b + 1) << DW1000_SPI_PROFILE_SHIFT;
	    if (edge > p->time_max)
		edge = p->time_max;
	    return _dw1000_spi_profile_us_ceil(edge);
	}
    }
    return _dw1000_spi_profile_us_ceil(p->time_max);
}

// The line being written: straight into the caller's buffer, @p n
// counting what would have been written had it been large enough, as
// snprintf() counts. No piece goes through a buffer of its own, so the
// stack holds one vsnprintf() whatever the line's length.
typedef struct {
    char  *buf;
    size_t len;
    size_t n;
    bool   failed;
} _dw1000_spi_profile_out_t;

// The format strings are checked as snprintf()'s were, where the
// compiler can
#if defined(__GNUC__)
static void
_dw1000_spi_profile_put(_dw1000_spi_profile_out_t *out, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));
#endif

static void
_dw1000_spi_profile_put(_dw1000_spi_profile_out_t *out, const char *fmt, ...)
{
    const bool room = out->n < out->len;
    va_list    ap;

    va_start(ap, fmt);
    const int r = vsnprintf(room ? out->buf + out->n : NULL,
			    room ? out->len - out->n : 0, fmt, ap);
    va_end(ap);
    if (r < 0)
	out->failed = true;
    else
	out->n += (size_t)r;
}

// One path's part of the line. @p split adds the driver and callback
// parts of the sums.
static void
_dw1000_spi_profile_path(_dw1000_spi_profile_out_t *out, const char *name,
			 const dw1000_spi_path_t *p, bool split)
{
    const uint64_t range = (uint64_t)DW1000_SPI_PROFILE_BUCKETS
			   << DW1000_SPI_PROFILE_SHIFT;

    if (p->frames == 0) {
	_dw1000_spi_profile_put(out, "%s: N=0", name);
	return;
    }

    // The rank of percentile p is ceil(p * N / 100)
    const uint64_t n = p->frames;
    const unsigned long p50 =
	_dw1000_spi_profile_rank_us(p, (uint32_t)((n * 50 + 99) / 100));
    const unsigned long p95 =
	_dw1000_spi_profile_rank_us(p, (uint32_t)((n * 95 + 99) / 100));
    const unsigned long p99 =
	_dw1000_spi_profile_rank_us(p, (uint32_t)((n * 99 + 99) / 100));

    _dw1000_spi_profile_put(out,
	"%s: N=%lu, psdu %lu-%lu B, accesses %lu-%lu, octets %lu-%lu,"
	" time p50/p95/p99/max %lu/%lu/%lu/%lu us (over %lu us: %lu),"
	" total ",
	name, (unsigned long)p->frames,
	(unsigned long)p->psdu_min, (unsigned long)p->psdu_max,
	(unsigned long)p->count_min, (unsigned long)p->count_max,
	(unsigned long)p->octets_min, (unsigned long)p->octets_max,
	p50, p95, p99, _dw1000_spi_profile_us_ceil(p->time_max),
	_dw1000_spi_profile_us(range), (unsigned long)p->overflow);

    if (split)
	_dw1000_spi_profile_put(out,
	    "%llu+%llu=%llu acc, %llu+%llu=%llu B, %lu+%lu=%lu us",
	    (unsigned long long)(p->count - p->cb_count),
	    (unsigned long long)p->cb_count, (unsigned long long)p->count,
	    (unsigned long long)(p->octets - p->cb_octets),
	    (unsigned long long)p->cb_octets, (unsigned long long)p->octets,
	    _dw1000_spi_profile_us(p->time - p->cb_time),
	    _dw1000_spi_profile_us(p->cb_time),
	    _dw1000_spi_profile_us(p->time));
    else
	_dw1000_spi_profile_put(out,
	    "%llu acc, %llu B, %lu us",
	    (unsigned long long)p->count, (unsigned long long)p->octets,
	    _dw1000_spi_profile_us(p->time));
}

int
dw1000_spi_profile_format(char *buf, size_t len,
			  const dw1000_spi_profile_t *prof)
{
    _dw1000_spi_profile_out_t out = { .buf = buf, .len = len };

    // A buffer too short for the first piece still ends in a NUL
    if (len > 0)
	buf[0] = '\0';

    _dw1000_spi_profile_path(&out, "SPI rx", &prof->rx, true);
    _dw1000_spi_profile_put(&out, "; ");
    _dw1000_spi_profile_path(&out, "tx", &prof->tx, false);
    _dw1000_spi_profile_put(&out, "; ");
    _dw1000_spi_profile_path(&out, "done", &prof->done, false);
    _dw1000_spi_profile_put(&out, "; other passes %lu, refused sends %lu",
			    (unsigned long)prof->other_passes,
			    (unsigned long)prof->refused_sends);
    if (out.failed || (out.n > INT_MAX))
	return -1;
    return (int)out.n;
}
#endif


/** @} */
