/*
 * Copyright (c) 2018-2024,2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_REG_H
#define DW1000_REG_H

#define DW1000_GET_VAL(v, type)						\
    (((v) & (DW1000_MSK_##type)) >> (DW1000_SFT_##type))

/* The field is cleared first: OR-ing alone would keep the bits a value
 * already there has set. The complement is taken at the width of @p v
 * ((v) & 0u has its type): a mask or flag typed unsigned int, as those
 * reaching bit 31 are, would otherwise zero-extend and clear bits 32 and
 * up of a 64-bit value (SYS_STATUS, TX_FCTRL). @p val is shifted at that
 * width too: an int, or a promoted uint8_t, shifted into bit 31 is
 * undefined. */
#define DW1000_SET_VAL(v, type, val)					\
    do {								\
	(v) = ((v) & ~(((v) & 0u) | (DW1000_MSK_##type))) |		\
	      (((((v) & 0u) | (val)) << (DW1000_SFT_##type)) &		\
	       (DW1000_MSK_##type));					\
    } while(0)

#define DW1000_GET_FLG(v, type)						\
    (!!((v) & (DW1000_FLG_##type)))

#define DW1000_SET_FLG(v, type)						\
    do {								\
	(v) |= (DW1000_FLG_##type);					\
    } while(0)

#define DW1000_CLR_FLG(v, type)						\
    do {								\
	(v) &= ~(((v) & 0u) | (DW1000_FLG_##type));			\
    } while(0)



/*
 * REG = register 
 * OFF = offset (bytes)
 * SFT = shift  (bits)
 * MSK = mask   (bit-mask)
 * FLG = flag   (1bit mask)
 * LEN = lenght (bytes)
 */

#define DW1000_COUNT_REGISTERS		        0x40

#define DW1000_OFF_NONE                            0

/*
 * registers
 */
#define DW1000_REG_DEV_ID                       0x00
#define DW1000_LEN_DEV_ID                          4


#define DW1000_REG_EUI                          0x01
#define DW1000_LEN_EUI                             8


#define DW1000_REG_PANADR                       0x03
#define DW1000_LEN_PANADR                          4
#define DW1000_OFF_PANADR_SHORT_ADDR            0x00
#define DW1000_OFF_PANADR_PAN_ID                0x02
#define DW1000_SFT_PANADR_SHORT_ADDR               0
#define DW1000_MSK_PANADR_SHORT_ADDR  (0xFFFFu <<  0)
#define DW1000_SFT_PANADR_PAN_ID                  16
#define DW1000_MSK_PANADR_PAN_ID      (0xFFFFu << 16)


#define DW1000_REG_SYS_CFG                      0x04
#define DW1000_LEN_SYS_CFG                         4
#define DW1000_FLG_SYS_CFG_FFEN            (1 <<  0)
#define DW1000_FLG_SYS_CFG_FFBC            (1 <<  1)
#define DW1000_FLG_SYS_CFG_FFAB            (1 <<  2)
#define DW1000_FLG_SYS_CFG_FFAD            (1 <<  3)
#define DW1000_FLG_SYS_CFG_FFAA            (1 <<  4)
#define DW1000_FLG_SYS_CFG_FFAM            (1 <<  5)
#define DW1000_FLG_SYS_CFG_FFAR            (1 <<  6)
#define DW1000_FLG_SYS_CFG_FFA4            (1 <<  7)
#define DW1000_FLG_SYS_CFG_FFA5            (1 <<  8)
#define DW1000_FLG_SYS_CFG_HIRQ_POL        (1 <<  9)
#define DW1000_FLG_SYS_CFG_SPI_EDGE        (1 << 10)
#define DW1000_FLG_SYS_CFG_DIS_FCE         (1 << 11)
#define DW1000_FLG_SYS_CFG_DIS_DRXB        (1 << 12)
#define DW1000_FLG_SYS_CFG_DIS_PHE         (1 << 13)
#define DW1000_FLG_SYS_CFG_DIS_RSDE        (1 << 14)
#define DW1000_FLG_SYS_CFG_FCS_INIT2F      (1 << 15)
#define DW1000_SFT_SYS_CFG_PHR_MODE               16
#define DW1000_LEN_SYS_CFG_PHR_MODE                2
#define DW1000_MSK_SYS_CFG_PHR_MODE        (3 << 16)
#define DW1000_VAL_SYS_CFG_PHR_MODE_STD          0x0
#define DW1000_VAL_SYS_CFG_PHR_MODE_EXT          0x3
#define DW1000_FLG_SYS_CFG_DIS_STXP        (1 << 18)
#define DW1000_FLG_SYS_CFG_RXM110K         (1 << 22)
#define DW1000_FLG_SYS_CFG_RXWTOE          (1 << 28)
#define DW1000_FLG_SYS_CFG_RXAUTR          (1 << 29)
#define DW1000_FLG_SYS_CFG_AUTOACK         (1 << 30)
#define DW1000_FLG_SYS_CFG_AACKPEND        (1u << 31)
#define DW1000_MSK_SYS_CFG        (             \
    DW1000_FLG_SYS_CFG_FFEN       |             \
    DW1000_FLG_SYS_CFG_FFBC       |             \
    DW1000_FLG_SYS_CFG_FFAB       |             \
    DW1000_FLG_SYS_CFG_FFAD       |             \
    DW1000_FLG_SYS_CFG_FFAA       |             \
    DW1000_FLG_SYS_CFG_FFAM       |             \
    DW1000_FLG_SYS_CFG_FFAR       |             \
    DW1000_FLG_SYS_CFG_FFA4       |             \
    DW1000_FLG_SYS_CFG_FFA5       |             \
    DW1000_FLG_SYS_CFG_HIRQ_POL   |             \
    DW1000_FLG_SYS_CFG_SPI_EDGE   |             \
    DW1000_FLG_SYS_CFG_DIS_FCE    |             \
    DW1000_FLG_SYS_CFG_DIS_DRXB   |             \
    DW1000_FLG_SYS_CFG_DIS_PHE    |             \
    DW1000_FLG_SYS_CFG_DIS_RSDE   |             \
    DW1000_FLG_SYS_CFG_FCS_INIT2F |             \
    DW1000_MSK_SYS_CFG_PHR_MODE   |             \
    DW1000_FLG_SYS_CFG_DIS_STXP   |             \
    DW1000_FLG_SYS_CFG_RXM110K    |             \
    DW1000_FLG_SYS_CFG_RXWTOE     |             \
    DW1000_FLG_SYS_CFG_RXAUTR     |             \
    DW1000_FLG_SYS_CFG_AUTOACK    |             \
    DW1000_FLG_SYS_CFG_AACKPEND   )
#define DW1000_MSK_SYS_CFG_FF_ALL (             \
    DW1000_FLG_SYS_CFG_FFBC       |             \
    DW1000_FLG_SYS_CFG_FFAB       |             \
    DW1000_FLG_SYS_CFG_FFAD       |             \
    DW1000_FLG_SYS_CFG_FFAA       |             \
    DW1000_FLG_SYS_CFG_FFAM       |             \
    DW1000_FLG_SYS_CFG_FFAR       |             \
    DW1000_FLG_SYS_CFG_FFA4       |             \
    DW1000_FLG_SYS_CFG_FFA5       )
    

#define DW1000_REG_SYS_TIME                     0x06
#define DW1000_LEN_SYS_TIME                        5

#define DW1000_REG_TX_FCTRL                     0x08
#define DW1000_LEN_TX_FCTRL                        5
#define DW1000_SFT_TX_FCTRL_TFLEN                  0
#define DW1000_SFT_TX_FCTRL_TXBR                  13
#define DW1000_SFT_TX_FCTRL_TR                    15
#define DW1000_SFT_TX_FCTRL_TXPRF                 16
#define DW1000_SFT_TX_FCTRL_TXPSR                 18
#define DW1000_SFT_TX_FCTRL_PE                    20
#define DW1000_SFT_TX_FCTRL_TXBOFFS               22
#define DW1000_SFT_TX_FCTRL_PLEN         DW1000_SFT_TX_FCTRL_TXPSR
#define DW1000_SFT_TX_FCTRL_TFLE_TFLEN   DW1000_SFT_TX_FCTRL_TFLEN
#define DW1000_SFT_TX_FCTRL_PE_TXPSR     DW1000_SFT_TX_FCTRL_TXPSR
#define DW1000_FLG_TX_FCTRL_TR             (1 << 15)
#define DW1000_MSK_TX_FCTRL_TFLE_TFLEN  (0x3FF << 0)
#define DW1000_MSK_TX_FCTRL_TXBR         (0x3 << 13)
#define DW1000_MSK_TX_FCTRL_TXPRF        (0x3 << 16)
#define DW1000_MSK_TX_FCTRL_PE_TXPSR     (0xF << 18)
#define DW1000_MSK_TX_FCTRL_TXBOFFS    (0x3FFu << 22)

#define DW1000_REG_TX_BUFFER                    0x09
#define DW1000_LEN_TX_BUFFER                    1024

#define DW1000_REG_DX_TIME                      0x0A
#define DW1000_LEN_DX_TIME                         5

#define DW1000_REG_RX_FWTO                      0x0C
#define DW1000_LEN_RX_FWTO                         2

#define DW1000_REG_SYS_CTRL                     0x0D
#define DW1000_LEN_SYS_CTRL                        4
#define DW1000_OFF_SYS_CTRL                     0x00
#define DW1000_SFT_SYS_CTRL_HRBPT                 24
#define DW1000_FLG_SYS_CTRL_SFCST          (1 <<  0)
#define DW1000_FLG_SYS_CTRL_TXSTRT         (1 <<  1)
#define DW1000_FLG_SYS_CTRL_TXDLYS         (1 <<  2)
#define DW1000_FLG_SYS_CTRL_CANSFCS        (1 <<  3)
#define DW1000_FLG_SYS_CTRL_TRXOFF         (1 <<  6)
#define DW1000_FLG_SYS_CTRL_WAIT4RESP      (1 <<  7)
#define DW1000_FLG_SYS_CTRL_RXENAB         (1 <<  8)
#define DW1000_FLG_SYS_CTRL_RXDLYE         (1 <<  9)
#define DW1000_FLG_SYS_CTRL_HRBPT          (1 << 24)

#define DW1000_REG_SYS_MASK                     0x0E
#define DW1000_LEN_SYS_MASK                        4
#define DW1000_FLG_SYS_MASK_MCPLOCK        (1 <<  1)
#define DW1000_FLG_SYS_MASK_MESYNCR        (1 <<  2)
#define DW1000_FLG_SYS_MASK_MAAT           (1 <<  3)
#define DW1000_FLG_SYS_MASK_MTXFRB         (1 <<  4)
#define DW1000_FLG_SYS_MASK_MTXPRS         (1 <<  5)
#define DW1000_FLG_SYS_MASK_MTXPHS         (1 <<  6)
#define DW1000_FLG_SYS_MASK_MTXFRS         (1 <<  7)
#define DW1000_FLG_SYS_MASK_MRXPRD         (1 <<  8)
#define DW1000_FLG_SYS_MASK_MRXSFDD        (1 <<  9)
#define DW1000_FLG_SYS_MASK_MLDEDONE       (1 << 10)
#define DW1000_FLG_SYS_MASK_MRXPHD         (1 << 11)
#define DW1000_FLG_SYS_MASK_MRXPHE         (1 << 12)
#define DW1000_FLG_SYS_MASK_MRXDFR         (1 << 13)
#define DW1000_FLG_SYS_MASK_MRXFCG         (1 << 14)
#define DW1000_FLG_SYS_MASK_MRXFCE         (1 << 15)
#define DW1000_FLG_SYS_MASK_MRXRFSL        (1 << 16)
#define DW1000_FLG_SYS_MASK_MRXRFTO        (1 << 17)
#define DW1000_FLG_SYS_MASK_MLDEERR        (1 << 18)
#define DW1000_FLG_SYS_MASK_MRXOVRR        (1 << 20)
#define DW1000_FLG_SYS_MASK_MRXPTO         (1 << 21)
#define DW1000_FLG_SYS_MASK_MGPIOIRQ       (1 << 22)
#define DW1000_FLG_SYS_MASK_MSLP2INIT      (1 << 23)
#define DW1000_FLG_SYS_MASK_MRFPLLLL       (1 << 24)
#define DW1000_FLG_SYS_MASK_MCPLLLL        (1 << 25)
#define DW1000_FLG_SYS_MASK_MRXSFDTO       (1 << 26)
#define DW1000_FLG_SYS_MASK_MHPDWARN       (1 << 27)
#define DW1000_FLG_SYS_MASK_MTXBERR        (1 << 28)
#define DW1000_FLG_SYS_MASK_MAFFREJ        (1 << 29)
#define DW1000_MSK_SYS_MASK (                   \
     DW1000_FLG_SYS_MASK_MCPLOCK   |            \
     DW1000_FLG_SYS_MASK_MESYNCR   |            \
     DW1000_FLG_SYS_MASK_MAAT      |            \
     DW1000_FLG_SYS_MASK_MTXFRB    |            \
     DW1000_FLG_SYS_MASK_MTXPRS    |            \
     DW1000_FLG_SYS_MASK_MTXPHS    |            \
     DW1000_FLG_SYS_MASK_MTXFRS    |            \
     DW1000_FLG_SYS_MASK_MRXPRD    |            \
     DW1000_FLG_SYS_MASK_MRXSFDD   |            \
     DW1000_FLG_SYS_MASK_MLDEDONE  |            \
     DW1000_FLG_SYS_MASK_MRXPHD    |            \
     DW1000_FLG_SYS_MASK_MRXPHE    |            \
     DW1000_FLG_SYS_MASK_MRXDFR    |            \
     DW1000_FLG_SYS_MASK_MRXFCG    |            \
     DW1000_FLG_SYS_MASK_MRXFCE    |            \
     DW1000_FLG_SYS_MASK_MRXRFSL   |            \
     DW1000_FLG_SYS_MASK_MRXRFTO   |            \
     DW1000_FLG_SYS_MASK_MLDEERR   |            \
     DW1000_FLG_SYS_MASK_MRXOVRR   |            \
     DW1000_FLG_SYS_MASK_MRXPTO    |            \
     DW1000_FLG_SYS_MASK_MGPIOIRQ  |            \
     DW1000_FLG_SYS_MASK_MSLP2INIT |            \
     DW1000_FLG_SYS_MASK_MRFPLLLL  |            \
     DW1000_FLG_SYS_MASK_MCPLLLL   |            \
     DW1000_FLG_SYS_MASK_MRXSFDTO  |            \
     DW1000_FLG_SYS_MASK_MHPDWARN  |            \
     DW1000_FLG_SYS_MASK_MTXBERR   |            \
     DW1000_FLG_SYS_MASK_MAFFREJ   )
#define DW1000_MSK_SYS_MASK_ALL_RX_TO           \
    (DW1000_FLG_SYS_MASK_MRXRFTO |              \
     DW1000_FLG_SYS_MASK_MRXPTO)
#define DW1000_MSK_SYS_MASK_ALL_RX_ERR          \
    (DW1000_FLG_SYS_MASK_MRXPHE   |             \
     DW1000_FLG_SYS_MASK_MRXFCE   |             \
     DW1000_FLG_SYS_MASK_MRXRFSL  |             \
     DW1000_FLG_SYS_MASK_MRXSFDTO |             \
     DW1000_FLG_SYS_MASK_MAFFREJ  |             \
     DW1000_FLG_SYS_MASK_MLDEERR)



#define DW1000_REG_SYS_STATUS                   0x0F
#define DW1000_LEN_SYS_STATUS                      5
#define DW1000_SFT_SYS_STATUS_HPDWARN             27
#define DW1000_SFT_SYS_STATUS_HSRBP               30
#define DW1000_SFT_SYS_STATUS_ICRBP               31
#define DW1000_SFT_SYS_STATUS_TXPUTE              34
#define DW1000_FLG_SYS_STATUS_IRQS         (1 <<  0)
#define DW1000_FLG_SYS_STATUS_CPLOCK       (1 <<  1)
#define DW1000_FLG_SYS_STATUS_ESYNCR       (1 <<  2)
#define DW1000_FLG_SYS_STATUS_AAT          (1 <<  3)
#define DW1000_FLG_SYS_STATUS_TXFRB        (1 <<  4)
#define DW1000_FLG_SYS_STATUS_TXPRS        (1 <<  5)
#define DW1000_FLG_SYS_STATUS_TXPHS        (1 <<  6)
#define DW1000_FLG_SYS_STATUS_TXFRS        (1 <<  7)
#define DW1000_FLG_SYS_STATUS_RXPRD        (1 <<  8)
#define DW1000_FLG_SYS_STATUS_RXSFDD       (1 <<  9)
#define DW1000_FLG_SYS_STATUS_LDEDONE      (1 << 10)
#define DW1000_FLG_SYS_STATUS_RXPHD        (1 << 11)
#define DW1000_FLG_SYS_STATUS_RXPHE        (1 << 12)
#define DW1000_FLG_SYS_STATUS_RXDFR        (1 << 13)
#define DW1000_FLG_SYS_STATUS_RXFCG        (1 << 14)
#define DW1000_FLG_SYS_STATUS_RXFCE        (1 << 15)
#define DW1000_FLG_SYS_STATUS_RXRFSL       (1 << 16)
#define DW1000_FLG_SYS_STATUS_RXRFTO       (1 << 17)
#define DW1000_FLG_SYS_STATUS_LDEERR       (1 << 18)
#define DW1000_FLG_SYS_STATUS_RXOVRR       (1 << 20)
#define DW1000_FLG_SYS_STATUS_RXPTO        (1 << 21)
#define DW1000_FLG_SYS_STATUS_GPIOIRQ      (1 << 22)
#define DW1000_FLG_SYS_STATUS_SLP2INIT     (1 << 23)
#define DW1000_FLG_SYS_STATUS_RFPL_LL      (1 << 24)
#define DW1000_FLG_SYS_STATUS_CLKPLL_LL    (1 << 25)
#define DW1000_FLG_SYS_STATUS_RXSFDTO      (1 << 26)
#define DW1000_FLG_SYS_STATUS_HPDWARN      (1 << 27)
#define DW1000_FLG_SYS_STATUS_TXBERR       (1 << 28)
#define DW1000_FLG_SYS_STATUS_AFFREJ       (1 << 29)
#define DW1000_FLG_SYS_STATUS_HSRBP        (1 << 30)
#define DW1000_FLG_SYS_STATUS_ICRBP        (1u << 31)
#define DW1000_FLG_SYS_STATUS_RXRSCS       (1ull << 32)
#define DW1000_FLG_SYS_STATUS_RXPREJ       (1ull << 33)
#define DW1000_FLG_SYS_STATUS_TXPUTE       (1ull << 34)
#define DW1000_MSK_SYS_STATUS_ALL_DBLBUFF       \
    (DW1000_FLG_SYS_STATUS_RXDFR   |            \
     DW1000_FLG_SYS_STATUS_RXFCG)
#define DW1000_MSK_SYS_STATUS_ALL_RX_GOOD       \
    (DW1000_FLG_SYS_STATUS_RXDFR   |            \
     DW1000_FLG_SYS_STATUS_RXFCG   |            \
     DW1000_FLG_SYS_STATUS_RXPRD   |            \
     DW1000_FLG_SYS_STATUS_RXSFDD  |            \
     DW1000_FLG_SYS_STATUS_RXPHD   |            \
     DW1000_FLG_SYS_STATUS_LDEDONE)
#define DW1000_MSK_SYS_STATUS_ALL_RX_ERR        \
    (DW1000_FLG_SYS_STATUS_RXPHE   |            \
     DW1000_FLG_SYS_STATUS_RXFCE   |            \
     DW1000_FLG_SYS_STATUS_RXRFSL  |            \
     DW1000_FLG_SYS_STATUS_RXSFDTO |            \
     DW1000_FLG_SYS_STATUS_AFFREJ  |            \
     DW1000_FLG_SYS_STATUS_LDEERR)
#define DW1000_MSK_SYS_STATUS_ALL_RX_TO         \
    (DW1000_FLG_SYS_STATUS_RXRFTO  |            \
     DW1000_FLG_SYS_STATUS_RXPTO)
#define DW1000_MSK_SYS_STATUS_ALL_RX            \
    (DW1000_MSK_SYS_STATUS_ALL_RX_GOOD |        \
     DW1000_MSK_SYS_STATUS_ALL_RX_TO   |        \
     DW1000_MSK_SYS_STATUS_ALL_RX_ERR)
#define DW1000_MSK_SYS_STATUS_ALL_RX_DONE       \
    (DW1000_FLG_SYS_STATUS_RXFCG       |        \
     DW1000_MSK_SYS_STATUS_ALL_RX_TO   |        \
     DW1000_MSK_SYS_STATUS_ALL_RX_ERR)
#define DW1000_MSK_SYS_STATUS_ALL_TX            \
    (DW1000_FLG_SYS_STATUS_AAT     |            \
     DW1000_FLG_SYS_STATUS_TXFRB   |            \
     DW1000_FLG_SYS_STATUS_TXPRS   |            \
     DW1000_FLG_SYS_STATUS_TXPHS   |            \
     DW1000_FLG_SYS_STATUS_TXFRS)

#define DW1000_REG_RX_FINFO                     0x10
#define DW1000_LEN_RX_FINFO                        4
#define DW1000_SFT_RX_FINFO_RXFLEN                 0
#define DW1000_SFT_RX_FINFO_RXNSPL                11
#define DW1000_SFT_RX_FINFO_RXBR                  13
#define DW1000_SFT_RX_FINFO_RNG                   15
#define DW1000_SFT_RX_FINFO_RXPRF                 16
#define DW1000_SFT_RX_FINFO_RXPSR                 18
#define DW1000_SFT_RX_FINFO_RXPACC                20
#define DW1000_SFT_RX_FINFO_RXFLE_RXFLEN   DW1000_SFT_RX_FINFO_RXFLEN
#define DW1000_MSK_RX_FINFO_RXFLEN              0x7F
#define DW1000_MSK_RX_FINFO_RXFLE_RXFLEN        0x03FF
#define DW1000_FLG_RX_FINFO_RNG            (1 << 15)
#define DW1000_MSK_RX_FINFO_RXPACC (0xFFFu << DW1000_SFT_RX_FINFO_RXPACC)


#define DW1000_REG_RX_BUFFER                    0x11
#define DW1000_LEN_RX_BUFFER                    1024

#define DW1000_REG_RX_FQUAL                     0x12
#define DW1000_LEN_RX_FQUAL                        8
#define DW1000_OFF_RX_FQUAL_STD_NOISE           0x00
#define DW1000_OFF_RX_FQUAL_FP_AMPL2            0x02
#define DW1000_OFF_RX_FQUAL_FP_AMPL3            0x04
#define DW1000_OFF_RX_FQUAL_CIR_PWR             0x06

#define DW1000_REG_RX_TTCKI                     0x13
#define DW1000_LEN_RX_TTCKI                        4

#define DW1000_REG_RX_TTCKO                     0x14
#define DW1000_LEN_RX_TTCKO                        5
#define DW1000_SFT_RX_TTCKO_RXTOFS                 0
#define DW1000_LEN_RX_TTCKO_RXTOFS                19
#define DW1000_MSK_RX_TTCKO_RXTOFS  (0x7FFFF << DW1000_SFT_RX_TTCKO_RXTOFS)


#define DW1000_REG_RX_TIME                      0x15
#define DW1000_LEN_RX_TIME                        14
#define DW1000_OFF_RX_TIME_RX_STAMP                0
#define DW1000_OFF_RX_TIME_FP_INDEX                5
#define DW1000_OFF_RX_TIME_FP_AMPL1                7
#define DW1000_OFF_RX_TIME_RX_RAWST                9

#define DW1000_REG_TX_TIME                      0x17
#define DW1000_LEN_TX_TIME                        10
#define DW1000_OFF_TX_TIME_TX_STAMP                0
#define DW1000_OFF_TX_TIME_TX_RAWST                5

#define DW1000_REG_TX_ANTD                      0x18
#define DW1000_LEN_TX_ANTD                         2

#define DW1000_REG_SYS_STATE                    0x19
#define DW1000_LEN_SYS_STATE                       5

/* PMSC_STATE: APS022 v1.4 §4.3-4.4, UM 2.18 §7.2.27 */
#define DW1000_SFT_SYS_STATE_PMSC_STATE           16
#define DW1000_MSK_SYS_STATE_PMSC_STATE  (0x1Fu << 16)
#define DW1000_VAL_SYS_STATE_PMSC_INIT           0x0
#define DW1000_VAL_SYS_STATE_PMSC_IDLE           0x1
#define DW1000_VAL_SYS_STATE_PMSC_TX_WAIT        0x2
#define DW1000_VAL_SYS_STATE_PMSC_RX_WAIT        0x3
#define DW1000_VAL_SYS_STATE_PMSC_TX             0x4
#define DW1000_VAL_SYS_STATE_PMSC_RX             0x5

#define DW1000_REG_ACK_RESP_T                   0x1A
#define DW1000_LEN_ACK_RESP_T                      4

#define DW1000_SFT_ACK_RESP_T_W4R_TIM              0
#define DW1000_MSK_ACK_RESP_T_W4R_TIM (0xFFFFF << 0)
#define DW1000_SFT_ACK_RESP_T_ACK_TIM             24
#define DW1000_MSK_ACK_RESP_T_ACK_TIM    (0xFFu << 24)


#define DW1000_REG_RX_SNIFF                     0x1D
#define DW1000_LEN_RX_SNIFF                        4

#define DW1000_REG_TX_POWER                     0x1E
#define DW1000_LEN_TX_POWER                        4

#define DW1000_REG_CHAN_CTRL                    0x1F
#define DW1000_LEN_CHAN_CTRL                       4
#define DW1000_SFT_CHAN_CTRL_TX_CHAN               0
#define DW1000_SFT_CHAN_CTRL_RX_CHAN               4
#define DW1000_SFT_CHAN_CTRL_DWSFD                17
#define DW1000_SFT_CHAN_CTRL_RXPRF                18
#define DW1000_SFT_CHAN_CTRL_TNSSFD               20
#define DW1000_SFT_CHAN_CTRL_RNSSFD               21
#define DW1000_SFT_CHAN_CTRL_TX_PCODE             22
#define DW1000_SFT_CHAN_CTRL_RX_PCODE             27
#define DW1000_MSK_CHAN_CTRL_TX_CHAN    (0xF  <<  0)
#define DW1000_MSK_CHAN_CTRL_RX_CHAN    (0xF  <<  4)
#define DW1000_FLG_CHAN_CTRL_DWSFD      (   1 << 17)
#define DW1000_MSK_CHAN_CTRL_RXPRF      (0x3  << 18)
#define DW1000_FLG_CHAN_CTRL_TNSSFD     (   1 << 20)
#define DW1000_FLG_CHAN_CTRL_RNSSFD     (   1 << 21)
#define DW1000_MSK_CHAN_CTRL_TX_PCODE   (0x1F << 22)
#define DW1000_MSK_CHAN_CTRL_RX_PCODE   (0x1Fu << 27)

#define DW1000_REG_USR_SFD                      0x21
#define DW1000_LEN_USR_SFD                        41
#define DW1000_OFF_USR_SFD_LENGTH                  0

#define DW1000_REG_AGC_CTRL                     0x23
#define DW1000_LEN_AGC_CTRL                       33
#define DW1000_OFF_AGC_CTRL1                    0x02
#define DW1000_OFF_AGC_TUNE1                    0x04
#define DW1000_OFF_AGC_TUNE2                    0x0C
#define DW1000_OFF_AGC_TUNE3                    0x12
#define DW1000_OFF_AGC_STAT1                    0x1E

#define DW1000_REG_EXT_SYNC                     0x24
#define DW1000_LEN_EXT_SYNC                       12
#define DW1000_OFF_EC_CTRL                      0x00
#define DW1000_FLG_EC_CTRL_PLLLDT         0x00000004
#define DW1000_OFF_EC_RXTC                      0x04
#define DW1000_OFF_EC_GOLP                      0x08

#define DW1000_REG_ACC_MEM                      0x25
#define DW1000_LEN_ACC_MEM                      4064

#define DW1000_REG_GPIO_CTRL                    0x26
#define DW1000_LEN_GPIO_CTRL                      44
#define DW1000_OFF_GPIO_MODE                    0x00
#define DW1000_OFF_GPIO_DIR                     0x08
#define DW1000_OFF_GPIO_DOUT                    0x0C
#define DW1000_OFF_GPIO_IRQE                    0x10
#define DW1000_OFF_GPIO_ISEN                    0x14
#define DW1000_OFF_GPIO_IMODE                   0x18
#define DW1000_OFF_GPIO_IBES                    0x1C
#define DW1000_OFF_GPIO_ICLR                    0x20
#define DW1000_OFF_GPIO_IDBE                    0x24
#define DW1000_OFF_GPIO_RAW                     0x28
#define DW1000_MSK_GPIO_MSGP0            (0x3 <<  6)
#define DW1000_MSK_GPIO_MSGP1            (0x3 <<  8)
#define DW1000_MSK_GPIO_MSGP2            (0x3 << 10)
#define DW1000_MSK_GPIO_MSGP3            (0x3 << 12)
#define DW1000_MSK_GPIO_MSGP4            (0x3 << 14)
#define DW1000_MSK_GPIO_MSGP5            (0x3 << 16)
#define DW1000_MSK_GPIO_MSGP6            (0x3 << 18)
#define DW1000_MSK_GPIO_MSGP7            (0x3 << 20)
#define DW1000_MSK_GPIO_MSGP8            (0x3 << 22)
#define DW1000_SFT_GPIO_MSGP0                      6
#define DW1000_SFT_GPIO_MSGP1                      8
#define DW1000_SFT_GPIO_MSGP2                     10
#define DW1000_SFT_GPIO_MSGP3                     12
#define DW1000_SFT_GPIO_MSGP4                     14
#define DW1000_SFT_GPIO_MSGP5                     16
#define DW1000_SFT_GPIO_MSGP6                     18
#define DW1000_SFT_GPIO_MSGP7                     20
#define DW1000_SFT_GPIO_MSGP8                     22
#define DW1000_VAL_GPIO_0_GPIO                     0
#define DW1000_VAL_GPIO_0_RXOKLED                  1
#define DW1000_VAL_GPIO_1_GPIO                     0
#define DW1000_VAL_GPIO_1_SFDLED                   1
#define DW1000_VAL_GPIO_2_GPIO                     0
#define DW1000_VAL_GPIO_2_RXLED                    1
#define DW1000_VAL_GPIO_3_GPIO                     0
#define DW1000_VAL_GPIO_3_TXLED                    1
#define DW1000_VAL_GPIO_4_GPIO                     0
#define DW1000_VAL_GPIO_4_EXTPA                    1
#define DW1000_VAL_GPIO_5_GPIO                     0
#define DW1000_VAL_GPIO_5_EXTTXE                   1
#define DW1000_VAL_GPIO_6_GPIO                     0
#define DW1000_VAL_GPIO_6_EXTRXE                   1
#define DW1000_VAL_GPIO_7_SYNC                     0
#define DW1000_VAL_GPIO_7_GPIO                     1
#define DW1000_VAL_GPIO_8_IRQ                      0
#define DW1000_VAL_GPIO_8_GPIO                     1

#define DW1000_FLG_GPIO_GDP0               (1 <<  0)
#define DW1000_FLG_GPIO_GDP1               (1 <<  1)
#define DW1000_FLG_GPIO_GDP2               (1 <<  2)
#define DW1000_FLG_GPIO_GDP3               (1 <<  3)
#define DW1000_FLG_GPIO_GDM0               (1 <<  4)
#define DW1000_FLG_GPIO_GDM1               (1 <<  5)
#define DW1000_FLG_GPIO_GDM2               (1 <<  6)
#define DW1000_FLG_GPIO_GDM3               (1 <<  7)
#define DW1000_FLG_GPIO_GDP4               (1 <<  8)
#define DW1000_FLG_GPIO_GDP5               (1 <<  9)
#define DW1000_FLG_GPIO_GDP6               (1 << 10)
#define DW1000_FLG_GPIO_GDP7               (1 << 11)
#define DW1000_FLG_GPIO_GDM4               (1 << 12)
#define DW1000_FLG_GPIO_GDM5               (1 << 13)
#define DW1000_FLG_GPIO_GDM6               (1 << 14)
#define DW1000_FLG_GPIO_GDM7               (1 << 15)
#define DW1000_FLG_GPIO_GDP8               (1 << 16)
#define DW1000_FLG_GPIO_GDM8               (1 << 20)
#define DW1000_FLG_GPIO_GOP0               (1 <<  0)
#define DW1000_FLG_GPIO_GOP1               (1 <<  1)
#define DW1000_FLG_GPIO_GOP2               (1 <<  2)
#define DW1000_FLG_GPIO_GOP3               (1 <<  3)
#define DW1000_FLG_GPIO_GOM0               (1 <<  4)
#define DW1000_FLG_GPIO_GOM1               (1 <<  5)
#define DW1000_FLG_GPIO_GOM2               (1 <<  6)
#define DW1000_FLG_GPIO_GOM3               (1 <<  7)
#define DW1000_FLG_GPIO_GOP4               (1 <<  8)
#define DW1000_FLG_GPIO_GOP5               (1 <<  9)
#define DW1000_FLG_GPIO_GOP6               (1 << 10)
#define DW1000_FLG_GPIO_GOP7               (1 << 11)
#define DW1000_FLG_GPIO_GOM4               (1 << 12)
#define DW1000_FLG_GPIO_GOM5               (1 << 13)
#define DW1000_FLG_GPIO_GOM6               (1 << 14)
#define DW1000_FLG_GPIO_GOM7               (1 << 15)
#define DW1000_FLG_GPIO_GOP8               (1 << 16)
#define DW1000_FLG_GPIO_GOM8               (1 << 20)

#define DW1000_REG_DRX_CONF                     0x27
#define DW1000_LEN_DRX_CONF                       46
#define DW1000_OFF_DRX_TUNE0B                   0x02
#define DW1000_OFF_DRX_TUNE1A                   0x04
#define DW1000_OFF_DRX_TUNE1B                   0x06
#define DW1000_OFF_DRX_TUNE2                    0x08
#define DW1000_OFF_DRX_SFDTOC                   0x20
#define DW1000_OFF_DRX_PRETOC                   0x24
#define DW1000_OFF_DRX_TUNE4H                   0x26
/* UM §7.2.40.11: the carrier recovery integrator, 3 octets, read only,
   21 bits signed (4 integer, 17 fractional). Not in the swinging set. */
#define DW1000_OFF_DRX_CAR_INT                  0x28
#define DW1000_LEN_DRX_CAR_INT                     3
#define DW1000_MSK_DRX_CAR_INT            0x001FFFFF
#define DW1000_OFF_DRX_RXPACC_NOSAT             0x2C

/* UM §7.2.41.1 (RF_CONF): TXPOW and PGMIXBIASEN are the LDO and
   pulse-generator enables the transmitter calibration holds on by hand
   while the sequencer is off. Named as deca_device.c names them. */
#define DW1000_REG_RF_CONF                      0x28
#define DW1000_LEN_RF_CONF                        58
#define DW1000_OFF_RF_CONF                      0x00
#define DW1000_MSK_RF_CONF_TXPOW          0x001F0000
#define DW1000_MSK_RF_CONF_PGMIXBIASEN    0x0000A700
/* UM §7.2.41.1 by its own names: PLLFEN [15:13] forces the PLLs on,
   LDOFEN [20:16] the regulators (deca_device.c's TXPOW above). */
#define DW1000_MSK_RF_CONF_PLLFEN         0x0000E000
#define DW1000_MSK_RF_CONF_LDOFEN         0x001F0000
#define DW1000_OFF_RF_RXCTRLH                   0x0B
#define DW1000_OFF_RF_TXCTRL                    0x0C
#define DW1000_OFF_RF_STATUS                    0x2C
#define DW1000_OFF_RF_LDOTUNE                   0x30

/* UM §7.2.43: TC_PG_CTRL (§7.2.43.4, 2A:08, 1 octet) and TC_PG_STATUS
   (§7.2.43.5, 2A:09, 2 octets, RO) are the pulse generator calibration,
   control then count, named as table 39 names them. deca_regs.h spells
   the pair TC_PGCCTRL and TC_PGCAL_STATUS, and gives the status 1 byte
   where the manual gives it 2; its own code reads the register 16 bits
   wide, so the manual and the vendor's usage agree against the vendor's
   header.
   Of the control bits the manual names two: CALSTART (bit 0, self
   clearing) and TMEAS (bits 5:2, the upper 4 of a 10-bit counter run
   off the system clock). AUTOCAL, ON_TX and DIR_CONV are deca_regs.h's
   names for bits the manual leaves reserved, but DIR_CONV is not
   guesswork: APS023 Part 2 §4.2 prescribes writing 0xBC then 0xBD to
   this register, which is DIR_CONV and TMEAS, then the same with
   CALSTART.
   The count is 11 bits, not 12: APS023 Part 2 says "the least
   significant 11-bits" in both §4.2 and §4.3, where deca_regs.h masks
   0xFFF. The app note is the document the manual defers to for this
   register, and it is the operational one. */
#define DW1000_REG_TX_CAL                       0x2A
#define DW1000_LEN_TX_CAL                         52
#define DW1000_OFF_TC_SARC                      0x00
#define DW1000_FLG_TC_SARC_SAR_CTRL         (1 << 0)
#define DW1000_OFF_TC_SARL                      0x03
#define DW1000_OFF_TC_SARW                      0x06
#define DW1000_OFF_TC_PG_CTRL                   0x08
#define DW1000_FLG_TC_PG_CTRL_CALSTART      (1 << 0)
#define DW1000_FLG_TC_PG_CTRL_AUTOCAL       (1 << 1)
#define DW1000_MSK_TC_PG_CTRL_TMEAS             0x3C
#define DW1000_FLG_TC_PG_CTRL_ON_TX         (1 << 6)
#define DW1000_FLG_TC_PG_CTRL_DIR_CONV      (1 << 7)
#define DW1000_OFF_TC_PG_STATUS                 0x09
#define DW1000_MSK_TC_PG_STATUS_DELAY         0x07FF
#define DW1000_OFF_TC_PGDELAY                   0x0B
#define DW1000_OFF_TC_PGTEST                    0x0C

#define DW1000_REG_FS_CTRL                      0x2B
#define DW1000_LEN_FS_CTRL                        21
#define DW1000_OFF_FS_PLLCFG                    0x07
#define DW1000_OFF_FS_PLLTUNE                   0x0B
#define DW1000_OFF_FS_XTALT                     0x0E

#define DW1000_REG_AON                          0x2C
#define DW1000_LEN_AON                            12
#define DW1000_OFF_AON_WCFG                     0x00
#define DW1000_FLG_AON_WCFG_ONW_LLDE          0x0800
#define DW1000_FLG_AON_WCFG_ONW_LLDO          0x1000
#define DW1000_OFF_AON_CTRL                     0x02
#define DW1000_FLG_AON_CTRL_RESTORE         (1 << 0)
#define DW1000_FLG_AON_CTRL_SAVE            (1 << 1)
#define DW1000_FLG_AON_CTRL_UPL_CFG         (1 << 2)
#define DW1000_FLG_AON_CTRL_DCA_READ        (1 << 3)
#define DW1000_FLG_AON_CTRL_DCA_ENAB        (1 << 7)
#define DW1000_OFF_AON_RDAT                     0x03
#define DW1000_OFF_AON_ADDR                     0x04
#define DW1000_OFF_AON_CFG0                     0x06
#define DW1000_OFF_AON_CFG1                     0x0A

#define DW1000_REG_OTP_IF                       0x2D
#define DW1000_LEN_OTP_IF                         19
#define DW1000_OFF_OTP_WDAT                     0x00
#define DW1000_OFF_OTP_ADDR                     0x04
#define DW1000_OFF_OTP_CTRL                     0x06
#define DW1000_FLG_OTP_CTRL_OTPRDEN        (1 <<  0)
#define DW1000_FLG_OTP_CTRL_OTPREAD        (1 <<  1)
#define DW1000_FLG_OTP_CTRL_OTPPROG        (1 <<  6)
#define DW1000_MSK_OTP_CTRL_OTPMR        (0xF <<  7)
#define DW1000_FLG_OTP_CTRL_LDELOAD        (1 << 15)
#define DW1000_OFF_OTP_STAT                     0x08
#define DW1000_OFF_OTP_RDAT                     0x0A
#define DW1000_OFF_OTP_SRDAT                    0x0E
#define DW1000_OFF_OTP_SF                       0x12
#define DW1000_FLG_OTP_SF_OPS_KICK              0x01
#define DW1000_FLG_OTP_SF_LDO_KICK              0x02

#define DW1000_REG_LDE_IF                       0x2E
#define DW1000_LEN_LDE_IF                      10246
#define DW1000_OFF_LDE_THRESH                 0x0000
#define DW1000_OFF_LDE_CFG1                   0x0806
#define DW1000_OFF_LDE_PPINDX                 0x1000
#define DW1000_OFF_LDE_PPAMPL                 0x1002
#define DW1000_OFF_LDE_RXANTD                 0x1804
#define DW1000_OFF_LDE_CFG2                   0x1806
#define DW1000_OFF_LDE_REPC                   0x2804

/* UM §7.2.48 (table 52): the event counters, every one a 12-bit value in
   a read-only 2-byte field, wrapping at 4096 rather than saturating.
   §7.2.48.1 governs EVC_CTRL, and three of its rules shape any use: the
   bits are self-clearing, so counting can be enabled or cleared but
   never disabled; EVC_CLR has no effect while EVC_EN is set, so a clear
   is 0x02 (stop and zero) followed by 0x01 to resume; and the register
   takes a two-byte minimum write, a one-byte one leaving the bits
   unclear. Reading a counter does not clear it. */
#define DW1000_REG_DIG_DIAG                     0x2F
#define DW1000_LEN_DIG_DIAG                       41
#define DW1000_OFF_EVC_CTRL                     0x00
#define DW1000_FLG_EVC_CTRL_EVC_EN          (1 << 0)
#define DW1000_FLG_EVC_CTRL_EVC_CLR         (1 << 1)
#define DW1000_OFF_EVC_PHE                      0x04
#define DW1000_OFF_EVC_RSE                      0x06
#define DW1000_OFF_EVC_FCG                      0x08
#define DW1000_OFF_EVC_FCE                      0x0A
#define DW1000_OFF_EVC_FFR                      0x0C
#define DW1000_OFF_EVC_OVR                      0x0E
#define DW1000_OFF_EVC_STO                      0x10
#define DW1000_OFF_EVC_PTO                      0x12
#define DW1000_OFF_EVC_FWTO                     0x14
#define DW1000_OFF_EVC_TXFS                     0x16
#define DW1000_OFF_EVC_HPW                      0x18
#define DW1000_OFF_EVC_TPW                      0x1A
#define DW1000_MSK_EVC_COUNT                  0x0FFF

#define DW1000_REG_PMSC                         0x36
#define DW1000_LEN_PMSC                           48
#define DW1000_OFF_PMSC_CTRL0                   0x00 
#define DW1000_OFF_PMSC_CTRL0_SOFTRESET         0x03

#define DW1000_OFF_PMSC_CTRL0_SYSCLKS              0
#define DW1000_MSK_PMSC_CTRL0_SYSCLKS    (0x03 << 0)
#define DW1000_VAL_PMSC_CTRL0_SYSCLKS_AUTO       0x0
#define DW1000_VAL_PMSC_CTRL0_SYSCLKS_19M        0x1
#define DW1000_VAL_PMSC_CTRL0_SYSCLKS_125M       0x2

#define DW1000_OFF_PMSC_CTRL0_RXCLKS               2
#define DW1000_MSK_PMSC_CTRL0_RXCLKS     (0x03 << 2)
#define DW1000_VAL_PMSC_CTRL0_RXCLKS_AUTO        0x0
#define DW1000_VAL_PMSC_CTRL0_RXCLKS_19M         0x1
#define DW1000_VAL_PMSC_CTRL0_RXCLKS_125M        0x2
#define DW1000_VAL_PMSC_CTRL0_RXCLKS_OFF         0x3

#define DW1000_OFF_PMSC_CTRL0_TXCLKS               4
#define DW1000_MSK_PMSC_CTRL0_TXCLKS     (0x03 << 4)
#define DW1000_VAL_PMSC_CTRL0_TXCLKS_AUTO        0x0
#define DW1000_VAL_PMSC_CTRL0_TXCLKS_19M         0x1
#define DW1000_VAL_PMSC_CTRL0_TXCLKS_125M        0x2
#define DW1000_VAL_PMSC_CTRL0_TXCLKS_OFF         0x3

#define DW1000_FLG_PMSC_CTRL0_FACE         (1 <<  6)
/* LDECLK alone is reserved in the UM, and unnamed: see _dw1000_clocks().
   The bits below it are documented. */
#define DW1000_FLG_PMSC_CTRL0_LDECLK       (1 <<  8)
#define DW1000_FLG_PMSC_CTRL0_ADCCE        (1 << 10)
#define DW1000_FLG_PMSC_CTRL0_AMCE         (1 << 15)
#define DW1000_FLG_PMSC_CTRL0_GPCE         (1 << 16)
#define DW1000_FLG_PMSC_CTRL0_GPRN         (1 << 17)
#define DW1000_FLG_PMSC_CTRL0_GPDCE        (1 << 18)
#define DW1000_FLG_PMSC_CTRL0_GPDRN        (1 << 19)
#define DW1000_FLG_PMSC_CTRL0_KHZCLKEN     (1 << 23)
#define DW1000_OFF_PMSC_CTRL1                   0x04 
#define DW1000_FLG_PMSC_CTRL1_LDERUNE      (1 << 17) 
#define DW1000_OFF_PMSC_RES1                    0x08 
#define DW1000_OFF_PMSC_SNOZT                   0x0C 
#define DW1000_OFF_PMSC_RES2                    0x10 
#define DW1000_OFF_PMSC_TXSEQ                   0x26
#define DW1000_OFF_PMSC_LEDC                    0x28
#define DW1000_MSK_PMSC_LEDC_BLINK_TIM  (0xFF <<  0)
#define DW1000_FLG_PMSC_LEDC_BLNKEN        (1 <<  8)
#define DW1000_MSK_PMSC_LEDC_BLNKNOW     (0xF << 16)
#define DW1000_SFT_PMSC_LEDC_BLNKNOW              16

#endif
