/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The core's internals, shared by the modules of
 * port/emulation/dw/osal/src: struct emu_core and what it is built from,
 * the chip states, and the functions one core module calls in another.
 * No thread, lock or medium lives here: those are the node's (node.h).
 * Private to the model: its modules here and the test-only air medium
 * (port/emulation/sim) include it, nothing else.
 */

#ifndef DW1000_EMULATION_MODEL_H
#define DW1000_EMULATION_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dw1000/osal.h"
#include "dw1000/dw1000.h"
#include "dw1000/dw1000_reg.h"
#include "dw1000/dw1000_bswap.h"
#include "dw1000/emulation.h"
#include "emu_log.h"
#include "emulation.h"
#include "core.h"



/* What a deadline, once reached, makes the model do. One slot each, so
 * that arming a second receive timeout replaces the first rather than
 * queueing behind it, which is what the chip does, the timeouts being
 * counters and not a list.
 */
#define E_DEADLINE_TX		0	/* a delayed send starts, sends */
#define E_DEADLINE_RX		1	/* a delayed receive turns on   */
#define E_DEADLINE_RXTO		2	/* a receive timeout expires    */
#define E_DEADLINE_LDE		3	/* an LDE run finishes          */
#define E_DEADLINE_RXPHASE	4	/* a frame in progress moves on */
#define E_DEADLINE_ACK		5	/* an automatic ACK goes out   */
#define E_DEADLINE_COUNT	6

/* The phases of a frame received over its airtime (E_DEADLINE_RXPHASE's
 * argument): the one the slot reaches when it fires. */
#define E_RXPHASE_SFD		0	/* RXSFDD                       */
#define E_RXPHASE_PHR		1	/* RXPHD, or the PHY header error */
#define E_RXPHASE_END		2	/* RXDFR and the rest           */
/* E_DEADLINE_RX's argument: a delayed receive (0), or WAIT4RESP's
 * receiver after W4R_TIM. */
#define E_RX_ARG_W4R		1

#define E_RXPHASE_REJECT	3	/* AFFREJ: frame filtering's no  */

struct e_deadline {
    bool	armed;
    uint64_t	at;		/* device time, 64 bits (see
				 * e_clock_forward): which lap of the
				 * 40-bit counter is meant, not just
				 * where in it */
    uint64_t	arg;		/* E_DEADLINE_RXTO: the status flag */
};

/* A receive plan as the model keeps it: struct dw1000_emulation_rx_plan
 * with the accumulator content copied in, so that the caller's buffer
 * need not outlive the call.
 */
struct e_rx_plan {
    bool				   phy_fail;
    int32_t				   car_int;
    struct dw1000_emulation_rx_diagnostics diag;
    uint32_t				   lde_delay;
    bool				   airtime;
#if defined(DW1000_EMULATION_TEST_HOOKS)
    uint8_t				   acc[DW1000_LEN_ACC_MEM];
#endif
};

#define E_RX_QUEUE_MAX		8	/* dw1000_emulation_rx_next() */

/* What a transition leaves for its caller: the IRQ edges it raised, the
 * frame it sends and the receiver enables it tells the medium of. A
 * transition only writes here; the caller takes them out again
 * (emu_core_take_tx(), emu_core_take_rx_on(), emu_core_take_irq_edge(),
 * core.h). So no transition calls the medium or wakes a thread itself.
 */
struct emu_out {
    unsigned		irq_edges;	/* rising edges of IRQS        */
    bool		tx_ready;	/* `tx` holds a frame to send  */
    struct emu_tx	tx;		/* at most one queued          */
    unsigned		rx_on;		/* RX_CONFIG owed to the medium */
};

/* The chip: registers, state, deadline slots, receive plans, the output
 * queue and the knobs' values. Its single owner serialises every access
 * (core.h).
 */
struct emu_core {
    bool drop_next_start;               /* dw1000_emulation_drop_next_start() */
    bool drop_next_rx_enable;           /* dw1000_emulation_drop_next_rx_enable() */
    bool reset_held;                    /* RSTn pulled low, not yet released */
#if defined(DW1000_EMULATION_TEST_HOOKS)
    bool reset_hold_ignored;            /* dw1000_emulation_reset_ignore_hold() */
    bool spi_fault_on;                  /* dw1000_emulation_spi_fault() */
    struct dw1000_emulation_spi_fault spi_fault;
    unsigned spi_fault_reads;           /* reads of spi_fault.reg seen */
    int irq_stuck;                      /* dw1000_emulation_irq_stuck(), 0 for
                                           none: the level plus one */
    unsigned rx_resets_exposed;         /* dw1000_emulation_rx_resets_exposed() */
#endif
    unsigned rf_writes_in_send;         /* dw1000_emulation_rf_writes_in_send() */

    /* The receive plans, dw1000_emulation_rx_default() and
     * dw1000_emulation_rx_next(). A frame takes the queue's head if
     * there is one, else the default (e_rx_plan_take_locked()). All zero
     * after a reset.
     */
    struct e_rx_plan	rx_default;
    struct e_rx_plan	rx_queue[E_RX_QUEUE_MAX];
    unsigned		rx_queue_head;  /* index of the oldest plan       */
    unsigned		rx_queue_len;

    /* The LDE phase of a frame whose plan gave it a non-zero lde_delay:
     * the payload, RX_FINFO and the status bits but LDEDONE at RSVC_RX,
     * then RX_TIME, RX_TTCKI, RX_TTCKO, LDEDONE and the IC pointer
     * lde_delay ticks later, through E_DEADLINE_LDE. The four fields
     * below carry that frame's numbers, its plan's diagnostics among
     * them, from the first step to the second.
     */
    uint64_t		lde_rx_stamp;   /* RX_TIME.RX_STAMP, when it fires */
    uint64_t		lde_rx_rawst;   /* RX_TIME.RX_RAWST, likewise      */
    struct dw1000_emulation_rx_diagnostics
			lde_rx_diag;    /* RX_TIME's and RX_FQUAL's rest   */
    bool		lde_crc_ok;     /* only a good CRC moves ICRBP     */

    /* A frame received over its airtime (a plan's `airtime`), between
     * its preamble detection and its end: its bytes, stamp and plan,
     * carried from one phase of E_DEADLINE_RXPHASE to the next. In
     * progress while that slot is armed.
     */
    struct {
	uint64_t	stamp;
	bool		ranging;
	size_t		len;
	uint8_t		frame[DW1000_LEN_RX_BUFFER];
	struct e_rx_plan plan;
    } rx_pend;

    /* The instant the receiver last turned on: the frame wait timeout
     * counts from it past a preamble detection (UM 7.2.14). */
    uint64_t		rx_on_at;

    /* The instant the receiver last stopped (E_SET_STATE()), 0 before
     * it ever has: what dw1000_emulation_rx_state() reports. */
    uint64_t		rx_off_at;

    /* The LDE microcode is in its RAM: OTP_CTRL's LDELOAD written (UM
     * 2.5.5.10, table 4; UM 7.2.46.3). "After powering up the DW1000 ...
     * the LDE RAM is empty" (UM 7.2.46.3, p. 193): cleared by the RSTn
     * reset, which the model takes as a power-on, and left by the soft
     * reset, of which the manual says nothing here.
     */
    bool		lde_loaded;

    int 		state;
    bool                irq;		/* IRQS as last computed */
    struct emu_out	out;

    /* The double receive buffer of UM 4.3. `dblbuff` is DIS_DRXB
     * inverted, tracked as the host writes SYS_CFG; `rbp_host` moves on
     * the HRBPT command and `rbp_ic` on each frame received with a good
     * CRC, and both are mirrored into the HSRBP and ICRBP status bits
     * where a host reads them. `pending` counts frames the IC has put
     * in a buffer that the host has not released yet: at two, both
     * buffers are full and the next frame is an overrun.
     */
    bool		dblbuff;
    int			rbp_host;
    int			rbp_ic;
    unsigned		pending;

    /* Errata 1.4 3.2 (RX-1), its two conditions (e_rx1_send_locked()):
     * the host has written TX_BUFFER past index 127 since the last send
     * command, and the frame in the second buffer (set 1, HSRBP = 1) has
     * not been read since the IC wrote it.
     */
    bool		tx_past_127;
    bool		rx1_unread;

    /* The chip's own flags of its last completed reception: the swinging
     * status bits it wrote for that frame (RXDFR|RXFCG|LDEDONE, or
     * RXDFR|RXFCE|LDEDONE for a bad CRC), kept beside the two register
     * sets rather than in either of them.
     *
     * DW1000.md, "With the buffer pointers aligned, the swinging status
     * bits are the chip's flags, not the buffer's" (measured on rpi-c
     * and rpi-d): with the two pointers on one buffer, what a host
     * reads in those bits is this record and not that buffer's latched
     * set, a status write does not clear it, and the next receiver
     * enable resets it. TRXOFF does not, nor does HRBPT.
     */
    uint32_t		rx_live;

    /* The deadline slots. The chip meets a programmed time by counting
     * its own clock; the core has no tick to count, so its owner calls
     * emu_core_advance() once emu_core_next_deadline() has come. At most
     * one send and one receive are ever outstanding.
     */
    struct e_deadline	deadline[E_DEADLINE_COUNT];

    /* A delayed send, held between the TXDLYS command and the moment it
     * goes out. The frame is taken from TX_BUFFER when the command is
     * issued rather than when it is sent, which is what the host is told
     * to expect: it may not touch the buffer while a send is pending.
     */
    struct dw1000_driver_iopkt	tx_pkt;
    size_t			tx_pktlen;
    bool			tx_delayed;

    /* The number of the last send built, put in its TX request; the
     * server echoes it in the TX_DONE, which is applied only when it
     * names this send.
     */
    uint32_t			tx_seq;
    uint64_t			tx_rawst;	/* RMARKER, from DX_TIME  */
    uint64_t			tx_start;	/* ... less Ton, 64 bits  */
    uint64_t			tx_rmarker;	/* tx_start plus Ton      */
    uint16_t			tx_antd;	/* TX_ANTD, as built      */

    /* Automatic acknowledgement (UM 5.3): `ack_tx` while the send in
     * progress (state TX) is the ACK of the frame just received, from
     * that frame's end to the ACK's TX_DONE; `ack_seq` that frame's
     * sequence number; `ack_rx_after` whether the receiver comes back on
     * once the ACK is sent (e_tx_done_locked()). `rx_w4r` while the
     * receiver on is the one WAIT4RESP turned on (UM 5.4).
     */
    bool			ack_tx;
    uint8_t			ack_seq;
    bool			ack_rx_after;
    bool			rx_w4r;

    struct e_register   reg[DW1000_COUNT_REGISTERS];

    E_DEFINE_REGISTER_SINGLE(DEV_ID    );
    E_DEFINE_REGISTER_SINGLE(EUI       );
    E_DEFINE_REGISTER_SINGLE(PANADR    );
    E_DEFINE_REGISTER_SINGLE(SYS_CFG   );
    E_DEFINE_REGISTER_SINGLE(SYS_TIME  );
    E_DEFINE_REGISTER_SINGLE(TX_FCTRL  );
    E_DEFINE_REGISTER_SINGLE(TX_BUFFER );
    E_DEFINE_REGISTER_SINGLE(DX_TIME   );
    E_DEFINE_REGISTER_SINGLE(RX_FWTO   );
    E_DEFINE_REGISTER_SINGLE(SYS_CTRL  );
    E_DEFINE_REGISTER_SINGLE(SYS_MASK  );
    E_DEFINE_REGISTER_DOUBLE(SYS_STATUS);
    E_DEFINE_REGISTER_DOUBLE(RX_FINFO  );
    E_DEFINE_REGISTER_DOUBLE(RX_BUFFER );
    E_DEFINE_REGISTER_DOUBLE(RX_FQUAL  );
    E_DEFINE_REGISTER_DOUBLE(RX_TTCKI  );
    E_DEFINE_REGISTER_DOUBLE(RX_TTCKO  );
    E_DEFINE_REGISTER_DOUBLE(RX_TIME   );
    E_DEFINE_REGISTER_SINGLE(TX_TIME   );
    E_DEFINE_REGISTER_SINGLE(TX_ANTD   );
    E_DEFINE_REGISTER_SINGLE(SYS_STATE );
    E_DEFINE_REGISTER_SINGLE(ACK_RESP_T);
    E_DEFINE_REGISTER_SINGLE(RX_SNIFF  );
    E_DEFINE_REGISTER_SINGLE(TX_POWER  );
    E_DEFINE_REGISTER_SINGLE(CHAN_CTRL );
    E_DEFINE_REGISTER_SINGLE(USR_SFD   );
    E_DEFINE_REGISTER_SINGLE(AGC_CTRL  );
    E_DEFINE_REGISTER_SINGLE(EXT_SYNC  );
    E_DEFINE_REGISTER_SINGLE(ACC_MEM   );
    E_DEFINE_REGISTER_SINGLE(GPIO_CTRL );
    E_DEFINE_REGISTER_SINGLE(DRX_CONF  );
    E_DEFINE_REGISTER_SINGLE(RF_CONF   );
    E_DEFINE_REGISTER_SINGLE(TX_CAL    );
    E_DEFINE_REGISTER_SINGLE(FS_CTRL   );
    E_DEFINE_REGISTER_SINGLE(AON       );
    E_DEFINE_REGISTER_SINGLE(OTP_IF    );
    E_DEFINE_REGISTER_SINGLE(LDE_IF    );
    E_DEFINE_REGISTER_SINGLE(DIG_DIAG  );
    E_DEFINE_REGISTER_SINGLE(PMSC      );
};


#define E_STATE_OFF		0
#define E_STATE_WAKEUP		1
#define E_STATE_INIT		2
#define E_STATE_IDLE		3
#define E_STATE_SLEEP		4
#define E_STATE_DEEPSLEEP	5
#define E_STATE_TX		6
#define E_STATE_RX		7
#define E_STATE_SNOOZE		8
#define E_STATE_TX_WAIT		9	/* TXDLYS armed, DX_TIME not reached */
#define E_STATE_RX_WAIT		10	/* RXDLYE armed, DX_TIME not reached,
					   or W4R_TIM not yet run out */

extern char *e_state[];

#define E_GET_STATE_STR(e)						\
    (e_state[E_GET_STATE(e)])

#define E_IS_STATE(e, _state)						\
    ((e)->state == E_STATE_##_state)

#define E_GET_STATE(e)							\
    ((e)->state)

/* The receiver stops when the state leaves RX or RX_WAIT for any other:
 * @p _now is noted then, in rx_off_at.
 */
#define E_RX_UP(_state)							\
    (((_state) == E_STATE_RX) || ((_state) == E_STATE_RX_WAIT))

#define E_SET_STATE(e, _state, _now)					\
    do {								\
	EMU_DEBUG("changing state from %s to " #_state " (%s)",	\
		    E_GET_STATE_STR(e), __func__);			\
	if (E_RX_UP((e)->state) && !E_RX_UP(E_STATE_##_state))		\
	    (e)->rx_off_at = (_now);					\
	(e)->state = E_STATE_##_state;					\
    } while(0)


/* One preamble symbol, in device clock ticks.
 *
 * UM table 60: a preamble symbol is 496 chips at 16 MHz PRF and 508 at
 * 64 MHz, the chip rate being 499.2 MHz. The device clock runs at 128
 * times the chip rate, so a symbol is a whole number of ticks and the
 * 993.59 ns and 1017.63 ns of the table are that number rounded for
 * print.
 */
#define E_TICKS_PER_PSYM_16MHZ	(496 * 128)
#define E_TICKS_PER_PSYM_64MHZ	(508 * 128)


/*-- clock.c -----------------------------------------------------------*/

uint64_t e_clock_forward(uint64_t now_full, uint64_t at);

/*-- deadline.c --------------------------------------------------------*/

/* Arm and disarm a slot. */
void e_deadline_arm_locked(struct emu_core *c, int which,
                           uint64_t at, uint64_t arg);
void e_deadline_disarm_locked(struct emu_core *c, int which);
void e_deadline_disarm_all_locked(struct emu_core *c);

/* What a deadline does when it comes due, called by emu_core_advance()
 * with the slot already disarmed: @p at is the instant the slot was
 * armed for, @p arg what it was armed with.
 */
void e_fire_tx  (struct emu_core *c, emu_time_t now,
                 emu_time_t at, uint64_t arg);
void e_fire_rx  (struct emu_core *c, emu_time_t now,
                 emu_time_t at, uint64_t arg);
void e_fire_rxto(struct emu_core *c, emu_time_t now,
                 emu_time_t at, uint64_t arg);
void e_fire_lde (struct emu_core *c, emu_time_t now,
                 emu_time_t at, uint64_t arg);
void e_fire_rxphase(struct emu_core *c, emu_time_t now,
                    emu_time_t at, uint64_t arg);
void e_fire_ack (struct emu_core *c, emu_time_t now,
                 emu_time_t at, uint64_t arg);

/*-- reg.c -------------------------------------------------------------*/

/* e_reg_write() and e_reg_read() are declared in emulation.h. */
void e_reg_attach(struct emu_core *c);

/*-- status.c ----------------------------------------------------------*/

/* The interrupt line's core half: e_irq_update_locked() recomputes IRQS
 * from SYS_STATUS and SYS_MASK and counts a low-to-high transition in
 * out.irq_edges, for the node to deliver (e_out_send(), node.c).
 */
void e_irq_update_locked(struct emu_core *c, emu_time_t now);

void e_rx_live_set_locked(struct emu_core *c, uint32_t sys_status);
void e_rx_live_clear_locked(struct emu_core *c);
void e_status_live_view_locked(struct emu_core *c, size_t offset,
                               uint8_t *data, size_t length);
void e_status_write_both_held_locked(struct emu_core *c, size_t offset,
                                     uint8_t *data, size_t length);
void e_status_enable_set_locked(struct emu_core *c);
void e_status_host_enable_locked(struct emu_core *c);
void e_status_derived_locked(struct emu_core *c, emu_time_t now);

/*-- rx.c --------------------------------------------------------------*/

void e_rx_enable_locked(struct emu_core *c, emu_time_t now);
void e_rx_w4r_on_locked(struct emu_core *c, uint64_t at);
void e_rx_arm_timeouts_locked(struct emu_core *c, uint64_t from_full);
void e_dblbuff_publish_locked(struct emu_core *c);
void e_dblbuff_toggle_host_locked(struct emu_core *c);
void e_dblbuff_advance_ic_locked(struct emu_core *c);
void e_dblbuff_corrupt_locked(struct emu_core *c);
void e_rx1_send_locked(struct emu_core *c);
void e_rx_phase_cut_locked(struct emu_core *c);
bool e_rx_arrival_locked(struct emu_core *c, emu_time_t now,
                         const struct emu_rx *rx, bool *taken);

/*-- tx.c --------------------------------------------------------------*/

void e_tx_start_locked(struct emu_core *c, emu_time_t now);
bool e_tx_done_locked(struct emu_core *c, emu_time_t now,
                      uint64_t stamp, uint32_t seq);

/*-- core.c ------------------------------------------------------------*/

uint16_t e_crc16_ccitt(const uint8_t *src, size_t len);

#endif
