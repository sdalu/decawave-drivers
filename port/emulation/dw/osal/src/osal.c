/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The DW1000 register model.
 *
 * A SPI transfer from the driver is decoded here into a register access,
 * and the registers that mean something (SYS_CTRL, SYS_CFG,
 * SYS_STATUS, SYS_MASK, the TX and RX buffers and their timestamps)
 * are given the behaviour the chip has: writing TXSTRT sends a frame to
 * the medium server, an incoming frame fills RX_BUFFER and sets the RX
 * status bits, and any status bit that the mask lets through raises the
 * IRQ line.
 *
 * The model also keeps time, which is what the rest of it is built on:
 * SYS_TIME free-runs off the host clock, a delayed send or receive waits
 * for the moment programmed into DX_TIME, and the receive timeouts of
 * RX_FWTO and DRX_PRETOC expire on their own. That needs a thread, which
 * is the one thing here a bare register array would not have had.
 *
 * Four threads reach this file, and they are not interchangeable:
 *
 *  - the host's, through the SPI and IO line calls;
 *  - the rsvc reader's, delivering frames from the medium server;
 *  - the model's own deadline thread;
 *  - the model's own IRQ thread, the only one that calls the line
 *    callback.
 *
 * The first three take e->mutex for the registers and count each rising
 * edge of the line for the IRQ thread, which calls the callback with no
 * lock held: that call lands in code this port does not own, and a node
 * is entitled to reach for the driver from it.
 *
 * What the model does not do is in port/emulation/README.md, which is also the
 * contract with the medium server.
 *
 * Originally written as a spank OSAL port; it has no dependency on spank.
 */


#include <assert.h>
#include <errno.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <string.h>
#include <inttypes.h>
#include <pthread.h>
#include <time.h>
#include <sys/queue.h>

#include "dw1000/osal.h"
#include "dw1000/dw1000.h"
#include "dw1000/dw1000_reg.h"
#include "dw1000/dw1000_bswap.h"
#include "dw1000/emulation.h"
#include "rsvc.h"
#include "emu_log.h"
#include "emulation.h"


/* The host clock (<dw1000/dw1000_time.h>, through <dw1000/dw1000.h>).
 * CLOCK_MONOTONIC, as on the unix port. Read by the driver's dropped-send
 * check, for a delayed send's deadline and the suspicion of a drop, and
 * by the probe and the tests. It does not follow the model's chip clock,
 * which counts from CLOCK_REALTIME (e_clock_full() below); the two run
 * at the same rate, which is all the driver relies on: it converts a
 * lead measured on the chip's clock into host time, and never compares
 * a reading of one with a reading of the other. Defined whatever
 * DW1000_HOST_CLOCK says, so the probe links against a build that sets
 * it to 0.
 */
dw1000_time_t
dw1000_now(void) {
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (dw1000_time_t)ts.tv_sec * 1000000u +
	   (dw1000_time_t)(ts.tv_nsec / 1000);
}


/* The host's SPI traffic, one line per transfer, reads and writes both.
 *
 * Its own option rather than a corner of DW1000_EMULATION_DEBUG: what it
 * is for is the equivalence check of a driver refactor, which wants the
 * transfers and nothing else, and wants them from a build that runs at
 * the speed the tests were written for. The rest of the trace is neither.
 * Off by default, like every other compile-time option here, and set
 * with -DDW1000_EMULATION_SPI_TRACE=1.
 *
 * The shape is fixed, "spi W" for a write and "spi R" for a read, so
 * that the writes (which are all the driver does *to* the chip: two
 * builds writing the same bytes in the same order do the same thing to
 * it) are the lines carrying one token.
 */
#if !defined(DW1000_EMULATION_SPI_TRACE)
#define DW1000_EMULATION_SPI_TRACE 0
#endif

#if DW1000_EMULATION_SPI_TRACE
/* Not EMU_DEBUG: that one is compiled out without
 * DW1000_EMULATION_DEBUG, and this trace is independent of it. Same
 * stream and same prefix, though (emu_log.h).
 */
#define E_SPI_TRACE_MAX		1024	/* the largest register file */
static void
e_spi_trace(const char *dir, uint8_t reg, size_t offset,
	    const uint8_t *data, size_t datalen)
{
    char   hex[3 * E_SPI_TRACE_MAX + 4];
    size_t n   = 0;
    size_t max = (datalen > E_SPI_TRACE_MAX) ? E_SPI_TRACE_MAX : datalen;

    for (size_t i = 0 ; i < max ; i++)
	n += (size_t)snprintf(hex + n, sizeof(hex) - n,
			      "%s%02x", i ? " " : "", data[i]);
    if (max < datalen)
	(void)snprintf(hex + n, sizeof(hex) - n, "%s...", max ? " " : "");

    fprintf(stderr, EMU_LOG_PREFIX "spi %s reg=0x%02x off=%zu len=%zu"
	    " data=%s\n", dir, reg, offset, datalen, hex);
}
#define E_SPI_TRACE(dir, reg, off, data, len)				\
    e_spi_trace(dir, reg, off, data, len)
#else
#define E_SPI_TRACE(dir, reg, off, data, len)				\
    do { } while (0)
#endif


/* What a deadline, once reached, makes the model do. One slot each, so
 * that arming a second receive timeout replaces the first rather than
 * queueing behind it, which is what the chip does, the timeouts being
 * counters and not a list.
 */
#define E_DEADLINE_TX		0	/* a delayed send starts, sends */
#define E_DEADLINE_RX		1	/* a delayed receive turns on   */
#define E_DEADLINE_RXTO		2	/* a receive timeout expires    */
#define E_DEADLINE_LDE		3	/* an LDE run finishes          */
#define E_DEADLINE_COUNT	4

struct e_deadline {
    bool	armed;
    uint64_t	at;		/* device time, 64 bits (see
				 * e_clock_forward): which lap of the
				 * 40-bit counter is meant, not just
				 * where in it */
    uint64_t	arg;		/* E_DEADLINE_RXTO: the status flag */
    uint64_t	seq;		/* bumped on every arm; see below   */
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
#if defined(DW1000_EMULATION_TEST_HOOKS)
    uint8_t				   acc[DW1000_LEN_ACC_MEM];
#endif
};

#define E_RX_QUEUE_MAX		8	/* dw1000_emulation_rx_next() */

struct dw1000_emulation {
    bool drop_next_start;               /* dw1000_emulation_drop_next_start() */
    unsigned rf_writes_in_send;         /* dw1000_emulation_rf_writes_in_send() */

    /* The receive plans, dw1000_emulation_rx_default() and
     * dw1000_emulation_rx_next(), guarded by the mutex. A frame takes
     * the queue's head if there is one, else the default
     * (e_rx_plan_take()). All zero after a reset.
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

    pthread_mutex_t	mutex;
    rsvc_t 		*rsvc;
    void               (*line_cb)(int line, void *args);
    void                *line_args;
    int 		state;
    bool                irq;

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

    /* Set the first time the medium server cannot be reached. A running
     * simulation ends by taking the server down while its nodes are
     * still going, so this is the ordinary end of a run: it is said once
     * and then the model goes quiet, rather than a line per frame for
     * however long the node takes to notice it is over.
     */
    bool		medium_gone;

    /* The deadline thread. The chip meets a programmed time by counting
     * its own clock; the model has no tick to count, so it sleeps until
     * the host clock says the moment has come. One thread serves every
     * deadline: at most one send and one receive are ever outstanding.
     */
    pthread_t		timer;
    pthread_cond_t	timer_cond;
    bool		timer_running;
    bool		timer_stop;
    struct e_deadline	deadline[E_DEADLINE_COUNT];
    uint64_t		deadline_seq;

    /* The IRQ thread, which is the only caller of line_cb. A rising edge
     * is raised on whichever thread changed the status: the rsvc reader
     * (a frame, a completion), the deadline thread, or the host's own,
     * inside its SPI write. Called there, a line_cb that ran the driver
     * would block the reader on a reply only the reader can read, or
     * re-enter the driver from its own SPI call. So e_irq_fire() only
     * counts the edge into irq_pending, and this thread takes them one
     * at a time and calls line_cb for each, in order, with no lock held,
     * as a port's IRQ thread does. An edge carries nothing but its
     * occurrence, so a count is the whole queue.
     *
     * Guarded by irq_mutex, which is never held across line_cb and
     * never taken with the model's mutex held.
     */
    pthread_t		irq_thread;
    pthread_mutex_t	irq_mutex;
    pthread_cond_t	irq_cond;
    unsigned		irq_pending;
    bool		irq_stop;
    /* For dw1000_emulation_irq_drain(): set while line_cb runs, and
     * irq_drained broadcast each time the thread runs out of edges.
     */
    bool		irq_busy;
    pthread_cond_t	irq_drained;
#if defined(DW1000_EMULATION_TEST_HOOKS)
    /* dw1000_emulation_timer_hold(), guarded by the mutex. The thread
     * waits on timer_cond while it holds; timer_held_cond is the
     * test's, to learn that a deadline is held.
     */
    bool		timer_hold;
    bool		timer_held;
    pthread_cond_t	timer_held_cond;
    /* Deadline actions run to their end since the model was created,
     * for dw1000_emulation_timer_wait_actions(); guarded by the mutex,
     * and broadcast on timer_held_cond.
     */
    unsigned		timer_actions;
    /* Deadlines taken out of their slot, guarded by the mutex: an action
     * is in flight, its hold gap included, while this is ahead of
     * timer_actions. For dw1000_emulation_settle().
     */
    unsigned		timer_taken;
#endif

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
     * names this send. Guarded by the mutex.
     */
    uint32_t			tx_seq;
    uint64_t			tx_rawst;	/* RMARKER, from DX_TIME  */
    uint64_t			tx_start;	/* ... less Ton, 64 bits  */
    uint64_t			tx_rmarker;	/* tx_start plus Ton      */
    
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



#define TRACE_ENTER(fmt, ...)						\
    EMU_DEBUG("--> %s" fmt, __FUNCTION__, __VA_ARGS__);

#define TRACE_LEAVE() EMU_DEBUG("<-- %s", __func__);


/* The interrupt line, in two halves. e_irq_update() recomputes IRQS from
 * SYS_STATUS and SYS_MASK and reports whether the line just went from low
 * to high; it touches registers, so it runs with the model's mutex held.
 * e_irq_fire() hands that edge to the IRQ thread, and is called with the
 * mutex *released*: it takes the IRQ thread's own lock, and the two are
 * never nested.
 */
static bool e_irq_update(struct dw1000_emulation *e);
static void e_irq_fire(struct dw1000_emulation *e);
static void *e_irq_thread(void *args);


E_DEFINE_PASSTHROUGH(SYS_STATUS, 0xff, 0x1b, 0xff, 0xff, 0xff);

/* The swinging bits of SYS_STATUS: the four of UM table 7, the ones the
 * passthrough mask above leaves out of the write that reaches both sets.
 * All four live in byte 1 of the register, which is what lets a host
 * read or write be patched a byte at a time below.
 */
#define E_MSK_SYS_STATUS_SWING						\
    (DW1000_FLG_SYS_STATUS_LDEDONE | DW1000_FLG_SYS_STATUS_RXDFR |	\
     DW1000_FLG_SYS_STATUS_RXFCG   | DW1000_FLG_SYS_STATUS_RXFCE)

#define E_SYS_STATUS_SWING_BYTE	1

_Static_assert((E_MSK_SYS_STATUS_SWING & ~(0xffu << (8 * E_SYS_STATUS_SWING_BYTE))) == 0,
	       "the swinging bits are confined to one byte of SYS_STATUS");

_Static_assert(sizeof(struct dw1000_driver_iopkt) <= RSVC_DATA_MAXLEN,
	       "the largest packet fits an rsvc datagram");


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
E_DEFINE_ACCESS(DIAG,       E_ACCESS(   4, SRW  ),  // 0x00 EVC_CTRL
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
		            E_ACCESS(   2,  RW  )); // 0x24 DIAG_TMC
E_DEFINE_ACCESS(PMSC,       E_ACCESS(   4,  RW  ),  // 0x00 PMSC_CTRL0
		            E_ACCESS(   4,  RW  ),  // 0x04 PMSC_CTRL1
		            E_ACCESS(   4, NONE ),  // 0x08 PMSC_RES1
		            E_ACCESS(   1,  RW  ),  // 0x0C PMSC_SNOZT
		            E_ACCESS(   3, NONE ),  // - (Undocumented)
		            E_ACCESS(  22, NONE ),  // 0x10 PMSC_RES2
		            E_ACCESS(   2,  RW  ),  // 0x26 PMSC_TXSEQ
		            E_ACCESS(   4,  RW  )); // 0X28 PMSC_LEDC


    
void rsvc_uwb_handler(rsvc_t *rsvc, uint16_t type,
		      void *data, size_t length, void *args);


/*-- Frame check sequence ----------------------------------------------*/

/* The 802.15.4 FCS, which the chip appends on transmission and checks on
 * reception, and the driver has none of its own.
 * From zephyr lib/crc/crc16_sw.c
 */
static uint16_t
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


/*-- The clock ---------------------------------------------------------*/

/* Device time from the host clock.
 *
 * DW1000_TIME_CLOCK_HZ is 63 897 600 000, so the seconds term overflows
 * 64 bits long before the epoch reaches 2026. That is deliberate and
 * harmless: unsigned multiplication wraps modulo 2^64, 2^40 divides
 * 2^64, so masking the wrapped product to 40 bits gives exactly the same
 * answer as reducing the true product. The Ruby server computes
 * `(Time.now.to_r * DW1000_HZ).to_i & MASK` in arbitrary precision and
 * lands on the same number.
 *
 * The sub-second term is folded differently only to keep it in range:
 * DW1000_TIME_CLOCK_HZ / 10^9 is 638976/10^4 exactly, and nanoseconds
 * times 638976 cannot overflow. Truncating there matches the server's
 * floor, since the seconds term is a whole number of ticks.
 */
static uint64_t e_real_now(void *arg) {
    struct timespec ts;

    (void)arg;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0)
	EMU_FATAL("clock_gettime(CLOCK_REALTIME) failed");

    return ((uint64_t)ts.tv_sec * DW1000_TIME_CLOCK_HZ)
	 + ((uint64_t)ts.tv_nsec * 638976ull) / 10000ull;
}

/* Waits on CLOCK_REALTIME, the clock now() counts, so that a step of the
 * host clock moves both.
 */
static int e_real_wait_until(void *arg, pthread_cond_t *cond,
			     pthread_mutex_t *mutex, uint64_t at) {
    int64_t ticks = (int64_t)(at - e_real_now(arg));
    if (ticks <= 0)
	return ETIMEDOUT;

    struct timespec until;
    clock_gettime(CLOCK_REALTIME, &until);
    uint64_t ns = (uint64_t)((ticks * 10000ull) / 638976ull);
    until.tv_sec  += (time_t)(ns / 1000000000ull);
    until.tv_nsec += (long)  (ns % 1000000000ull);
    if (until.tv_nsec >= 1000000000L) {
	until.tv_nsec -= 1000000000L;
	until.tv_sec  += 1;
    }
    return pthread_cond_timedwait(cond, mutex, &until);
}

static const struct dw1000_emulation_clock e_real_clock = {
    .now        = e_real_now,
    .wait_until = e_real_wait_until,
    .arg        = NULL,
};

/* The installed clock: process-wide, and changed only while no model
 * exists, so the threads of a model read it without a lock.
 */
static const struct dw1000_emulation_clock *e_clock = &e_real_clock;
static atomic_int e_models;		/* models created and not destroyed */

void dw1000_emulation_clock_set(const struct dw1000_emulation_clock *clock) {
    if (atomic_load(&e_models) != 0)
	EMU_FATAL("the clock cannot change while a model exists");
    if (clock != NULL && (clock->now == NULL || clock->wait_until == NULL))
	EMU_FATAL("a clock needs both now() and wait_until()");

    e_clock = (clock != NULL) ? clock : &e_real_clock;
}

static uint64_t e_clock_full(void) {
    return e_clock->now(e_clock->arg);
}

uint64_t dw1000_emulation_clock(void) {
    return e_clock_full() & E_CLOCK_MASK;
}

/* A real-time bound @p timeout_ms from now, on CLOCK_REALTIME, the clock
 * pthread_cond_timedwait() counts by default.
 */
static void e_until_ms(uint32_t timeout_ms, struct timespec *until) {
    clock_gettime(CLOCK_REALTIME, until);
    until->tv_sec  += (time_t)(timeout_ms / 1000u);
    until->tv_nsec += (long)(timeout_ms % 1000u) * 1000000L;
    if (until->tv_nsec >= 1000000000L) {
	until->tv_nsec -= 1000000000L;
	until->tv_sec  += 1;
    }
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/*-- The test clock ----------------------------------------------------*/

/* Real time until frozen; frozen, it moves only by advance. Thawed again,
 * it runs on from where it stood, so it stays behind real time by what
 * the freeze held back less what was advanced: `behind`, kept modulo
 * 2^64 like every other tick count here.
 *
 * A model's deadline thread waits on its own condition variable under
 * its own mutex, and a frozen clock has no timeout to end that wait: so
 * each wait is registered for its duration, and advance and thaw wake
 * every registered one. The wake takes the waiter's mutex, which the
 * waiter holds from reading the time until its wait releases it, so a
 * change of time cannot fall between the two and be missed.
 *
 * Lock order: a model's mutex, then e_test.lock. Advance and thaw drop
 * e_test.lock before taking a model's, so they copy the waiters out
 * first: at most one per model, since only the deadline thread waits.
 */
#define E_TEST_WAITERS_MAX	16

struct e_test_waiter {
    pthread_cond_t	 *cond;
    pthread_mutex_t	 *mutex;
    struct e_test_waiter *next;
};

static struct {
    pthread_mutex_t	  lock;
    bool		  frozen;
    uint64_t		  at;		/* the time, while frozen */
    uint64_t		  behind;	/* real less this clock, running */
    struct e_test_waiter *waiters;	/* on the waiters' stacks */
} e_test = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
};

struct e_test_wake {
    pthread_cond_t	*cond;
    pthread_mutex_t	*mutex;
};

/* e_test.lock must be held. */
static uint64_t e_test_now_locked(void) {
    return e_test.frozen ? e_test.at : e_real_now(NULL) - e_test.behind;
}

static uint64_t e_test_now(void *arg) {
    uint64_t now;

    (void)arg;
    pthread_mutex_lock(&e_test.lock);
    now = e_test_now_locked();
    pthread_mutex_unlock(&e_test.lock);
    return now;
}

static int e_test_wait_until(void *arg, pthread_cond_t *cond,
			     pthread_mutex_t *mutex, uint64_t at) {
    struct e_test_waiter self = { .cond = cond, .mutex = mutex };
    bool                 frozen;
    uint64_t             now, behind;
    int                  rc;

    pthread_mutex_lock(&e_test.lock);
    frozen         = e_test.frozen;
    now            = e_test_now_locked();
    behind         = e_test.behind;
    self.next      = e_test.waiters;
    e_test.waiters = &self;
    pthread_mutex_unlock(&e_test.lock);

    if ((int64_t)(at - now) <= 0)
	rc = ETIMEDOUT;
    else if (frozen)
	rc = pthread_cond_wait(cond, mutex);
    else
	rc = e_real_wait_until(arg, cond, mutex, at + behind);

    pthread_mutex_lock(&e_test.lock);
    for (struct e_test_waiter **w = &e_test.waiters; *w != NULL;
	 w = &(*w)->next) {
	if (*w == &self) {
	    *w = self.next;
	    break;
	}
    }
    pthread_mutex_unlock(&e_test.lock);

    return rc;
}

static const struct dw1000_emulation_clock e_test_clock = {
    .now        = e_test_now,
    .wait_until = e_test_wait_until,
    .arg        = NULL,
};

const struct dw1000_emulation_clock *dw1000_emulation_clock_test(void) {
    return &e_test_clock;
}

/* Takes e_test.lock, and refuses a call that would do nothing: the test
 * clock not installed, or not in the state @p frozen names.
 */
static void e_test_enter(bool frozen, const char *what) {
    if (e_clock != &e_test_clock)
	EMU_FATAL("%s: the test clock is not installed", what);
    pthread_mutex_lock(&e_test.lock);
    if (e_test.frozen != frozen)
	EMU_FATAL("%s: the test clock is %s", what,
		  e_test.frozen ? "frozen" : "running");
}

/* Copies the waiters out; e_test.lock must be held. */
static size_t e_test_waiters(struct e_test_wake *wake) {
    size_t n = 0;

    for (struct e_test_waiter *w = e_test.waiters; w != NULL; w = w->next) {
	if (n == E_TEST_WAITERS_MAX)
	    EMU_FATAL("more than %d threads wait on the test clock",
		      E_TEST_WAITERS_MAX);
	wake[n].cond  = w->cond;
	wake[n].mutex = w->mutex;
	n++;
    }
    return n;
}

/* Wakes what e_test_waiters() copied; e_test.lock must not be held. */
static void e_test_wake_all(const struct e_test_wake *wake, size_t n) {
    for (size_t i = 0; i < n; i++) {
	pthread_mutex_lock(wake[i].mutex);
	pthread_cond_broadcast(wake[i].cond);
	pthread_mutex_unlock(wake[i].mutex);
    }
}

void dw1000_emulation_clock_freeze(void) {
    e_test_enter(false, "freeze");
    e_test.at     = e_test_now_locked();
    e_test.frozen = true;
    pthread_mutex_unlock(&e_test.lock);
}

void dw1000_emulation_clock_advance(uint64_t ticks) {
    struct e_test_wake wake[E_TEST_WAITERS_MAX];
    size_t             n;

    e_test_enter(true, "advance");
    e_test.at += ticks;
    n = e_test_waiters(wake);
    pthread_mutex_unlock(&e_test.lock);

    e_test_wake_all(wake, n);
}

void dw1000_emulation_clock_thaw(void) {
    struct e_test_wake wake[E_TEST_WAITERS_MAX];
    size_t             n;

    e_test_enter(true, "thaw");
    e_test.behind = e_real_now(NULL) - e_test.at;
    e_test.frozen = false;
    n = e_test_waiters(wake);
    pthread_mutex_unlock(&e_test.lock);

    /* An untimed wait begun while frozen goes back to a timed one. */
    e_test_wake_all(wake, n);
}
#endif

/* The next moment at which the 40-bit counter will read @p at, as a
 * 64-bit tick count.
 *
 * A programmed time is 40 bits, so on its own it says nothing about
 * which of the counter's 17.2-second laps is meant, and the chip
 * answers that the same way every time: the next one. UM 3.3 makes the
 * consequence explicit, that a host which programs a time just gone by
 * "has to complete almost a whole clock count period before the start
 * time is reached", and that this is what HPDWARN exists to warn about.
 *
 * Deadlines are therefore carried at 64 bits, where that lap is not in
 * doubt. The wider counter has itself wrapped since the epoch, which
 * costs nothing: differences are exact modulo 2^64, so any interval
 * shorter than about three years subtracts correctly.
 */
static uint64_t e_clock_forward(uint64_t now_full, uint64_t at) {
    return now_full + (((at & E_CLOCK_MASK) - (now_full & E_CLOCK_MASK))
		       & E_CLOCK_MASK);
}


/*-- The double receive buffer -----------------------------------------*/

/* Publish the two buffer pointers into SYS_STATUS.
 *
 * HSRBP and ICRBP are bits 30 and 31, which the passthrough mask puts
 * outside the swinging part of SYS_STATUS, so one write reaches both
 * sets and a host reads the same answer whichever set it is on. The
 * mutex must be held.
 */
static void e_dblbuff_publish(struct dw1000_emulation *e) {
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
static void e_dblbuff_toggle_host(struct dw1000_emulation *e) {
    e->rbp_host = !e->rbp_host;
    if (e->pending > 0)
	e->pending--;

    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_RXOVRR);
    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);

    e_dblbuff_publish(e);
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
static void e_dblbuff_advance_ic(struct dw1000_emulation *e) {
    if (!e->dblbuff)
	return;

    e->rbp_ic = !e->rbp_ic;
    e->pending++;
    e_dblbuff_publish(e);
    EMU_DEBUG("dblbuff: frame taken, ic now on set %d (host %d, %u pending)",
	      e->rbp_ic, e->rbp_host, e->pending);
}


/*-- Deadlines ---------------------------------------------------------*/

/* Arm, disarm, and wait. Every one of these needs the model's mutex held
 * by the caller; the thread itself drops it only to run an action.
 */
static void e_deadline_arm(struct dw1000_emulation *e, int which,
			   uint64_t at, uint64_t arg);
static void e_deadline_disarm(struct dw1000_emulation *e, int which);
static void e_deadline_disarm_all(struct dw1000_emulation *e);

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
#define E_STATE_RX_WAIT		10	/* RXDLYE armed, DX_TIME not reached */

static char *e_state[] = {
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
    

#define E_GET_STATE_STR(e)						\
    (e_state[E_GET_STATE(e)])

#define E_IS_STATE(e, _state)						\
    ((e)->state == E_STATE_##_state)

#define E_GET_STATE(e)							\
    ((e)->state)

#define E_SET_STATE(e, _state)						\
    do {								\
	EMU_DEBUG("changing state from %s to " #_state " (%s)",	\
		    E_GET_STATE_STR(e), __func__);			\
	(e)->state = E_STATE_##_state;					\
    } while(0)


/*-- The chip's flags of its last reception ----------------------------*/

/* DW1000.md, "With the buffer pointers aligned, the swinging status bits
 * are the chip's flags, not the buffer's" (measured on rpi-c and
 * rpi-d, double buffered with RXAUTR clear). One of its three
 * observations is modelled here, the third: with the two pointers on
 * one buffer the host reads the chip's own flags. Of the other two, the
 * clear that takes with the receiver off is what the register sets
 * already did, and the clear that does not take with the receiver on is
 * not modelled at all (port/emulation/README.md, "Still not modelled").
 *
 * The record is set where a reception completes, cleared on every
 * receiver turn-on, and read at the host's own access: a status write,
 * a TRXOFF and an HRBPT all leave it alone. It is deliberately not put
 * into either register set. Writing it into storage would make the
 * chip's flags part of a buffer's latch, which is the very thing the
 * measurement says they are not, and would carry them into IRQS, whose
 * behaviour with the pointers aligned nothing measured.
 *
 * The mutex must be held for all three.
 */
static void e_rx_live_set(struct dw1000_emulation *e, uint32_t sys_status) {
    e->rx_live = sys_status & E_MSK_SYS_STATUS_SWING;
}

static void e_rx_live_clear(struct dw1000_emulation *e) {
    e->rx_live = 0;
}

/* What a host read of SYS_STATUS shows in those bits.
 *
 * With the pointers on one buffer and nothing outstanding they are the
 * record, whatever the set the host is on holds; the rest of the word,
 * and every access with the pointers apart, is the storage as before.
 * Patched in the bytes on their way out rather than in the storage
 * itself, for the reason above. @p offset and @p length are the host's,
 * so a read of part of the register is covered too.
 *
 * "Nothing outstanding" is what the measured case is: the IC parked on
 * the buffer a toggle has just released, no frame waiting to be read.
 * The other way the two pointers come together is the wrap-around of UM
 * 4.3.5, both buffers held by the host and the IC back where it started
 * (`pending` 2); there the set the host is on is that buffer's own latch
 * and must read as such, or the frame waiting in it could never be seen.
 */
static void e_status_live_view(struct dw1000_emulation *e, size_t offset,
			       uint8_t *data, size_t length) {
    if (!e->dblbuff || (e->rbp_host != e->rbp_ic) || (e->pending != 0))
	return;
    if ((offset > E_SYS_STATUS_SWING_BYTE) ||
	((offset + length) <= E_SYS_STATUS_SWING_BYTE))
	return;

    const uint8_t mask = (uint8_t)(E_MSK_SYS_STATUS_SWING >>
				   (8 * E_SYS_STATUS_SWING_BYTE));
    const uint8_t live = (uint8_t)(e->rx_live >>
				   (8 * E_SYS_STATUS_SWING_BYTE));
    uint8_t      *byte = &data[E_SYS_STATUS_SWING_BYTE - offset];

    *byte = (uint8_t)((*byte & ~mask) | (live & mask));
}


/*-- Airtime and timing constants --------------------------------------*/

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

/* One RX_FWTO unit, in device clock ticks.
 *
 * UM 7.2.14: "the exact unit is 512 counts of the fundamental 499.2 MHz
 * UWB clock, or 1.026 us". 512 chips times 128 ticks per chip.
 */
#define E_TICKS_PER_FWTO	(512 * 128)

/* The transmitter power-up time.
 *
 * UM 3.3 puts it at "a few microseconds" and gives no number; it is what
 * separates a delayed send that goes out cleanly from one that raises
 * TXPUTE, its preamble truncated while the transmitter comes up. Five
 * microseconds is this model's choice, not the manual's.
 */
#define E_TX_POWERUP_TICKS	((uint64_t)DW1000_USEC_TO_CLOCK(5))


/*-- HPDWARN and TXPUTE ------------------------------------------------*/

/* Both are conditions, not events, and the model must not latch them.
 *
 * UM 7.2.17 on HPDWARN: "READ ONLY. It will clear when the delayed TX/RX
 * is cancelled or when the delay remaining is no longer greater than
 * half a period of the system clock." And on TXPUTE: "READ ONLY. It will
 * clear as soon as the DW1000 begins to send preamble, (or if the DW1000
 * is returned to idle)."
 *
 * So neither is set once and left; each is recomputed from how far the
 * armed operation still is from starting, which is what makes a
 * cancelled operation clear HPDWARN by itself (TRXOFF disarms, nothing
 * is pending, the bit reads zero), and what makes a marginal delay stop
 * warning once the counter has caught up with it.
 *
 * That the deadline is carried at 64 bits is what makes this expressible:
 * "more than half a period away" is a real distance here, where at 40
 * bits it would be indistinguishable from "just behind us".
 *
 * Called before anything reads SYS_STATUS. The mutex must be held.
 */
static void e_status_derived(struct dw1000_emulation *e) {
    uint64_t now      = e_clock_full();
    uint64_t sys_stat = E_REG_IC_READ40_KEY(e, SYS_STATUS);
    bool     hpdwarn  = false;
    bool     txpute   = false;
    int64_t  togo     = 0;
    bool     pending  = false;

    if (E_IS_STATE(e, TX_WAIT) && e->deadline[E_DEADLINE_TX].armed) {
	togo    = (int64_t)(e->tx_start - now);
	pending = true;
    } else if (E_IS_STATE(e, RX_WAIT) && e->deadline[E_DEADLINE_RX].armed) {
	togo    = (int64_t)(e->deadline[E_DEADLINE_RX].at - now);
	pending = true;
    }

    if (pending) {
	// "more than half a period of the system clock away"
	hpdwarn = togo > (int64_t)(1ull << (DW1000_TIME_CLOCK_BITS - 1));

	/* The transmitter is powering up: past the command, not yet at
	 * the start of preamble, and with less than the power-up time to
	 * go. The manual notes a host is unlikely ever to catch this,
	 * the window being a few symbol times; it is just as narrow here.
	 */
	txpute = E_IS_STATE(e, TX_WAIT) && !hpdwarn &&
	         (togo > 0) && ((uint64_t)togo < E_TX_POWERUP_TICKS);
    }

    if (hpdwarn) DW1000_SET_FLG(sys_stat, SYS_STATUS_HPDWARN);
    else         DW1000_CLR_FLG(sys_stat, SYS_STATUS_HPDWARN);
    if (txpute)  DW1000_SET_FLG(sys_stat, SYS_STATUS_TXPUTE);
    else         DW1000_CLR_FLG(sys_stat, SYS_STATUS_TXPUTE);

    E_REG_IC_WRITE40_KEY(e, sys_stat, SYS_STATUS);
}






/*-- The deadline thread -----------------------------------------------*/

/* What a deadline does when it comes due. Called with the model's mutex
 * released, because two of the three end up in a blocking socket call.
 */
static void e_deadline_fire_tx  (struct dw1000_emulation *e, uint64_t seq);
static void e_deadline_fire_rx  (struct dw1000_emulation *e, uint64_t seq);
static void e_deadline_fire_lde (struct dw1000_emulation *e, uint64_t seq);
static void e_deadline_fire_rxto(struct dw1000_emulation *e, uint64_t seq,
				 uint64_t flag);

/* Is the deadline this action was dequeued from still the one that is
 * current? False if the slot has been cancelled or re-armed since,
 * which means the host cancelled the operation (and perhaps started
 * another) while the action was on its way. The mutex must be held.
 */
static bool e_deadline_current(struct dw1000_emulation *e, int which,
			       uint64_t seq) {
    return !e->deadline[which].armed && (e->deadline[which].seq == seq);
}

/* Arm a deadline. The mutex must be held. Re-arming a slot replaces what
 * was there: the chip's timeouts are counters, not a queue.
 */
static void e_deadline_arm(struct dw1000_emulation *e, int which,
			   uint64_t at, uint64_t arg) {
    DW1000_ASSERT(which >= 0 && which < E_DEADLINE_COUNT,
		  "deadline index in range");
    e->deadline[which].armed = true;
    e->deadline[which].at    = at;
    e->deadline[which].arg   = arg;
    e->deadline[which].seq   = ++e->deadline_seq;
    pthread_cond_signal(&e->timer_cond);
}

/* Cancel a deadline. The mutex must be held.
 *
 * The stamp is bumped as well as the flag cleared: the timer thread
 * takes a due deadline out of its slot and runs the action with the
 * mutex dropped, so a slot can be cancelled while its action is on its
 * way, and only the stamp can say so. An LDE run is exactly that case
 * (the TRXOFF that cuts it is what the driver issues before its own
 * send), and a cut that let the run finish anyway would not be a cut;
 * a receive timeout taken just as a frame stops it, or as TRXOFF ends
 * the session, would otherwise fire into the next one. The timer
 * thread's own take clears the flag alone, since its action carries
 * the stamp it took.
 */
static void e_deadline_disarm(struct dw1000_emulation *e, int which) {
    DW1000_ASSERT(which >= 0 && which < E_DEADLINE_COUNT,
		  "deadline index in range");
    e->deadline[which].armed = false;
    e->deadline[which].seq   = ++e->deadline_seq;
}

/* Everything programmed is off the books: what TRXOFF and the reset do,
 * each slot cancelled as e_deadline_disarm() does it.
 */
static void e_deadline_disarm_all(struct dw1000_emulation *e) {
    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	e_deadline_disarm(e, i);
    }
}

/* The medium server answered a call. Clears the unreachable latch, so
 * that a server which stalls once and recovers is reported once per
 * spell rather than once ever.
 */
static void e_medium_ok(struct dw1000_emulation *e) {
    /* medium_gone is guarded by the mutex, the read included: an
     * unlocked test races e_medium_lost()'s write.
     */
    pthread_mutex_lock(&e->mutex);
    e->medium_gone = false;
    pthread_mutex_unlock(&e->mutex);
}

/* The medium server is unreachable.
 *
 * Returns true the first time, so the caller can say so once. Takes the
 * mutex itself: the callers are the paths that talk to the server, and
 * those run with it released.
 */
static bool e_medium_lost(struct dw1000_emulation *e) {
    bool first;

    pthread_mutex_lock(&e->mutex);
    first = !e->medium_gone;
    e->medium_gone = true;


    /* Nothing is on the air any more, and nothing is going to complete.
     * Say so in the model's own state rather than leaving it in TX or RX
     * waiting for a report that cannot arrive, and drop the deadlines
     * with it.
     */
    e_deadline_disarm_all(e);
    E_SET_STATE(e, IDLE);
    pthread_mutex_unlock(&e->mutex);

    return first;
}


/* The earliest armed deadline, or -1. "Earliest" is on the 40-bit clock,
 * so it is the smallest non-negative distance from now and not the
 * smallest number.
 */
static int e_deadline_next(struct dw1000_emulation *e, uint64_t now_full) {
    int     best  = -1;
    int64_t bestd = 0;

    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	if (!e->deadline[i].armed)
	    continue;
	int64_t d = (int64_t)(e->deadline[i].at - now_full);
	if (best < 0 || d < bestd) {
	    best  = i;
	    bestd = d;
	}
    }
    return best;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* The gap between taking a due deadline and running its action, kept
 * open for as long as dw1000_emulation_timer_hold() asks. The mutex
 * must be held; the wait releases it, as the action does, so the host
 * may cancel the operation in the gap.
 */
static void e_timer_hold_gap(struct dw1000_emulation *e) {
    if (!e->timer_hold)
	return;

    e->timer_held = true;
    pthread_cond_broadcast(&e->timer_held_cond);
    while (e->timer_hold && !e->timer_stop)
	pthread_cond_wait(&e->timer_cond, &e->mutex);
    e->timer_held = false;
}
#endif

/* The thread. It owns nothing: it waits for the earliest armed deadline,
 * disarms it, and runs its action with the mutex dropped.
 */
static void *e_timer_thread(void *args) {
    struct dw1000_emulation *e = args;

    pthread_mutex_lock(&e->mutex);
    while (!e->timer_stop) {
	uint64_t now  = e_clock_full();
	int      next = e_deadline_next(e, now);

	if (next < 0) {
	    // Nothing armed: sleep until something is, or until shutdown.
	    pthread_cond_wait(&e->timer_cond, &e->mutex);
	    continue;
	}

	int64_t ticks = (int64_t)(e->deadline[next].at - now);
	if (ticks > 0) {
	    /* Not yet. Sleep on the clock the deadline is expressed in,
	     * until signalled or until it reaches the deadline.
	     */
	    e_clock->wait_until(e_clock->arg, &e->timer_cond, &e->mutex,
				e->deadline[next].at);
	    // Re-derive everything: the slot may have been disarmed.
	    continue;
	}

	/* Due. Take it out of the way, and carry its stamp to the action.
	 *
	 * The action has to drop the mutex (two of the three end up in
	 * a blocking socket call), and the host can do anything in that
	 * gap, including a TRXOFF that cancels this operation and a fresh
	 * command that starts another one. Checking the model's state is
	 * not enough to tell those apart: a receive cancelled and
	 * immediately re-enabled is in state RX either way, and the stale
	 * timeout would fire into the new session. The stamp is what
	 * distinguishes them, the slot being restamped on every arm.
	 */
	uint64_t arg = e->deadline[next].arg;
	uint64_t seq = e->deadline[next].seq;
	/* Taken, not cancelled: the flag alone, so the stamp carried to
	 * the action stays current until something cancels the slot. */
	e->deadline[next].armed = false;
#if defined(DW1000_EMULATION_TEST_HOOKS)
	e->timer_taken++;
	e_timer_hold_gap(e);
#endif

	pthread_mutex_unlock(&e->mutex);
	switch (next) {
	case E_DEADLINE_TX:   e_deadline_fire_tx  (e, seq);      break;
	case E_DEADLINE_RX:   e_deadline_fire_rx  (e, seq);      break;
	case E_DEADLINE_RXTO: e_deadline_fire_rxto(e, seq, arg); break;
	case E_DEADLINE_LDE:  e_deadline_fire_lde (e, seq);      break;
	default:              EMU_FATAL("unknown deadline %d", next);
	}
	pthread_mutex_lock(&e->mutex);
#if defined(DW1000_EMULATION_TEST_HOOKS)
	e->timer_actions++;
	pthread_cond_broadcast(&e->timer_held_cond);
#endif
    }
    pthread_mutex_unlock(&e->mutex);

    return NULL;
}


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

void e_reg_write(struct dw1000_emulation *e, int idx, size_t offset,
		 uint8_t *data, size_t length, bool system) {
    e_reg_sanitize(e, idx, length, offset);

    struct e_register *reg        = E_REG(e, idx);
    int                side       = E_SWINGSET(e, system);
    uint8_t           *reg_data_c = reg->data[side];
    uint8_t           *reg_data_o = reg->data[(side + 1) % 2];
    size_t             reg_start  = 0;
    size_t             reg_end    = offset + length;
    int                seg_idx    = 0;

    // Find first segment containing the offset
    for (seg_idx = 0 ; reg->access[seg_idx].length ; seg_idx++) {
	if (offset < reg_start + reg->access[seg_idx].length)
	    break;
	reg_start += reg->access[seg_idx].length;
    }

    // Sanity check (should already be catched by e_reg_sanitize())
    if (reg->access[seg_idx].length == 0)
	EMU_FATAL("offset outside register size"
		    " (register 0x%02x)", idx);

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
    int                seg_idx   = 0;

    // Find first segment containing the offset
    for (seg_idx = 0 ; reg->access[seg_idx].length ; seg_idx++) {
	if (offset < reg_start + reg->access[seg_idx].length)
	    break;
	reg_start += reg->access[seg_idx].length;
    }

    // Sanity check (should already be catched by e_reg_sanitize())
    if (reg->access[seg_idx].length == 0)
	EMU_FATAL("offset outside register size"
		    " (register 0x%02x)", idx);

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



struct dw1000_emulation *
dw1000_emulation_create(rsvc_t *rsvc,
			void (*line_cb)(int line, void *args), void *line_args) {
    struct dw1000_emulation *e = calloc(1, sizeof(struct dw1000_emulation));
    if (e == NULL)
	EMU_FATAL("out of memory allocating the emulation");

    atomic_fetch_add(&e_models, 1);
    pthread_mutex_init(&e->mutex, NULL);
    pthread_cond_init(&e->timer_cond, NULL);
    pthread_mutex_init(&e->irq_mutex, NULL);
    pthread_cond_init(&e->irq_cond, NULL);
    pthread_cond_init(&e->irq_drained, NULL);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    pthread_cond_init(&e->timer_held_cond, NULL);
#endif

    e->rsvc      = rsvc;
    e->line_cb   = line_cb;
    e->line_args = line_args;
   
    E_SET_STATE(e, OFF);
    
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

    E_REG_ATTACH(e, EUI,         TODO);
    E_REG_ATTACH(e, PANADR,      TODO);
    E_REG_ATTACH(e, SYS_STATE,   SINGLE);
    E_REG_ATTACH(e, RX_SNIFF,    TODO);
    E_REG_ATTACH(e, ACK_RESP_T,  TODO);
    E_REG_ATTACH(e, ACC_MEM,     SINGLE); // read through e_acc_read()
    E_REG_ATTACH(e, DIAG,        TODO);
    
    
    e->reg[DW1000_REG_SYS_STATUS].passthrough = reg_p_SYS_STATUS;
    e->reg[DW1000_REG_SYS_STATUS].readonly    = reg_ro_SYS_STATUS;
    
    dw1000_emulation_reset(e);

    if (!rsvc_register(e->rsvc, RSVC_UWB_IO, rsvc_uwb_handler, e)) {
	EMU_FATAL("failed to register RSVC callback");
    }

    /* Last, so that nothing the threads can reach is still being built.
     * Each idles on its condition variable until it has work: a deadline
     * armed, an edge counted. An edge raised by a frame the reader
     * delivers before then is counted and waits for the IRQ thread.
     */
    if (pthread_create(&e->irq_thread, NULL, e_irq_thread, e) != 0)
	EMU_FATAL("failed to start the IRQ thread");
    if (pthread_create(&e->timer, NULL, e_timer_thread, e) != 0)
	EMU_FATAL("failed to start the deadline thread");
    e->timer_running = true;

    return e;
}

void dw1000_emulation_stop(struct dw1000_emulation *e) {
    if ((e == NULL) || !e->timer_running)
	return;

    pthread_mutex_lock(&e->mutex);
    e_deadline_disarm_all(e);
    e->timer_stop = true;
    pthread_cond_signal(&e->timer_cond);
    pthread_mutex_unlock(&e->mutex);

    pthread_join(e->timer, NULL);

    /* After the deadline thread, whose last action may raise an edge:
     * that edge and any still counted are dropped, and once the join
     * returns no line_cb runs again.
     */
    pthread_mutex_lock(&e->irq_mutex);
    e->irq_stop = true;
    pthread_cond_signal(&e->irq_cond);
    pthread_mutex_unlock(&e->irq_mutex);

    pthread_join(e->irq_thread, NULL);
    e->timer_running = false;
}

void dw1000_emulation_destroy(struct dw1000_emulation *e) {
    if (e == NULL)
	return;

    /* Unregistered first: the reader calls rsvc_uwb_handler() with this
     * model as its argument, and rsvc_unregister() returns only once
     * no call is running, after which none starts. Nothing below can
     * then be reached through the connection, whichever order the
     * caller closes it in. Once rsvc_close() has run there is no
     * reader and this is a no-op.
     */
    rsvc_unregister(e->rsvc, RSVC_UWB_IO);

    /* The model's own threads, if the caller has not stopped them. */
    dw1000_emulation_stop(e);

    pthread_cond_destroy(&e->timer_cond);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    pthread_cond_destroy(&e->timer_held_cond);
#endif
    pthread_cond_destroy(&e->irq_cond);
    pthread_cond_destroy(&e->irq_drained);
    pthread_mutex_destroy(&e->irq_mutex);
    pthread_mutex_destroy(&e->mutex);
    free(e);
    atomic_fetch_sub(&e_models, 1);
}

/* dw1000_emulation_irq_drain(), bounded by @p until (CLOCK_REALTIME). */
static bool e_irq_drain_until(struct dw1000_emulation *e,
			      const struct timespec *until) {
    bool drained;

    pthread_mutex_lock(&e->irq_mutex);
    while (!e->irq_stop && (e->irq_busy || (e->irq_pending > 0))) {
	if (pthread_cond_timedwait(&e->irq_drained, &e->irq_mutex,
				   until) == ETIMEDOUT)
	    break;
    }
    drained = e->irq_stop || (!e->irq_busy && (e->irq_pending == 0));
    pthread_mutex_unlock(&e->irq_mutex);

    return drained;
}

bool dw1000_emulation_irq_drain(struct dw1000_emulation *e,
				uint32_t timeout_ms) {
    struct timespec until;

    e_until_ms(timeout_ms, &until);
    return e_irq_drain_until(e, &until);
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* Whether the deadline thread has nothing to do: no action taken and not
 * yet run to its end, and no armed deadline at or before now. It is then
 * parked, or about to park having found nothing due; either way it is
 * not inside rsvc_i(), which only an action calls from it. The mutex
 * must be held.
 */
static bool e_timer_quiet(struct dw1000_emulation *e) {
    if (!e->timer_running || e->timer_stop)
	return true;
    if (e->timer_taken != e->timer_actions)
	return false;

    uint64_t now = e_clock_full();
    for (int i = 0 ; i < E_DEADLINE_COUNT ; i++) {
	if (e->deadline[i].armed && ((int64_t)(e->deadline[i].at - now) <= 0))
	    return false;
    }
    return true;
}

/* e_timer_quiet(), waited for until @p until (CLOCK_REALTIME): the
 * thread broadcasts timer_held_cond at the end of every action.
 */
static bool e_timer_quiet_until(struct dw1000_emulation *e,
				const struct timespec *until) {
    bool quiet;

    pthread_mutex_lock(&e->mutex);
    while (!(quiet = e_timer_quiet(e))) {
	if (pthread_cond_timedwait(&e->timer_held_cond, &e->mutex,
				   until) == ETIMEDOUT) {
	    quiet = e_timer_quiet(e);
	    break;
	}
    }
    pthread_mutex_unlock(&e->mutex);

    return quiet;
}

bool dw1000_emulation_settle(struct dw1000_emulation *e,
			     uint32_t timeout_ms) {
    struct timespec until;

    e_until_ms(timeout_ms, &until);
    for (;;) {
	if (!e_timer_quiet_until(e, &until))
	    return false;
	if (!e_irq_drain_until(e, &until))
	    return false;

	/* The line callback may have run the driver, and the driver may
	 * have armed a deadline: both again, until one pass finds them
	 * quiet together. Taken one after the other, never nested, as
	 * the two locks always are.
	 */
	pthread_mutex_lock(&e->mutex);
	bool timer_quiet = e_timer_quiet(e);
	pthread_mutex_unlock(&e->mutex);

	pthread_mutex_lock(&e->irq_mutex);
	bool irq_quiet = e->irq_stop ||
			 (!e->irq_busy && (e->irq_pending == 0));
	pthread_mutex_unlock(&e->irq_mutex);

	if (timer_quiet && irq_quiet)
	    return true;

	/* A model kept busy pass after pass is not settling: the bound
	 * holds over the passes, not only inside each wait.
	 */
	struct timespec now;
	clock_gettime(CLOCK_REALTIME, &now);
	if ((now.tv_sec > until.tv_sec) ||
	    ((now.tv_sec == until.tv_sec) && (now.tv_nsec >= until.tv_nsec)))
	    return false;
    }
}
#endif

void dw1000_emulation_drop_next_start(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->mutex);
    e->drop_next_start = true;
    pthread_mutex_unlock(&e->mutex);
}

unsigned dw1000_emulation_rf_writes_in_send(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->mutex);
    unsigned count = e->rf_writes_in_send;
    pthread_mutex_unlock(&e->mutex);
    return count;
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
static void e_rx_plan_copy(struct e_rx_plan *to,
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
static const struct e_rx_plan *e_rx_plan_take(struct dw1000_emulation *e) {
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

    pthread_mutex_lock(&e->mutex);
    e_rx_plan_copy(&e->rx_default, plan);
    pthread_mutex_unlock(&e->mutex);
}

void dw1000_emulation_rx_next(struct dw1000_emulation *e,
			      const struct dw1000_emulation_rx_plan *plan) {
    e_rx_plan_check(plan);

    pthread_mutex_lock(&e->mutex);
    if (e->rx_queue_len >= E_RX_QUEUE_MAX) {
	pthread_mutex_unlock(&e->mutex);
	EMU_FATAL("receive plan queue full (%d plans)", E_RX_QUEUE_MAX);
    }
    unsigned tail = (e->rx_queue_head + e->rx_queue_len) % E_RX_QUEUE_MAX;
    e_rx_plan_copy(&e->rx_queue[tail], plan);
    e->rx_queue_len++;
    pthread_mutex_unlock(&e->mutex);
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_timer_hold(struct dw1000_emulation *e, bool hold) {
    pthread_mutex_lock(&e->mutex);
    e->timer_hold = hold;
    pthread_cond_signal(&e->timer_cond);
    pthread_mutex_unlock(&e->mutex);
}

bool dw1000_emulation_timer_wait_held(struct dw1000_emulation *e,
				      uint32_t timeout_ms) {
    struct timespec until;
    bool            held;

    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_sec  += (time_t)(timeout_ms / 1000u);
    until.tv_nsec += (long)(timeout_ms % 1000u) * 1000000L;
    if (until.tv_nsec >= 1000000000L) {
	until.tv_nsec -= 1000000000L;
	until.tv_sec  += 1;
    }

    pthread_mutex_lock(&e->mutex);
    while (!e->timer_held) {
	if (pthread_cond_timedwait(&e->timer_held_cond, &e->mutex,
				   &until) == ETIMEDOUT)
	    break;
    }
    held = e->timer_held;
    pthread_mutex_unlock(&e->mutex);

    return held;
}

unsigned dw1000_emulation_timer_actions(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->mutex);
    unsigned count = e->timer_actions;
    pthread_mutex_unlock(&e->mutex);
    return count;
}

bool dw1000_emulation_timer_wait_actions(struct dw1000_emulation *e,
					 unsigned count,
					 uint32_t timeout_ms) {
    struct timespec until;
    bool            ran;

    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_sec  += (time_t)(timeout_ms / 1000u);
    until.tv_nsec += (long)(timeout_ms % 1000u) * 1000000L;
    if (until.tv_nsec >= 1000000000L) {
	until.tv_nsec -= 1000000000L;
	until.tv_sec  += 1;
    }

    pthread_mutex_lock(&e->mutex);
    while (e->timer_actions < count) {
	if (pthread_cond_timedwait(&e->timer_held_cond, &e->mutex,
				   &until) == ETIMEDOUT)
	    break;
    }
    ran = e->timer_actions >= count;
    pthread_mutex_unlock(&e->mutex);

    return ran;
}
#endif

void dw1000_emulation_reset(struct dw1000_emulation *e) {
    /* Under the mutex, like every other writer of this state. A host can
     * drive the reset line at any moment, including while the rsvc
     * reader is copying a frame into RX_BUFFER or the deadline thread is
     * part way through an action, and memset-ing every register from
     * underneath either of those is a plain data race. Safe to take
     * during dw1000_emulation_create() too: nothing else exists yet to
     * hold it.
     */
    pthread_mutex_lock(&e->mutex);

    E_SET_STATE(e, IDLE);

    /* Whatever was programmed is gone with the rest. Without this a
     * delayed send armed before the reset would still fire afterwards,
     * into a model that has forgotten it.
     */
    e_deadline_disarm_all(e);
    e->tx_delayed = false;
    e->tx_rawst   = 0;
    e->tx_start   = 0;
    e->tx_rmarker = 0;
    e->tx_pktlen  = 0;

    /* The line is deasserted by the reset, and the model's memory of its
     * level has to go with it: a stale `true` here would swallow the
     * first rising edge after the reset, which is the one that says the
     * chip came back.
     */
    e->irq = false;

    /* Both pointers to set 0 and nothing outstanding. DIS_DRXB is part
     * of the reset SYS_CFG written below, so the model comes up single
     * buffered, which is what the chip does (UM 4.3.1).
     */
    e->dblbuff   = false;
    e->rbp_host = 0;
    e->rbp_ic   = 0;
    e->pending  = 0;

    // Nothing has been received, so there are no flags of a last one
    e_rx_live_clear(e);

    /* No receive plan survives the reset, queued or standing: a plan a
     * step forgot to take back must not follow the chip through a hard
     * reset.
     */
    memset(&e->rx_default, 0, sizeof(e->rx_default));
    e->rx_queue_head = 0;
    e->rx_queue_len  = 0;
    memset(&e->lde_rx_diag, 0, sizeof(e->lde_rx_diag));
    e->lde_rx_stamp = 0;
    e->lde_rx_rawst = 0;
    e->lde_crc_ok   = false;

    // Clear everything
    for (int i = 0 ; i < DW1000_COUNT_REGISTERS ; i++) {
	struct e_register *r = &e->reg[i];
	if ((r->data[0] != NULL))
	    memset(r->data[0], 0, r->size);
	if ((r->data[1] != NULL) &&
	    (r->data[1] != r->data[0]))
	    memset(r->data[1], 0, r->size);
    }

    E_REG_IC_WRITE32_KEY(e, 0xDECA0130, DEV_ID);
    
    uint32_t sys_cfg =
	DW1000_FLG_SYS_CFG_DIS_DRXB |
	DW1000_FLG_SYS_CFG_HIRQ_POL ;
    E_REG_IC_WRITE32_KEY(e, sys_cfg, SYS_CFG);

    uint32_t tx_fctrl =
	(127                    << DW1000_SFT_TX_FCTRL_TFLEN  ) |
	(DW1000_BITRATE_850KBPS << DW1000_SFT_TX_FCTRL_TXBR   ) |
	(DW1000_PRF_64MHZ       << DW1000_SFT_TX_FCTRL_TXPRF  ) |
	(DW1000_PLEN_1024       << DW1000_SFT_TX_FCTRL_TXPSR  ) |
	(0                      << DW1000_SFT_TX_FCTRL_TXBOFFS) ;
    E_REG_IC_WRITE32_KEY(e, tx_fctrl, TX_FCTRL);

    uint32_t chan_ctrl =
	(5 << DW1000_SFT_CHAN_CTRL_TX_CHAN) |
	(5 << DW1000_SFT_CHAN_CTRL_RX_CHAN) ;
    E_REG_IC_WRITE32_KEY(e, chan_ctrl, CHAN_CTRL);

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
    E_REG_IC_WRITE32_KEY(e, gpio_ctrl, GPIO_CTRL);

    /* LDERUNE is the one PMSC_CTRL1 bit the model reads, and it comes
     * up set: the driver sets it nowhere, so a node that loads the LDE
     * gets LDEDONE only because the reset left the run enabled. Left
     * at zero here, every frame would be received as with the LDE off.
     */
    E_REG_IC_WRITE32_KEY(e, DW1000_FLG_PMSC_CTRL1_LDERUNE, PMSC, PMSC_CTRL1);


    uint32_t sys_status = 0;
    DW1000_SET_FLG(sys_status, SYS_STATUS_CPLOCK);

    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);

    pthread_mutex_unlock(&e->mutex);
}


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
static void e_rx_arm_timeouts(struct dw1000_emulation *e, uint64_t from_full) {
    /* Every receiver turn-on passes through here, and only a turn-on
     * does: the host's RXENAB, a delayed receive coming due, the
     * WAIT4RESP receiver at the end of a send, and the three RXAUTR
     * re-enables. So this is where the chip's flags of the last
     * reception go: "The next receiver enable resets them" (DW1000.md,
     * "With the buffer pointers aligned, the swinging status bits are
     * the chip's flags, not the buffer's").
     */
    e_rx_live_clear(e);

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
	e_deadline_arm(e, E_DEADLINE_RXTO, at, flag);
    } else {
	e_deadline_disarm(e, E_DEADLINE_RXTO);
    }
}


/*-- Receiver enable ---------------------------------------------------*/

/* Put the receiver on the air and tell the medium server. The mutex must
 * NOT be held; the caller has already moved the state.
 */
static int e_rx_engage(struct dw1000_emulation *e) {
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
    pthread_mutex_lock(&e->mutex);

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
	 * e_status_derived() answers HPDWARN from the distance to it.
	 */
	E_SET_STATE(e, RX_WAIT);
	e_deadline_arm(e, E_DEADLINE_RX, at, 0);
	EMU_DEBUG("rx_start: delayed to 0x%010" PRIx64 " (in %" PRIu64
		  " ticks)", dx, at - now);
	pthread_mutex_unlock(&e->mutex);
	return 0;
    }

    // Mark as RX state
    E_SET_STATE(e, RX);
    e_rx_arm_timeouts(e, e_clock_full());

    pthread_mutex_unlock(&e->mutex);

    return e_rx_engage(e);
}

/* A delayed receive has come due. */
static void e_deadline_fire_rx(struct dw1000_emulation *e, uint64_t seq) {
    pthread_mutex_lock(&e->mutex);
    if (!E_IS_STATE(e, RX_WAIT) || !e_deadline_current(e, E_DEADLINE_RX, seq)) {
	// Cancelled between the deadline expiring and this running.
	EMU_DEBUG("rx: delayed receive no longer current, dropped");
	pthread_mutex_unlock(&e->mutex);
	return;
    }
    E_SET_STATE(e, RX);
    e_rx_arm_timeouts(e, e_clock_full());
    pthread_mutex_unlock(&e->mutex);

    e_rx_engage(e);
}

/* A receive timeout has expired: raise its bit and stop receiving.
 *
 * UM 7.2.14: the timeout "disables the receiver", and the receiver will
 * not re-enable by itself afterwards whatever the double buffer and
 * auto-re-enable settings say.
 */
static void e_deadline_fire_rxto(struct dw1000_emulation *e, uint64_t seq,
				 uint64_t flag) {
    bool edge;

    pthread_mutex_lock(&e->mutex);
    /* The state check alone is not enough here. A receiver that was
     * turned off and straight back on is in state RX either way, and
     * this timeout belongs to the session that was cancelled: firing
     * it would end the new one early, and leave the new session's own
     * timeout to expire later into nothing.
     */
    if (!E_IS_STATE(e, RX) || !e_deadline_current(e, E_DEADLINE_RXTO, seq)) {
	EMU_DEBUG("rx: timeout no longer current, dropped");
	pthread_mutex_unlock(&e->mutex);
	return;
    }

    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
    sys_status |= (uint32_t)flag;
    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);

    EMU_DEBUG("rx: timeout reached (%s)",
	      (flag == DW1000_FLG_SYS_STATUS_RXPTO) ? "RXPTO" : "RXRFTO");

    E_SET_STATE(e, IDLE);
    edge = e_irq_update(e);
    pthread_mutex_unlock(&e->mutex);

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
 * (e_deadline_disarm_all()) and nothing here runs: no LDEDONE, RX_TIME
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

    e_rx_write_timing(e, e->lde_rx_stamp, e->lde_rx_rawst, &e->lde_rx_diag);

    uint32_t sys_status = E_REG_IC_READ32_KEY(e, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_LDEDONE);
    E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);
    e->rx_live |= DW1000_FLG_SYS_STATUS_LDEDONE;

    EMU_DEBUG("lde: run finished (stamp=0x%010" PRIx64 ")", e->lde_rx_stamp);

    edge = e_irq_update(e);
    if (e->lde_crc_ok)
	e_dblbuff_advance_ic(e);

    return edge;
}

static void e_deadline_fire_lde(struct dw1000_emulation *e, uint64_t seq) {
    bool edge;

    pthread_mutex_lock(&e->mutex);
    if (!e_deadline_current(e, E_DEADLINE_LDE, seq)) {
	EMU_DEBUG("lde: run no longer current, dropped");
	pthread_mutex_unlock(&e->mutex);
	return;
    }

    edge = e_lde_complete(e);
    pthread_mutex_unlock(&e->mutex);

    if (edge) e_irq_fire(e);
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
    pthread_mutex_lock(&e->mutex);
    E_SET_STATE(e, TX);
    struct dw1000_driver_iopkt pkt = e->tx_pkt;
    size_t                     len = e->tx_pktlen;
    pthread_mutex_unlock(&e->mutex);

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
static bool e_tx_enable_flags(struct dw1000_emulation *e) {
    // 40 bits: TXPUTE is bit 34, and the 32-bit accessors would drop it
    uint64_t sys_status = E_REG_IC_READ40_KEY(e, SYS_STATUS);
    DW1000_SET_FLG(sys_status, SYS_STATUS_TXFRB);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXPRS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXPHS);
    DW1000_CLR_FLG(sys_status, SYS_STATUS_TXFRS);
    E_REG_IC_WRITE40_KEY(e, sys_status, SYS_STATUS);
    return e_irq_update(e);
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
static void e_deadline_fire_tx(struct dw1000_emulation *e, uint64_t seq) {
    struct dw1000_driver_iopkt pkt;
    size_t                     len;
    bool                       edge;

    pthread_mutex_lock(&e->mutex);
    if (!e_deadline_current(e, E_DEADLINE_TX, seq)) {
	// TRXOFF got here first, or this send has already been replaced.
	EMU_DEBUG("tx: delayed send no longer current, dropped");
	pthread_mutex_unlock(&e->mutex);
	return;
    }
    if (E_IS_STATE(e, TX_WAIT)) {
	E_SET_STATE(e, TX);
	edge = e_tx_enable_flags(e);
	e_deadline_arm(e, E_DEADLINE_TX, e->tx_rmarker, 0);
	pthread_mutex_unlock(&e->mutex);

	if (edge) e_irq_fire(e);
	return;
    }
    if (!E_IS_STATE(e, TX)) {
	EMU_DEBUG("tx: delayed send no longer current, dropped");
	pthread_mutex_unlock(&e->mutex);
	return;
    }
    pkt = e->tx_pkt;
    len = e->tx_pktlen;
    pthread_mutex_unlock(&e->mutex);

    e_tx_deliver(e, &pkt, len);
}


int dw1000_emulation_send(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->mutex);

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
	pthread_mutex_unlock(&e->mutex);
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
	pthread_mutex_unlock(&e->mutex);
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
	pthread_mutex_unlock(&e->mutex);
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
	bool edge = e_tx_enable_flags(e);
	pthread_mutex_unlock(&e->mutex);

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
     * set here. e_status_derived() answers it from how far the start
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
    e_deadline_arm(e, E_DEADLINE_TX, e->tx_start, 0);

    EMU_DEBUG("tx_start: delayed, preamble in %" PRId64 " ticks,"
	      " RMARKER at 0x%010" PRIx64,
	      (int64_t)(e->tx_start - now), dx);

    pthread_mutex_unlock(&e->mutex);
    return 0;
}


void
_dw1000_spi_header_decode(uint8_t *hdr, size_t hlen,
			  uint8_t *reg, size_t *offset, bool *write)
{
    *reg    = hdr[0] & 0x3F;
    *write  = hdr[0] & 0x80;
    *offset = 0;

    if (hdr[0] & 0x40) {
	DW1000_ASSERT(hlen > 1, "SPI header carries its second byte");
        *offset = hdr[1] & 0x7F;
	
	if (hdr[1] & 0x80) {
	    DW1000_ASSERT(hlen > 2, "SPI header carries its third byte");
	    *offset |= (hdr[2] & 0xFF) << 7;
	}
    }
}


void
_dw1000_ioline_set(dw1000_ioline_t line) {
    switch(line->line) {
    case DW1000_IOLINE_RESET:
	dw1000_emulation_reset(line->emulation);
	
        break;
    case DW1000_IOLINE_WAKEUP:
	EMU_FATAL("unimplemented: wakeup line not implemented");
	DW1000_ASSERT(0, "wakeup line not implemented");
	break;
    }
}
void
_dw1000_ioline_clear(dw1000_ioline_t line) {
    switch(line->line) {
    case DW1000_IOLINE_RESET:
	break;
    case DW1000_IOLINE_WAKEUP:
	break;
    }
}


void _dw1000_spi_send(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {

    uint8_t reg;
    size_t  offset;
    bool    write;
    
    struct dw1000_emulation *e = spi->emulation;
    
    _dw1000_spi_header_decode(hdr, hdrlen, &reg, &offset, &write);

    E_SPI_TRACE("W", reg, offset, data, datalen);

    bool send = false;
    bool recv = false;
    pthread_mutex_lock(&e->mutex);

    /* The temperature and voltage read writes RF_CONF and TC_SARC,
     * which UM 3.1 has the host configure in IDLE only: not while a send
     * waits for DX_TIME or is on the air. Counted, not refused, so that
     * a test can say a host never did it.
     */
    if ((E_IS_STATE(e, TX_WAIT) || E_IS_STATE(e, TX)) &&
	((reg == DW1000_REG_RF_CONF) ||
	 ((reg == DW1000_REG_TX_CAL) &&
	  (offset < DW1000_OFF_TC_SARC + 2) &&
	  (offset + datalen > DW1000_OFF_TC_SARC))))
	e->rf_writes_in_send++;

    E_REG_HOST_WRITE_IDX(e, reg, offset, data, datalen);

    /* CALSTART starts a pulse generator measurement and the chip clears
     * it when that is done; the model measures nothing, so the
     * measurement is done as soon as it is started.
     */
    if ((reg == DW1000_REG_TX_CAL) &&
	(offset <= DW1000_OFF_TC_PG_CTRL) &&
	(offset + datalen > DW1000_OFF_TC_PG_CTRL)) {
	uint8_t ctrl;
	e_reg_read(e, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL,
		   &ctrl, 1, true);
	if (ctrl & DW1000_FLG_TC_PG_CTRL_CALSTART) {
	    ctrl &= (uint8_t)~DW1000_FLG_TC_PG_CTRL_CALSTART;
	    e_reg_write(e, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL,
			&ctrl, 1, true);
	}
    }

    if (reg == DW1000_REG_SYS_CFG) {
	/* UM 4.3.1: double buffering is DIS_DRXB cleared. Tracked here
	 * rather than read per access, since which set an access uses is
	 * decided before the access happens.
	 */
	uint32_t sys_cfg = E_REG_IC_READ32_KEY(e, SYS_CFG);
	bool     want    = !DW1000_GET_FLG(sys_cfg, SYS_CFG_DIS_DRXB);
	if (want != e->dblbuff) {
	    e->dblbuff = want;
	    EMU_DEBUG("dblbuff: %s", want ? "enabled" : "disabled");
	    e_dblbuff_publish(e);
	}
    }

    if (reg == DW1000_REG_SYS_CTRL) {
	uint32_t sys_ctrl = E_REG_IC_READ32_KEY(e, SYS_CTRL);

	/* HRBPT is a command bit, self-clearing, and independent of the
	 * rest of SYS_CTRL: the driver writes it on its own in the last
	 * byte of the register.
	 */
	if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_HRBPT)) {
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_HRBPT);
	    E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);
	    e_dblbuff_toggle_host(e);
	}

	if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TRXOFF)) {
	    EMU_DEBUG("trxoff");
	    /* Whatever was programmed is off the books: a delayed send or
	     * receive still counting down, and the receive timeout that
	     * would have ended the reception being cancelled here.
	     */
	    e_deadline_disarm_all(e);
	    // Return to IDLE state
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXSTRT);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_SFCST);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TXDLYS);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_CANSFCS);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_TRXOFF);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_WAIT4RESP);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_RXENAB);
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_RXDLYE);

	    E_SET_STATE(e, IDLE);
	} else if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TXSTRT)) {
	    send = true;
	} else if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_RXENAB)) {
	    recv = true;

		
	}
	E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);
    }
    pthread_mutex_unlock(&e->mutex);

    if (send) dw1000_emulation_send(e);
    if (recv) dw1000_emulation_recv(e);

    /* IRQS is derived from SYS_STATUS and SYS_MASK, so recomputing it is a
     * read-modify-write of a register and belongs under the mutex, which
     * it was not, and a frame arriving on the rsvc reader thread between
     * the two reads here left IRQS describing neither status.
     */
    pthread_mutex_lock(&e->mutex);
    bool edge = e_irq_update(e);
    pthread_mutex_unlock(&e->mutex);

    if (edge) e_irq_fire(e);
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
static void e_acc_read(struct dw1000_emulation *e, size_t offset,
		       uint8_t *data, size_t len) {
    if (len == 0)
	return;
    if ((offset >= DW1000_LEN_ACC_MEM) ||
	(len - 1 > DW1000_LEN_ACC_MEM - offset))
	EMU_FATAL("accumulator read past its end"
		  " (offset=%zu, length=%zu with the dummy octet)",
		  offset, len);

    data[0] = 0;
    if (E_IS_STATE(e, RX))
	memset(data + 1, 0, len - 1);
    else
	memcpy(data + 1, &e->reg_ACC_MEM[offset], len - 1);
}

void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    uint8_t reg;
    size_t  offset;
    bool    write;
    struct dw1000_emulation *e = spi->emulation;

    _dw1000_spi_header_decode(hdr, hdrlen, &reg, &offset, &write);

    pthread_mutex_lock(&e->mutex);

    /* SYS_TIME free-runs on the chip, so it is not storage the host wrote
     * and the model happens to keep: it is whatever the clock says at the
     * instant of the read. Sample it here rather than on a tick, which
     * the model has no way to generate.
     */
    if (reg == DW1000_REG_SYS_TIME)
	E_REG_IC_WRITE40_KEY(e, dw1000_emulation_clock(), SYS_TIME);

    /* Same reasoning for HPDWARN and TXPUTE: they are conditions the
     * chip evaluates, not events it remembers, so they are worked out at
     * the moment the host looks.
     */
    if (reg == DW1000_REG_SYS_STATUS)
	e_status_derived(e);

    /* SYS_STATE is the model's own state, spelled the way the chip was
     * seen to spell it. User Manual 2.12 documents none of it (register
     * file 0x19 is reserved there): the values are ruby-dw1000's bench,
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
	if      (E_IS_STATE(e, IDLE))    pmsc = 1;
	else if (E_IS_STATE(e, TX_WAIT)) pmsc = 2;
	else if (E_IS_STATE(e, RX_WAIT)) pmsc = 3;
	else if (E_IS_STATE(e, TX))    { pmsc = 4; txs = 1; }
	else if (E_IS_STATE(e, RX))    { pmsc = 5; rxs = 5; }
	E_REG_IC_WRITE40_KEY(e, (uint64_t)((pmsc << 16) | (rxs << 8) | txs),
			     SYS_STATE);
    }

    if (reg == DW1000_REG_ACC_MEM)
	e_acc_read(e, offset, data, datalen);
    else
	E_REG_HOST_READ_IDX(e, reg, offset, data, datalen );

    /* And the swinging bits of SYS_STATUS are the chip's flags of its
     * last reception, not the set's storage, whenever the two buffer
     * pointers are on one buffer: patched into the answer on its way
     * out, the storage untouched.
     */
    if (reg == DW1000_REG_SYS_STATUS)
	e_status_live_view(e, offset, data, datalen);

    /* After the read has been served, the live view included: the bytes
     * traced are the ones the host got.
     */
    E_SPI_TRACE("R", reg, offset, data, datalen);

    pthread_mutex_unlock(&e->mutex);
}

void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi) {
    (void)spi;
    // No-op
}

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi) {
    (void)spi;
    // No-op
}


void rsvc_uwb_handler(rsvc_t *rsvc, uint16_t type, void *data, size_t length, void *args) {
    struct dw1000_driver_iopkt *iopkt = data;
    struct dw1000_emulation    *e     = args;
    bool                        edge  = false;
    bool                        taken = false;

    /* The service type is what got us here, and the connection is reached
     * through the emulation; neither is needed again.
     */
    (void)rsvc; (void)type;

    /* The datagram comes from the medium, which is another program: no
     * field is read before the length says it is there, and what does
     * not fit is dropped with the model untouched.
     */
    if (length < DW1000_DRIVER_PKT_HDRLEN) {
	EMU_WARNING("interrupt datagram too short for its header"
		    " (%zu bytes), dropped", length);
	return;
    }

    /* A datagram longer than the packet cannot be one the medium built
     * from this protocol: reading it would run past the frame array.
     */
    if (length > sizeof(*iopkt)) {
	EMU_WARNING("interrupt datagram longer than any packet"
		    " (%zu bytes), dropped", length);
	return;
    }

    size_t iopktlen = length;

    EMU_DEBUG("Got RSVC interrupt (type: 0x%0x)", iopkt->type);

    switch (iopkt->type) {
    case DW1000_RSVC_RX:
	if (iopktlen < offsetof(struct dw1000_driver_iopkt, rx.frame) + 2) {
	    EMU_WARNING("RX datagram too short for a frame and its FCS"
			" (%zu bytes), dropped", iopktlen);
	    return;
	}
	if (iopktlen - offsetof(struct dw1000_driver_iopkt, rx.frame)
	    > DW1000_LEN_RX_BUFFER) {
	    EMU_WARNING("RX frame longer than the receive buffer"
			" (%zu bytes), dropped", iopktlen);
	    return;
	}
	break;
    case DW1000_RSVC_TX_DONE:
	if (iopktlen < offsetof(struct dw1000_driver_iopkt,
				tx_done.seq) +
	               sizeof(iopkt->tx_done.seq)) {
	    EMU_WARNING("TX_DONE datagram too short for its sequence"
			" (%zu bytes), dropped", iopktlen);
	    return;
	}
	break;
    default:
	EMU_WARNING("interrupt datagram of unknown type 0x%x"
		    " (%zu bytes), dropped", iopkt->type, iopktlen);
	return;
    }

    pthread_mutex_lock(&e->mutex);

    // Dispatch according to type
    switch (iopkt->type) {
    case DW1000_RSVC_RX: {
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
	    goto done;
	}

	/* UM 7.2.14(b): a frame arriving stops the frame wait timeout
	 * counter, so RXRFTO will not be set. Same for the preamble
	 * timeout, which UM 7.2.40.9 ends at preamble detection.
	 */
	e_deadline_disarm(e, E_DEADLINE_RXTO);

	/* The frame's receive plan, taken here, once: everything below
	 * that the frame reports, and its LDE phase, comes from it. A
	 * frame lost to a receiver that is off takes none.
	 */
	const struct e_rx_plan *plan = e_rx_plan_take(e);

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
	 * passthrough mask above carries them -- so they land in both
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
		e_rx_arm_timeouts(e, e_clock_full());
	    } else {
		E_SET_STATE(e, IDLE);
	    }

	    edge = e_irq_update(e);
	    goto done;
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
		e_rx_arm_timeouts(e, e_clock_full());
	    } else {
		E_SET_STATE(e, IDLE);
	    }

	    edge = e_irq_update(e);
	    goto done;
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
	    e_deadline_arm(e, E_DEADLINE_LDE,
			   e_clock_full() + plan->lde_delay, 0);
	}

	// Write status
	E_REG_IC_WRITE32_KEY(e, sys_status, SYS_STATUS);

	/* The same swinging bits, kept as the chip's own record of this
	 * reception: with the two pointers on one buffer that record is
	 * what a host reads, and not the set it is on. Set here, where
	 * the reception completes, and undone by the next receiver
	 * enable, the RXAUTR one below included.
	 */
	e_rx_live_set(e, sys_status);

        EMU_DEBUG("RSVC INT <RX_DONE> commited to registers");

	/* Only a good frame moves the IC on to the other buffer, and it
	 * does so after the interrupt has been worked out below. With an
	 * LDE phase outstanding the move belongs to that phase, not here.
	 */
	taken = crc_ok && (!lde_run || (plan->lde_delay == 0));

	/* UM 5.3.2: with RXAUTR the receiver turns itself back on for
	 * the next frame, and UM 7.2.14 restarts the frame wait
	 * countdown with it. Otherwise the chip goes idle and waits for
	 * the host.
	 */
	if (e_rx_auto_reenable(e, crc_ok)) {
	    e_rx_arm_timeouts(e, e_clock_full());
	} else {
	    E_SET_STATE(e, IDLE);
	}

	break;
    }
	
    case DW1000_RSVC_TX_DONE: {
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
	    goto done;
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
	    goto done;
	}

	uint64_t antd = E_REG_IC_READ16_KEY(e, TX_ANTD);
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
	    e_rx_arm_timeouts(e, e_clock_full());
	} else {
	    E_SET_STATE(e, IDLE);
	}
	
	break;
    }
	
    default:
	/* Types were filtered on arrival, so this is the model's own
	 * bug.
	 */
	DW1000_ASSERT(false, "interrupt type was checked on arrival");
    }


    edge = e_irq_update(e);
    if (taken)
	e_dblbuff_advance_ic(e);

 done:
    pthread_mutex_unlock(&e->mutex);

    if (edge) e_irq_fire(e);
}


/* Recompute IRQS and report the rising edge. The model's mutex must be
 * held; nothing here leaves the model.
 */
static bool e_irq_update(struct dw1000_emulation *e) {
    // HPDWARN and TXPUTE are conditions; settle them before reading.
    e_status_derived(e);

    /* Re-compute IRQS.
     *
     * From the HOST's set, not the IC's. UM 7.2.17 defines IRQS over the
     * status bits as the host sees them ("whenever a status bit ... is
     * activated and the corresponding bit in [SYS_MASK] is enabled"),
     * and four of those bits are per-buffer. Taking them from the IC's
     * set means that with both buffers full, the second frame's RXFCG
     * sits in the set the host is on while the IC has already swung back
     * to the other, so IRQS reads zero and the edge never comes: the
     * frame is stranded until a third one arrives. That is also why the
     * whole mask/clear/unmask/HRBPT dance of UM 4.3.3 exists: the line
     * follows the bits the host can see.
     */
    uint32_t sys_status = E_REG_HOST_READ32_KEY(e, SYS_STATUS);
    uint32_t sys_mask   = E_REG_IC_READ32_KEY(e, SYS_MASK);
    bool     irqs       = (sys_status & sys_mask) != 0;

    /* Written back as byte 0 alone. The whole word came from the host's
     * set and this is IC-side write, so writing it all back would push
     * that set's per-buffer bits into the other one. Byte 0 is entirely
     * passthrough (it holds no per-buffer bit), so one write reaches
     * both sets and disturbs nothing.
     */
    uint8_t byte0 = (uint8_t)sys_status;
    if (irqs) { byte0 |=  (uint8_t)DW1000_FLG_SYS_STATUS_IRQS; }
    else      { byte0 &= ~(uint8_t)DW1000_FLG_SYS_STATUS_IRQS; }
    E_REG_IC_WRITE_KEY(e, &byte0, 1, SYS_STATUS);

    // The line is level-sensitive on the chip; what a host sees is the
    // edge, so only the low-to-high transition is reported.
    bool edge = !e->irq && irqs;
    e->irq = irqs;
    return edge;
}

/* Drive the line: one edge for the IRQ thread. The model's mutex must
 * NOT be held. An edge raised once dw1000_emulation_stop() has begun is
 * dropped, nobody being left to deliver it.
 */
static void e_irq_fire(struct dw1000_emulation *e) {
    if (e->line_cb == NULL)
	return;

    pthread_mutex_lock(&e->irq_mutex);
    if (!e->irq_stop) {
	e->irq_pending++;
	pthread_cond_signal(&e->irq_cond);
    }
    pthread_mutex_unlock(&e->irq_mutex);
}

/* The IRQ thread: one line_cb call per edge counted, in order, never two
 * at once, and none with a lock held, so that the callback may call the
 * driver. Edges still counted at stop are dropped.
 */
static void *e_irq_thread(void *args) {
    struct dw1000_emulation *e = args;

    pthread_mutex_lock(&e->irq_mutex);
    for (;;) {
	while (!e->irq_stop && (e->irq_pending == 0))
	    pthread_cond_wait(&e->irq_cond, &e->irq_mutex);
	if (e->irq_stop)
	    break;
	e->irq_pending--;
	e->irq_busy = true;
	pthread_mutex_unlock(&e->irq_mutex);

	EMU_DEBUG("posting interrupt");
	e->line_cb(DW1000_IOLINE_IRQ, e->line_args);

	pthread_mutex_lock(&e->irq_mutex);
	e->irq_busy = false;
	if (e->irq_pending == 0)
	    pthread_cond_broadcast(&e->irq_drained);
    }
    e->irq_pending = 0;
    pthread_cond_broadcast(&e->irq_drained);
    pthread_mutex_unlock(&e->irq_mutex);

    return NULL;
}


