/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's own state, shared by the modules of
 * port/emulation/dw/osal/src: struct dw1000_emulation and what it is
 * built from, the chip states, and the functions one module calls in
 * another. Private to the model: its modules here and the test-only air
 * medium (port/emulation/sim) include it, nothing else.
 */

#ifndef DW1000_EMULATION_MODEL_H
#define DW1000_EMULATION_MODEL_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>
#include <time.h>

#include "dw1000/osal.h"
#include "dw1000/dw1000.h"
#include "dw1000/dw1000_reg.h"
#include "dw1000/dw1000_bswap.h"
#include "dw1000/emulation.h"
#include "rsvc.h"
#include "emu_log.h"
#include "emulation.h"
#include "medium.h"


/* Device time: ticks on one timeline, 64 bits and unmasked, so that
 * which lap of the 40-bit counter is meant stays known. Each entry
 * point (an SPI transfer, an emu_node_* input, a deadline thread pass)
 * reads it once and passes it down: one transition sees one instant.
 */
typedef uint64_t emu_time_t;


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

/* What a transition leaves for after the hold: the IRQ edges it raised,
 * the frame it sends, the receiver enables it tells the medium of. A
 * transition only writes here, under the mutex, so no transition calls
 * the medium or wakes the IRQ thread itself. The frame and the enables
 * are taken out again in the same hold (e_out_take_locked()); the edges
 * stay a count until e_out_send() hands them to the IRQ thread.
 */
struct emu_out {
    unsigned		irq_edges;	/* rising edges of IRQS        */
    bool		tx_ready;	/* `tx` holds a frame to send  */
    struct emu_tx	tx;		/* at most one queued          */
    unsigned		rx_on;		/* RX_CONFIG owed to the medium */
};

/* The frame and the receiver enables one input's transition queued,
 * taken by that input in its own hold and sent by its own thread after
 * it: a thread never sends what another queued.
 */
struct emu_sends {
    bool		tx_ready;	/* `tx` holds a frame to send  */
    struct emu_tx	tx;
    unsigned		rx_on;		/* RX_CONFIG owed to the medium */
#if defined(DW1000_EMULATION_TEST_HOOKS)
    void	       (*gap)(void *arg); /* dw1000_emulation_send_gap() */
    void		*gap_arg;
#endif
};

struct dw1000_emulation {
    bool drop_next_start;               /* dw1000_emulation_drop_next_start() */
    bool reset_held;                    /* RSTn pulled low, not yet released */
#if defined(DW1000_EMULATION_TEST_HOOKS)
    bool reset_hold_ignored;            /* dw1000_emulation_reset_ignore_hold() */
#endif
    unsigned rf_writes_in_send;         /* dw1000_emulation_rf_writes_in_send() */

    /* The receive plans, dw1000_emulation_rx_default() and
     * dw1000_emulation_rx_next(), guarded by the mutex. A frame takes
     * the queue's head if there is one, else the default
     * (e_rx_plan_take_locked()). All zero after a reset.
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
    const struct emu_medium *medium;	/* what the node sends on   */
    void		*medium_ctx;	/* the medium's own, opaque */
    void               (*line_cb)(int line, void *args);
    void                *line_args;
    int 		state;
    bool                irq;
    struct emu_out	out;		/* guarded by the mutex */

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

    /* The rsvc medium's latch: set the first time the medium server
     * cannot be reached, cleared when it answers again. A running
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

    /* The IRQ thread, which is the only caller of line_cb. A rising edge
     * is raised on whichever thread changed the status: the rsvc reader
     * (a frame, a completion), the deadline thread, or the host's own,
     * inside its SPI write. Called there, a line_cb that ran the driver
     * would block the reader on a reply only the reader can read, or
     * re-enter the driver from its own SPI call. So the edge is counted
     * in out.irq_edges, e_out_send() moves the count into irq_pending
     * (e_irq_fire()), and this thread takes them one at a time and calls
     * line_cb for each, in order, with no lock held, as a port's IRQ
     * thread does. An edge carries nothing but its occurrence, so a
     * count is the whole queue.
     *
     * Guarded by irq_mutex, which is never held across line_cb and
     * never taken with the model's mutex held.
     */
    pthread_t		irq_thread;
    pthread_mutex_t	irq_mutex;
    pthread_cond_t	irq_cond;
    unsigned		irq_pending;
    bool		irq_stop;
    /* Set by dw1000_emulation_irq_hold(): counted edges wait, undelivered,
     * until it is cleared. Guarded by irq_mutex.
     */
    bool		irq_held;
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
    /* Passes of the deadline thread that found a deadline due, run to
     * the end of their send, since the model was created; for
     * dw1000_emulation_timer_wait_actions(). Guarded by the mutex, and
     * broadcast on timer_held_cond.
     */
    unsigned		timer_actions;
    /* Set across emu_core_advance() and its send, guarded by the
     * mutex: the thread may be inside the medium. For
     * dw1000_emulation_settle().
     */
    bool		in_advance;
    /* dw1000_emulation_send_gap(), guarded by the mutex: taken by the
     * next input that queues a frame.
     */
    void	       (*send_gap)(void *arg);
    void		*send_gap_arg;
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
    uint16_t			tx_antd;	/* TX_ANTD, as built      */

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
#define E_STATE_RX_WAIT		10	/* RXDLYE armed, DX_TIME not reached */

extern char *e_state[];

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


/* The model's mutex: every lock, unlock and wait on e->mutex goes
 * through these, so that the one place can check who holds it.
 *
 * In a test build, e_held is the model whose mutex this thread holds,
 * NULL when it holds none: set after taking the mutex, cleared before
 * giving it up, and cleared across every wait, which gives it up too.
 * E_ASSERT_LOCKED() opens every function that needs the mutex held,
 * E_ASSERT_UNLOCKED() every one that must run without it, so a path
 * that breaks the discipline aborts there instead of racing; the
 * assert's report names the function. A thread holds at most one
 * model's mutex at a time, so one pointer is enough.
 */
#if defined(DW1000_EMULATION_TEST_HOOKS)
extern _Thread_local struct dw1000_emulation *e_held;

#define E_ASSERT_LOCKED(e)						\
    DW1000_ASSERT(e_held == (e), "the model's mutex must be held")
#define E_ASSERT_UNLOCKED(e)						\
    DW1000_ASSERT(e_held != (e), "the model's mutex must not be held")

static inline void e_lock(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->mutex);
    e_held = e;
}

static inline void e_unlock(struct dw1000_emulation *e) {
    e_held = NULL;
    pthread_mutex_unlock(&e->mutex);
}

static inline void e_cond_wait(struct dw1000_emulation *e,
                               pthread_cond_t *cond) {
    e_held = NULL;
    pthread_cond_wait(cond, &e->mutex);
    e_held = e;
}

static inline int e_cond_timedwait(struct dw1000_emulation *e,
                                   pthread_cond_t *cond,
                                   const struct timespec *abstime) {
    e_held = NULL;
    int rc = pthread_cond_timedwait(cond, &e->mutex, abstime);
    e_held = e;
    return rc;
}
#else
#define E_ASSERT_LOCKED(e)
#define E_ASSERT_UNLOCKED(e)

static inline void e_lock(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->mutex);
}

static inline void e_unlock(struct dw1000_emulation *e) {
    pthread_mutex_unlock(&e->mutex);
}

static inline void e_cond_wait(struct dw1000_emulation *e,
                               pthread_cond_t *cond) {
    pthread_cond_wait(cond, &e->mutex);
}

static inline int e_cond_timedwait(struct dw1000_emulation *e,
                                   pthread_cond_t *cond,
                                   const struct timespec *abstime) {
    return pthread_cond_timedwait(cond, &e->mutex, abstime);
}
#endif


/*-- clock.c -----------------------------------------------------------*/

extern const struct dw1000_emulation_clock *e_clock;
extern atomic_int e_models;

uint64_t e_clock_full(void);
void e_until_ms(uint32_t timeout_ms, struct timespec *until);
uint64_t e_clock_forward(uint64_t now_full, uint64_t at);

/* Sleep on the installed clock until @p at or a signal on @p cond. The
 * model's mutex must be held; the clock releases and retakes it inside,
 * so in a test build e_held is cleared across the wait like any other.
 */
static inline int e_clock_wait_until(struct dw1000_emulation *e,
                                     pthread_cond_t *cond, uint64_t at) {
#if defined(DW1000_EMULATION_TEST_HOOKS)
    e_held = NULL;
#endif
    int rc = e_clock->wait_until(e_clock->arg, cond, &e->mutex, at);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    e_held = e;
#endif
    return rc;
}

/*-- timer.c -----------------------------------------------------------*/

/* Arm and disarm. Each needs the model's mutex held by the caller.
 */
void e_deadline_arm_locked(struct dw1000_emulation *e, int which,
                           uint64_t at, uint64_t arg);
void e_deadline_disarm_locked(struct dw1000_emulation *e, int which);
void e_deadline_disarm_all_locked(struct dw1000_emulation *e);
void *e_timer_thread(void *args);

/* The earliest armed deadline into @p at; false when none is armed. The
 * mutex must be held.
 */
bool emu_core_next_deadline(const struct dw1000_emulation *e,
                            emu_time_t *at);
/* Fire every slot due at or before @p now, earliest first, a tie to the
 * lower slot, each disarmed before its action runs. The mutex must be
 * held; the outputs are queued (struct emu_out) for the caller to take.
 */
void emu_core_advance(struct dw1000_emulation *e, emu_time_t now);

/* What a deadline does when it comes due, called by emu_core_advance()
 * with the mutex held and the slot already disarmed: @p at is the
 * instant the slot was armed for, @p arg what it was armed with.
 */
void e_fire_tx  (struct dw1000_emulation *e, emu_time_t now,
                 emu_time_t at, uint64_t arg);
void e_fire_rx  (struct dw1000_emulation *e, emu_time_t now,
                 emu_time_t at, uint64_t arg);
void e_fire_rxto(struct dw1000_emulation *e, emu_time_t now,
                 emu_time_t at, uint64_t arg);
void e_fire_lde (struct dw1000_emulation *e, emu_time_t now,
                 emu_time_t at, uint64_t arg);

/*-- reg.c -------------------------------------------------------------*/

/* e_reg_write() and e_reg_read() are declared in emulation.h. */
void e_reg_attach(struct dw1000_emulation *e);

/*-- status.c ----------------------------------------------------------*/

/* The interrupt line, in two halves. e_irq_update_locked() recomputes
 * IRQS from SYS_STATUS and SYS_MASK and counts a low-to-high transition
 * in out.irq_edges; it touches registers, so it runs with the model's
 * mutex held.
 * e_irq_fire() hands @p edges to the IRQ thread. Only e_out_send()
 * calls it, with the mutex *released*: it takes the IRQ thread's own
 * lock, and the two are never nested.
 */
void e_irq_update_locked(struct dw1000_emulation *e, emu_time_t now);
void e_irq_fire(struct dw1000_emulation *e, unsigned edges);
void *e_irq_thread(void *args);

bool e_irq_drain_until(struct dw1000_emulation *e,
                       const struct timespec *until);

void e_rx_live_set_locked(struct dw1000_emulation *e, uint32_t sys_status);
void e_rx_live_clear_locked(struct dw1000_emulation *e);
void e_status_live_view_locked(struct dw1000_emulation *e, size_t offset,
                               uint8_t *data, size_t length);
void e_status_derived_locked(struct dw1000_emulation *e, emu_time_t now);

/*-- rx.c --------------------------------------------------------------*/

void e_rx_enable_locked(struct dw1000_emulation *e, emu_time_t now);
void e_rx_arm_timeouts_locked(struct dw1000_emulation *e, uint64_t from_full);
void e_dblbuff_publish_locked(struct dw1000_emulation *e);
void e_dblbuff_toggle_host_locked(struct dw1000_emulation *e);
void e_dblbuff_advance_ic_locked(struct dw1000_emulation *e);
bool e_rx_arrival_locked(struct dw1000_emulation *e, emu_time_t now,
                         const struct emu_rx *rx, bool *taken);

/*-- tx.c --------------------------------------------------------------*/

void e_tx_start_locked(struct dw1000_emulation *e, emu_time_t now);
bool e_tx_done_locked(struct dw1000_emulation *e, emu_time_t now,
                      uint64_t stamp, uint32_t seq);

/*-- osal.c ------------------------------------------------------------*/

uint16_t e_crc16_ccitt(const uint8_t *src, size_t len);

/* The two halves of every entry point that runs a transition.
 * e_out_take_locked() moves the frame and the receiver enables the
 * transition queued into @p own, in the hold that ran it: the mutex must
 * be held. e_out_send() sends exactly those, the frame first, then each
 * enable, then hands the edges counted so far to the IRQ thread: the
 * mutex must NOT be held. A medium that fails leaves the model idle,
 * every deadline disarmed; it never aborts the node.
 */
void e_out_take_locked(struct dw1000_emulation *e, struct emu_sends *own);
void e_out_send(struct dw1000_emulation *e, struct emu_sends *own);

#endif
