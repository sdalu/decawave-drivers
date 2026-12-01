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
#include "model.h"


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


#define TRACE_ENTER(fmt, ...)						\
    EMU_DEBUG("--> %s" fmt, __FUNCTION__, __VA_ARGS__);

#define TRACE_LEAVE() EMU_DEBUG("<-- %s", __func__);


_Static_assert(sizeof(struct dw1000_driver_iopkt) <= RSVC_DATA_MAXLEN,
	       "the largest packet fits an rsvc datagram");


    
void rsvc_uwb_handler(rsvc_t *rsvc, uint16_t type,
		      void *data, size_t length, void *args);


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


/*-- Airtime and timing constants --------------------------------------*/

/* One RX_FWTO unit, in device clock ticks.
 *
 * UM 7.2.14: "the exact unit is 512 counts of the fundamental 499.2 MHz
 * UWB clock, or 1.026 us". 512 chips times 128 ticks per chip.
 */
#define E_TICKS_PER_FWTO	(512 * 128)






/* The medium server answered a call. Clears the unreachable latch, so
 * that a server which stalls once and recovers is reported once per
 * spell rather than once ever.
 */
void e_medium_ok(struct dw1000_emulation *e) {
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
bool e_medium_lost(struct dw1000_emulation *e) {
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

    e_reg_attach(e);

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
void e_rx_arm_timeouts(struct dw1000_emulation *e, uint64_t from_full) {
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
void e_deadline_fire_rx(struct dw1000_emulation *e, uint64_t seq) {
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
void e_deadline_fire_rxto(struct dw1000_emulation *e, uint64_t seq,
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

void e_deadline_fire_lde(struct dw1000_emulation *e, uint64_t seq) {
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
	
    case DW1000_RSVC_TX_DONE:
	if (!e_tx_done(e, iopkt))
	    goto done;
	break;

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




