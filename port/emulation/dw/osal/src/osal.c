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
#include <stddef.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <string.h>
#include <inttypes.h>
#include <pthread.h>
#include <time.h>

#include "dw1000/osal.h"
#include "dw1000/dw1000.h"
#include "dw1000/dw1000_reg.h"
#include "dw1000/emulation.h"
#include "rsvc.h"
#include "emu_log.h"
#include "emulation.h"
#include "model.h"


#if defined(DW1000_EMULATION_TEST_HOOKS)
/* The model whose mutex this thread holds (model.h, e_lock()). */
_Thread_local struct dw1000_emulation *e_held = NULL;
#endif


/* The host clock (<dw1000/dw1000_time.h>, through <dw1000/dw1000.h>).
 * CLOCK_MONOTONIC, as on the unix port. Read by the driver's dropped-send
 * check, for a delayed send's deadline and the suspicion of a drop, and
 * by the probe and the tests. It does not follow the model's chip clock,
 * which counts from CLOCK_REALTIME (e_clock_full(), clock.c); the two run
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


/*-- Outputs -----------------------------------------------------------*/

/* The medium is unreachable. Nothing is on the air any more, and nothing
 * is going to complete: the model says so in its own state rather than
 * sitting in TX or RX waiting for a report that cannot arrive, and the
 * deadlines go with it. A receiver then never hears anything again,
 * which is the truthful model of a radio with nothing on the other end,
 * and a transmitter does not refuse every later command on the
 * "transmit in progress" check. The mutex must be held.
 */
static void e_medium_lost_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
    e_deadline_disarm_all_locked(e);
    E_SET_STATE(e, IDLE);
}

/* Taken in the hold that queued them, so that the queue is empty again
 * whenever the mutex is free: a thread whose own transition queued
 * nothing finds nothing, and never sends another thread's frame. That
 * matters for the rsvc reader: rsvc_i() on its thread waits for a reply
 * only it can read.
 */
void e_out_take_locked(struct dw1000_emulation *e, struct emu_sends *own) {
    E_ASSERT_LOCKED(e);
    own->tx_ready = e->out.tx_ready;
    if (own->tx_ready)
	own->tx = e->out.tx;
    own->rx_on = e->out.rx_on;
    e->out.tx_ready = false;
    e->out.rx_on    = 0;
#if defined(DW1000_EMULATION_TEST_HOOKS)
    own->gap     = NULL;
    own->gap_arg = NULL;
    if (own->tx_ready && (e->send_gap != NULL)) {
	own->gap         = e->send_gap;
	own->gap_arg     = e->send_gap_arg;
	e->send_gap      = NULL;
	e->send_gap_arg  = NULL;
    }
#endif
}

/* A medium call that fails is a return value here, on every thread: the
 * model goes idle (e_medium_lost_locked()) and the node lives on, a node
 * outliving its medium being how a simulation ends.
 */
static void e_out_sent(struct dw1000_emulation *e, int rc) {
    if (rc >= 0)
	return;
    e_lock(e);
    e_medium_lost_locked(e);
    e_unlock(e);
}

void e_out_send(struct dw1000_emulation *e, struct emu_sends *own) {
    E_ASSERT_UNLOCKED(e);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (own->gap != NULL)
	own->gap(own->gap_arg);
#endif
    if (own->tx_ready)
	e_out_sent(e, e->medium->tx(e->medium_ctx, e, &own->tx));
    for (unsigned i = 0 ; i < own->rx_on ; i++)
	e_out_sent(e, e->medium->rx_on(e->medium_ctx, e));

    // The edges are one count, whichever thread raised them.
    e_lock(e);
    unsigned edges   = e->out.irq_edges;
    e->out.irq_edges = 0;
    e_unlock(e);
    e_irq_fire(e, edges);
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_send_gap(struct dw1000_emulation *e,
			       void (*fn)(void *arg), void *arg) {
    e_lock(e);
    e->send_gap     = fn;
    e->send_gap_arg = arg;
    e_unlock(e);
}
#endif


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

    e->medium     = &emu_medium_rsvc;
    e->medium_ctx = rsvc;
    e->line_cb    = line_cb;
    e->line_args  = line_args;
   
    E_SET_STATE(e, OFF);

    e_reg_attach(e);

    dw1000_emulation_reset(e);

    if (!rsvc_register(rsvc, RSVC_UWB_IO, rsvc_uwb_handler, e)) {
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

    e_lock(e);
    e_deadline_disarm_all_locked(e);
    e->timer_stop = true;
    pthread_cond_signal(&e->timer_cond);
    e_unlock(e);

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

    /* Detached first: once the medium makes no more calls into this
     * model, nothing below can be reached through it, whichever order
     * the caller closes the medium in.
     */
    e->medium->detach(e->medium_ctx, e);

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

void dw1000_emulation_reset(struct dw1000_emulation *e) {
    /* Under the mutex, like every other writer of this state. A host can
     * drive the reset line at any moment, including while the rsvc
     * reader is copying a frame into RX_BUFFER or the deadline thread is
     * part way through an action, and memset-ing every register from
     * underneath either of those is a plain data race. Safe to take
     * during dw1000_emulation_create() too: nothing else exists yet to
     * hold it.
     */
    e_lock(e);

    E_SET_STATE(e, IDLE);

    /* Whatever was programmed is gone with the rest. Without this a
     * delayed send armed before the reset would still fire afterwards,
     * into a model that has forgotten it.
     */
    e_deadline_disarm_all_locked(e);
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
    e_rx_live_clear_locked(e);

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

    // The reset queues no frame and no enable; only edges may be owed.
    struct emu_sends own;
    e_out_take_locked(e, &own);
    e_unlock(e);

    e_out_send(e, &own);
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
	// Reset is released, never set (datasheet §5.6.3.1)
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

/* While RSTn is held low the chip does not answer: every SPI read
 * returns 0xff bytes, every write is lost (measured: DEV_ID reads
 * 0xffffffff while held, 0xdeca0130 after release). Under the mutex,
 * as the SPI paths read it.
 */
static bool e_reset_held_locked(struct dw1000_emulation *e) {
    E_ASSERT_LOCKED(e);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (e->reset_hold_ignored)
	return false;
#endif
    return e->reset_held;
}

void
_dw1000_ioline_pull_low(dw1000_ioline_t line) {
    if (line->line != DW1000_IOLINE_RESET)
	return;
    struct dw1000_emulation *e = line->emulation;
    e_lock(e);
    e->reset_held = true;
    e_unlock(e);
}

void
_dw1000_ioline_release(dw1000_ioline_t line) {
    if (line->line != DW1000_IOLINE_RESET)
	return;
    struct dw1000_emulation *e = line->emulation;
    e_lock(e);
    e->reset_held = false;
    e_unlock(e);
    dw1000_emulation_reset(e);
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_reset_ignore_hold(struct dw1000_emulation *e,
					bool ignore) {
    e_lock(e);
    e->reset_hold_ignored = ignore;
    e_unlock(e);
}
#endif


void _dw1000_spi_send(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {

    uint8_t reg;
    size_t  offset;
    bool    write;
    
    struct dw1000_emulation *e = spi->emulation;
    
    _dw1000_spi_header_decode(hdr, hdrlen, &reg, &offset, &write);

    E_SPI_TRACE("W", reg, offset, data, datalen);

    e_lock(e);

    if (e_reset_held_locked(e)) {
	e_unlock(e);
	return;
    }

    /* One hold and one instant for the write, the command it carries,
     * the start, and IRQS; what they queue is sent after it.
     */
    emu_time_t now = e_clock_full();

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
	    e_dblbuff_publish_locked(e);
	}
    }

    if (reg == DW1000_REG_SYS_CTRL) {
	uint32_t sys_ctrl = E_REG_IC_READ32_KEY(e, SYS_CTRL);
	bool     send     = false;
	bool     recv     = false;

	/* HRBPT is a command bit, self-clearing, and independent of the
	 * rest of SYS_CTRL: the driver writes it on its own in the last
	 * byte of the register.
	 */
	if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_HRBPT)) {
	    DW1000_CLR_FLG(sys_ctrl, SYS_CTRL_HRBPT);
	    E_REG_IC_WRITE32_KEY(e, sys_ctrl, SYS_CTRL);
	    e_dblbuff_toggle_host_locked(e);
	}

	if (DW1000_GET_FLG(sys_ctrl, SYS_CTRL_TRXOFF)) {
	    EMU_DEBUG("trxoff");
	    /* Whatever was programmed is off the books: a delayed send or
	     * receive still counting down, and the receive timeout that
	     * would have ended the reception being cancelled here.
	     */
	    e_deadline_disarm_all_locked(e);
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

	if (send) e_tx_start_locked(e, now);
	if (recv) e_rx_enable_locked(e, now);
    }

    /* IRQS is derived from SYS_STATUS and SYS_MASK, so recomputing it is
     * a read-modify-write of a register, in the write's own hold: a frame
     * arriving on the rsvc reader thread between the two reads would
     * leave IRQS describing neither status. Before anything the write
     * queued leaves the model.
     */
    e_irq_update_locked(e, now);
    struct emu_sends own;
    e_out_take_locked(e, &own);
    e_unlock(e);

    e_out_send(e, &own);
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

    e_lock(e);

    if (e_reset_held_locked(e)) {
	memset(data, 0xff, datalen);
	E_SPI_TRACE("R", reg, offset, data, datalen);
	e_unlock(e);
	return;
    }

    // One instant for the whole read: SYS_TIME and the derived bits.
    emu_time_t now = e_clock_full();

    /* SYS_TIME free-runs on the chip, so it is not storage the host wrote
     * and the model happens to keep: it is whatever the clock says at the
     * instant of the read. Sample it here rather than on a tick, which
     * the model has no way to generate.
     */
    if (reg == DW1000_REG_SYS_TIME)
	E_REG_IC_WRITE40_KEY(e, now & E_CLOCK_MASK, SYS_TIME);

    /* Same reasoning for HPDWARN and TXPUTE: they are conditions the
     * chip evaluates, not events it remembers, so they are worked out at
     * the moment the host looks.
     */
    if (reg == DW1000_REG_SYS_STATUS)
	e_status_derived_locked(e, now);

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
	e_status_live_view_locked(e, offset, data, datalen);

    /* After the read has been served, the live view included: the bytes
     * traced are the ones the host got.
     */
    E_SPI_TRACE("R", reg, offset, data, datalen);

    e_unlock(e);
}

void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi) {
    (void)spi;
    // No-op
}

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi) {
    (void)spi;
    // No-op
}




