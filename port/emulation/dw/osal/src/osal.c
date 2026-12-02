/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The DW1000 OSAL of the emulation: the host clock, the SPI transfers
 * and the IO lines a driver calls, turned into the node's inputs
 * (node.c); and the node's life: create, stop, destroy.
 *
 * Four threads reach the node, and they are not interchangeable:
 *
 *  - the host's, through the SPI and IO line calls;
 *  - the rsvc reader's, delivering frames from the medium server;
 *  - the model's own deadline thread;
 *  - the model's own IRQ thread, the only one that calls the line
 *    callback.
 *
 * The first three take e->mutex for the core and count each rising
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
#include "node.h"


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

    // No lock: nothing else can reach the node yet.
    emu_core_init(&e->core);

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
    e_deadline_disarm_all_locked(&e->core);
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

/* RSTn held low: the core answers no SPI transfer until it is released
 * (core.c), and the release is a reset.
 */
void
_dw1000_ioline_pull_low(dw1000_ioline_t line) {
    if (line->line != DW1000_IOLINE_RESET)
	return;
    emu_node_reset_line(line->emulation, true);
}

void
_dw1000_ioline_release(dw1000_ioline_t line) {
    if (line->line != DW1000_IOLINE_RESET)
	return;
    struct dw1000_emulation *e = line->emulation;
    emu_node_reset_line(e, false);
    emu_node_reset(e);
}


void _dw1000_spi_send(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    uint8_t reg;
    size_t  offset;
    bool    write;

    _dw1000_spi_header_decode(hdr, hdrlen, &reg, &offset, &write);

    E_SPI_TRACE("W", reg, offset, data, datalen);

    emu_node_spi_write(spi->emulation, reg, offset, data, datalen);
}

void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    uint8_t reg;
    size_t  offset;
    bool    write;

    _dw1000_spi_header_decode(hdr, hdrlen, &reg, &offset, &write);

    emu_node_spi_read(spi->emulation, reg, offset, data, datalen);

    /* After the read has been served, the live view included: the bytes
     * traced are the ones the host got.
     */
    E_SPI_TRACE("R", reg, offset, data, datalen);
}

void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi) {
    (void)spi;
    // No-op
}

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi) {
    (void)spi;
    // No-op
}




