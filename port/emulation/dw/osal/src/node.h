/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The node: struct dw1000_emulation, the handle <dw1000/osal.h> points
 * at, which wraps the core (model.h) in what runs it live: the mutex,
 * the deadline and IRQ threads, the medium, the line callback and the
 * test hooks. Private to the model: its modules here and the test-only
 * air medium (port/emulation/sim) include it, nothing else.
 */

#ifndef DW1000_EMULATION_NODE_H
#define DW1000_EMULATION_NODE_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <pthread.h>
#include <time.h>

#include "dw1000/emulation.h"
#include "model.h"
#include "medium.h"


struct dw1000_emulation {
    /* First: a frame's drvid is this node's address, which is also its
     * core's.
     */
    struct emu_core		core;

    /* Guards the core and every field below documented as guarded by
     * the mutex.
     */
    pthread_mutex_t		mutex;

    const struct emu_medium	*medium;	/* what the node sends on   */
    void			*medium_ctx;	/* the medium's own, opaque */
    void		       (*line_cb)(int line, void *args);
    void			*line_args;

    /* The rsvc medium's latch: set the first time the medium server
     * cannot be reached, cleared when it answers again. A running
     * simulation ends by taking the server down while its nodes are
     * still going, so this is the ordinary end of a run: it is said once
     * and then the model goes quiet, rather than a line per frame for
     * however long the node takes to notice it is over. Guarded by the
     * mutex.
     */
    bool			medium_gone;

    /* The deadline thread. It sleeps until the host clock reaches the
     * core's earliest slot, then runs emu_core_advance(). One thread
     * serves every slot.
     */
    pthread_t			timer;
    pthread_cond_t		timer_cond;
    bool			timer_running;
    bool			timer_stop;

    /* The IRQ thread, which is the only caller of line_cb. A rising edge
     * is raised on whichever thread changed the status: the rsvc reader
     * (a frame, a completion), the deadline thread, or the host's own,
     * inside its SPI write. Called there, a line_cb that ran the driver
     * would block the reader on a reply only the reader can read, or
     * re-enter the driver from its own SPI call. So the edge is counted
     * in core.out.irq_edges, e_out_send() moves the count into
     * irq_pending (e_irq_fire()), and this thread takes them one at a
     * time and calls line_cb for each, in order, with no lock held, as a
     * port's IRQ thread does. An edge carries nothing but its
     * occurrence, so a count is the whole queue.
     *
     * Guarded by irq_mutex, which is never held across line_cb and
     * never taken with the model's mutex held.
     */
    pthread_t			irq_thread;
    pthread_mutex_t		irq_mutex;
    pthread_cond_t		irq_cond;
    unsigned			irq_pending;
    bool			irq_stop;
    /* Set by dw1000_emulation_irq_hold(): counted edges wait, undelivered,
     * until it is cleared. Guarded by irq_mutex.
     */
    bool			irq_held;
    /* For dw1000_emulation_irq_drain(): set while line_cb runs, and
     * irq_drained broadcast each time the thread runs out of edges.
     */
    bool			irq_busy;
    pthread_cond_t		irq_drained;
#if defined(DW1000_EMULATION_TEST_HOOKS)
    /* dw1000_emulation_timer_hold(), guarded by the mutex. The thread
     * waits on timer_cond while it holds; timer_held_cond is the
     * test's, to learn that a deadline is held.
     */
    bool			timer_hold;
    bool			timer_held;
    pthread_cond_t		timer_held_cond;
    /* Passes of the deadline thread that found a deadline due, run to
     * the end of their send, since the model was created; for
     * dw1000_emulation_timer_wait_actions(). Guarded by the mutex, and
     * broadcast on timer_held_cond.
     */
    unsigned			timer_actions;
    /* Set across emu_core_advance() and its send, guarded by the
     * mutex: the thread may be inside the medium. For
     * dw1000_emulation_settle().
     */
    bool			in_advance;
    /* dw1000_emulation_send_gap(), guarded by the mutex: taken by the
     * next input that queues a frame.
     */
    void		       (*send_gap)(void *arg);
    void			*send_gap_arg;
#endif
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


/* The model's mutex: every lock, unlock and wait on e->mutex goes
 * through these, so that the one place can check who holds it.
 *
 * In a test build, e_held is the model whose mutex this thread holds,
 * NULL when it holds none: set after taking the mutex, cleared before
 * giving it up, and cleared across every wait, which gives it up too.
 * E_ASSERT_LOCKED() opens every node function that needs the mutex
 * held, E_ASSERT_UNLOCKED() every one that must run without it, so a
 * path that breaks the discipline aborts there instead of racing; the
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

void *e_timer_thread(void *args);

/*-- status.c ----------------------------------------------------------*/

/* The interrupt line's node half: e_irq_fire() hands @p edges to the IRQ
 * thread. Only e_out_send() calls it, with the mutex *released*: it
 * takes the IRQ thread's own lock, and the two are never nested.
 */
void e_irq_fire(struct dw1000_emulation *e, unsigned edges);
void *e_irq_thread(void *args);

bool e_irq_drain_until(struct dw1000_emulation *e,
                       const struct timespec *until);

/*-- node.c ------------------------------------------------------------*/

/* The two halves of every entry point that runs a transition, step 3
 * and step 5 of the input sequence (node.c).
 * e_out_take_locked() moves the frame and the receiver enables the
 * transition queued into @p own, in the hold that ran it: the mutex must
 * be held. e_out_send() sends exactly those, the frame first, then each
 * enable, then hands the edges counted so far to the IRQ thread: the
 * mutex must NOT be held. A medium that fails leaves the model idle,
 * every deadline disarmed; it never aborts the node.
 */
void e_out_take_locked(struct dw1000_emulation *e, struct emu_sends *own);
void e_out_send(struct dw1000_emulation *e, struct emu_sends *own);

/* The host's inputs. Each runs the input sequence of node.c: the
 * mutex must NOT be held.
 */
void emu_node_spi_write(struct dw1000_emulation *e, uint8_t reg,
                        size_t offset, uint8_t *data, size_t datalen);
void emu_node_spi_read(struct dw1000_emulation *e, uint8_t reg,
                       size_t offset, uint8_t *data, size_t datalen);
void emu_node_reset(struct dw1000_emulation *e);
/* RSTn held low (@p held) or let go; the release's reset is
 * emu_node_reset().
 */
void emu_node_reset_line(struct dw1000_emulation *e, bool held);

#endif
