/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The node: struct dw1000_emulation, the handle <dw1000/osal.h> points
 * at, which wraps the core (model.h) in the runtime that runs it
 * (struct emu_runtime; live: rt_live.c), the medium and the line
 * callback. Private to the model: its modules here and the test-only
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


struct dw1000_emulation;

/* What runs a node: its time, the hold every input runs in, and its
 * end. node.c reaches the runtime only through these.
 */
struct emu_runtime {
    /* The instant an input runs at. */
    emu_time_t (*now)(struct dw1000_emulation *e);
    /* The hold. enter is never called by a thread already in this
     * node's hold; leave ends it, waking the runtime for what the hold
     * changed: the next deadline, the edges owed to the line callback.
     */
    void       (*enter)(struct dw1000_emulation *e);
    void       (*leave)(struct dw1000_emulation *e);
    /* dw1000_emulation_stop(), dw1000_emulation_destroy(). */
    void       (*stop)(struct dw1000_emulation *e);
    void       (*destroy)(struct dw1000_emulation *e);
};

struct dw1000_emulation {
    /* First: a frame's drvid is this node's address, which is also its
     * core's.
     */
    struct emu_core		core;

    const struct emu_runtime	*rt;		/* what runs the node       */
    void			*rt_ctx;	/* the runtime's own, opaque */

    /* The one lock of the live runtime. It guards the core and every
     * field below documented as guarded by the lock.
     */
    pthread_mutex_t		lock;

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
     * lock.
     */
    bool			medium_gone;

    /* The deadline thread. It sleeps until the host clock reaches the
     * core's earliest slot, then runs emu_core_advance(). One thread
     * serves every slot. timer_stop is guarded by the lock.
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
     * irq_pending after its send, the leave that follows wakes this
     * thread, and this thread takes them one at a time and calls line_cb
     * for each, in order, with the lock released, as a port's IRQ thread
     * does. An edge carries nothing but its occurrence, so a count is
     * the whole queue.
     *
     * irq_pending, irq_stop, irq_held and irq_busy are guarded by the
     * lock, which is never held across line_cb.
     */
    pthread_t			irq_thread;
    pthread_cond_t		irq_cond;
    unsigned			irq_pending;
    bool			irq_stop;
    /* Set by dw1000_emulation_irq_hold(): counted edges wait, undelivered,
     * until it is cleared.
     */
    bool			irq_held;
    /* For dw1000_emulation_irq_drain(): set while line_cb runs, and
     * irq_drained broadcast each time the thread runs out of edges.
     */
    bool			irq_busy;
    pthread_cond_t		irq_drained;
#if defined(DW1000_EMULATION_TEST_HOOKS)
    /* dw1000_emulation_timer_hold(), guarded by the lock. The thread
     * waits on timer_cond while it holds; timer_held_cond is the
     * test's, to learn that a deadline is held.
     */
    bool			timer_hold;
    bool			timer_held;
    pthread_cond_t		timer_held_cond;
    /* Passes of the deadline thread that found a deadline due, run to
     * the end of their send, since the model was created; for
     * dw1000_emulation_timer_wait_actions(). Guarded by the lock, and
     * broadcast on timer_held_cond.
     */
    unsigned			timer_actions;
    /* Set across emu_core_advance() and its send, guarded by the
     * lock: the thread may be inside the medium. For
     * dw1000_emulation_settle().
     */
    bool			in_advance;
    /* dw1000_emulation_send_gap(), guarded by the lock: taken by the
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


/* The live runtime's lock: every lock, unlock and wait on e->lock goes
 * through these, so that the one place can check who holds it.
 *
 * In a test build, e_held is the node whose lock this thread holds,
 * NULL when it holds none: set after taking the lock, cleared before
 * giving it up, and cleared across every wait, which gives it up too.
 * E_ASSERT_LOCKED() opens every node function that needs the lock
 * held, E_ASSERT_UNLOCKED() every one that must run without it, so a
 * path that breaks the discipline aborts there instead of racing; the
 * assert's report names the function. A thread holds at most one
 * node's lock at a time, so one pointer is enough.
 */
#if defined(DW1000_EMULATION_TEST_HOOKS)
extern _Thread_local struct dw1000_emulation *e_held;

#define E_ASSERT_LOCKED(e)						\
    DW1000_ASSERT(e_held == (e), "the node's lock must be held")
#define E_ASSERT_UNLOCKED(e)						\
    DW1000_ASSERT(e_held != (e), "the node's lock must not be held")

static inline void e_lock(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->lock);
    e_held = e;
}

static inline void e_unlock(struct dw1000_emulation *e) {
    e_held = NULL;
    pthread_mutex_unlock(&e->lock);
}

static inline void e_cond_wait(struct dw1000_emulation *e,
                               pthread_cond_t *cond) {
    e_held = NULL;
    pthread_cond_wait(cond, &e->lock);
    e_held = e;
}

static inline int e_cond_timedwait(struct dw1000_emulation *e,
                                   pthread_cond_t *cond,
                                   const struct timespec *abstime) {
    e_held = NULL;
    int rc = pthread_cond_timedwait(cond, &e->lock, abstime);
    e_held = e;
    return rc;
}
#else
#define E_ASSERT_LOCKED(e)
#define E_ASSERT_UNLOCKED(e)

static inline void e_lock(struct dw1000_emulation *e) {
    pthread_mutex_lock(&e->lock);
}

static inline void e_unlock(struct dw1000_emulation *e) {
    pthread_mutex_unlock(&e->lock);
}

static inline void e_cond_wait(struct dw1000_emulation *e,
                               pthread_cond_t *cond) {
    pthread_cond_wait(cond, &e->lock);
}

static inline int e_cond_timedwait(struct dw1000_emulation *e,
                                   pthread_cond_t *cond,
                                   const struct timespec *abstime) {
    return pthread_cond_timedwait(cond, &e->lock, abstime);
}
#endif


/*-- clock.c -----------------------------------------------------------*/

extern const struct dw1000_emulation_clock *e_clock;
extern atomic_int e_models;

uint64_t e_clock_full(void);

/*-- rt_live.c ---------------------------------------------------------*/

/* A live node on @p medium (its context @p ctx), its deadline and IRQ
 * threads started, line_cb called on the IRQ thread. Fatal if out of
 * memory or a thread cannot start. Freed by dw1000_emulation_destroy().
 */
struct dw1000_emulation *e_live_create(const struct emu_medium *medium,
                                       void *ctx,
                                       void (*line_cb)(int line,
                                                       void *args),
                                       void *args);

/*-- node.c ------------------------------------------------------------*/

/* The two halves of every entry point that runs a transition, step 3
 * and step 5 of the input sequence (node.c).
 * e_out_take_locked() moves the frame and the receiver enables the
 * transition queued into @p own, inside the hold that ran it.
 * e_out_send() sends exactly those, the frame first, then each
 * enable, then hands the edges counted so far to the runtime in a hold
 * of its own: it must be called outside the hold. A medium that fails
 * leaves the model idle, every deadline disarmed; it never aborts the
 * node.
 */
void e_out_take_locked(struct dw1000_emulation *e, struct emu_sends *own);
void e_out_send(struct dw1000_emulation *e, struct emu_sends *own);

/* The deadline input's middle, inside the hold: every slot due at
 * @p now, and the take of what they queued into @p own. The live
 * deadline thread calls it in the hold that found the slot due;
 * emu_node_advance() wraps it in a hold of its own.
 */
void emu_node_advance_locked(struct dw1000_emulation *e, emu_time_t now,
                             struct emu_sends *own);

/* The inputs. Each runs the input sequence of node.c, and is never
 * called from inside this node's hold.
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
/* Every slot due at the runtime's now; for a runtime that does not hold
 * its own pass (the live deadline thread does).
 */
void emu_node_advance(struct dw1000_emulation *e);

#endif
