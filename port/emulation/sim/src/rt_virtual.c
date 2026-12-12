/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The virtual runtime: nodes on the air run by one thread on one
 * virtual clock (dw1000/emulation_sim.h). No lock and no thread: every
 * call is made on the sim's creating thread, and time moves only in
 * dw1000_emulation_sim_run_until(), which pops events from one queue
 * ordered by (at, rank, tie):
 *
 *   rank  event                                   tie
 *   0     dw1000_emulation_sim_at() call          insertion sequence
 *   1     a node's deadline: emu_node_advance()   node creation index
 *   2     a node's edges: line_cb once per edge   insertion sequence
 *
 * A node has at most one rank-1 and one rank-2 entry, both kept by its
 * leave: the rank-1 entry is keyed on emu_core_next_deadline(), and the
 * rank-2 entry is queued when the input handed edges to the runtime
 * (e->irq_pending, node.c's e_out_send()) and none is queued.
 *
 * A missed or misordered event would reorder or hang a run without a
 * word, so what run_until finds wrong on return is fatal: an edge still
 * owed, a deadline at or before the end, more events than a test needs.
 */

#include <stdbool.h>
#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <pthread.h>

#include "dw1000/emulation_sim.h"

#include "node.h"
#include "air.h"


/* More events in one run_until() than any test needs: a livelock. */
#define E_SIM_EVENT_CAP		1000000u

/* Not in the queue. */
#define E_EV_NOWHERE		SIZE_MAX

enum e_ev_rank {
    E_EV_CALL     = 0,		/* dw1000_emulation_sim_at()   */
    E_EV_DEADLINE = 1,		/* a node's earliest deadline  */
    E_EV_IRQ      = 2,		/* a node's edges to deliver   */
};

struct e_vnode;

/* A queue entry. A call is allocated by dw1000_emulation_sim_at() and
 * freed once run; a node's two entries are part of the node.
 */
struct e_ev {
    emu_time_t		at;
    enum e_ev_rank	rank;
    uint64_t		tie;
    size_t		pos;		/* index in the heap, or E_EV_NOWHERE */
    void	       (*fn)(void *arg);	/* E_EV_CALL */
    void		*arg;
    struct e_vnode	*node;		/* E_EV_DEADLINE, E_EV_IRQ */
};

/* A sim node, its runtime context and its entries in one allocation: e
 * first, so that e->rt_ctx and the node are the same address.
 */
struct e_vnode {
    struct dw1000_emulation	 e;
    struct dw1000_emulation_sim	*sim;
    struct e_vnode		*next;		/* the sim's nodes, by index */
    bool			 held;		/* inside enter/leave */
    struct e_ev			 deadline;
    struct e_ev			 irq;
};

struct dw1000_emulation_sim {
    pthread_t		 owner;		/* the creating thread */
    emu_time_t		 now;
    bool		 running;	/* inside run_until() */
    uint64_t		 seq;		/* the next insertion sequence */
    unsigned		 nodes;		/* the next node creation index */
    struct e_vnode	*first;
    struct e_vnode     **last;		/* where the next node links */
    struct e_ev	       **heap;		/* a binary min-heap on e_ev_before */
    size_t		 len;
    size_t		 cap;
};


/*-- The thread --------------------------------------------------------*/

static void e_sim_owner(const struct dw1000_emulation_sim *sim,
			const char *what) {
    if (!pthread_equal(pthread_self(), sim->owner))
	EMU_FATAL("%s: not on the thread that created the sim", what);
}


/*-- The queue ---------------------------------------------------------*/

static bool e_ev_before(const struct e_ev *a, const struct e_ev *b) {
    if (a->at != b->at)
	return a->at < b->at;
    if (a->rank != b->rank)
	return a->rank < b->rank;
    return a->tie < b->tie;
}

static void e_heap_put(struct dw1000_emulation_sim *sim, size_t i,
		       struct e_ev *ev) {
    sim->heap[i] = ev;
    ev->pos      = i;
}

static void e_heap_up(struct dw1000_emulation_sim *sim, size_t i) {
    struct e_ev *ev = sim->heap[i];

    while (i > 0) {
	size_t parent = (i - 1) / 2;
	if (!e_ev_before(ev, sim->heap[parent]))
	    break;
	e_heap_put(sim, i, sim->heap[parent]);
	i = parent;
    }
    e_heap_put(sim, i, ev);
}

static void e_heap_down(struct dw1000_emulation_sim *sim, size_t i) {
    struct e_ev *ev = sim->heap[i];

    for (;;) {
	size_t child = 2 * i + 1;
	if (child >= sim->len)
	    break;
	if ((child + 1 < sim->len) &&
	    e_ev_before(sim->heap[child + 1], sim->heap[child]))
	    child++;
	if (!e_ev_before(sim->heap[child], ev))
	    break;
	e_heap_put(sim, i, sim->heap[child]);
	i = child;
    }
    e_heap_put(sim, i, ev);
}

static void e_queue_push(struct dw1000_emulation_sim *sim, struct e_ev *ev) {
    if (sim->len == sim->cap) {
	size_t cap = (sim->cap == 0) ? 64 : 2 * sim->cap;
	struct e_ev **heap = realloc(sim->heap, cap * sizeof(*heap));
	if (heap == NULL)
	    EMU_FATAL("out of memory queuing a sim event");
	sim->heap = heap;
	sim->cap  = cap;
    }
    sim->heap[sim->len] = ev;
    e_heap_up(sim, sim->len++);
}

static void e_queue_remove(struct dw1000_emulation_sim *sim, struct e_ev *ev) {
    size_t i = ev->pos;

    ev->pos = E_EV_NOWHERE;
    if (--sim->len == i)
	return;

    // The last entry fills the hole, then moves to where its key says.
    struct e_ev *moved = sim->heap[sim->len];
    e_heap_put(sim, i, moved);
    e_heap_up(sim, i);
    e_heap_down(sim, moved->pos);
}

static struct e_ev *e_queue_pop(struct dw1000_emulation_sim *sim) {
    struct e_ev *ev = sim->heap[0];

    e_queue_remove(sim, ev);
    return ev;
}


/*-- The hold ----------------------------------------------------------*/

static emu_time_t e_virtual_now(struct dw1000_emulation *e) {
    const struct e_vnode *n = e->rt_ctx;
    return n->sim->now;
}

static void e_virtual_enter(struct dw1000_emulation *e) {
    struct e_vnode *n = e->rt_ctx;

    e_sim_owner(n->sim, "a sim node's input");
    E_ASSERT_UNLOCKED(e);
    if (n->held)
	EMU_FATAL("a sim node's input from inside its own hold");
    n->held = true;
#if defined(DW1000_EMULATION_TEST_HOOKS)
    e_held = e;
#endif
}

/* The node's rank-1 entry follows its earliest deadline, armed, moved or
 * disarmed by the hold; its rank-2 entry is queued at now for the edges
 * the hold handed over, unless one is queued already.
 */
static void e_virtual_leave(struct dw1000_emulation *e) {
    struct e_vnode		*n   = e->rt_ctx;
    struct dw1000_emulation_sim *sim = n->sim;
    emu_time_t			 at  = 0;

    E_ASSERT_LOCKED(e);
    if (emu_core_next_deadline(&e->core, &at)) {
	/* A deadline the core arms at or before now is due at once, as
	 * the live deadline thread fires it on its next pass: keyed at
	 * now, it runs in this instant, in rank order, and the clock
	 * never moves back.
	 */
	if (at < sim->now)
	    at = sim->now;
	if (n->deadline.pos == E_EV_NOWHERE) {
	    n->deadline.at = at;
	    e_queue_push(sim, &n->deadline);
	} else if (n->deadline.at != at) {
	    e_queue_remove(sim, &n->deadline);
	    n->deadline.at = at;
	    e_queue_push(sim, &n->deadline);
	}
    } else if (n->deadline.pos != E_EV_NOWHERE) {
	e_queue_remove(sim, &n->deadline);
    }

    if ((e->irq_pending > 0) && (n->irq.pos == E_EV_NOWHERE)) {
	n->irq.at  = sim->now;
	n->irq.tie = sim->seq++;
	e_queue_push(sim, &n->irq);
    }

#if defined(DW1000_EMULATION_TEST_HOOKS)
    e_held = NULL;
#endif
    n->held = false;
}

static void e_virtual_stop(struct dw1000_emulation *e) {
    (void)e;
}

static void e_virtual_destroy(struct dw1000_emulation *e) {
    (void)e;
    EMU_FATAL("a sim node is freed by dw1000_emulation_sim_destroy()");
}

static const struct emu_runtime e_virtual_runtime = {
    .name    = "sim",
    .now     = e_virtual_now,
    .enter   = e_virtual_enter,
    .leave   = e_virtual_leave,
    .stop    = e_virtual_stop,
    .destroy = e_virtual_destroy,
};


/*-- Life --------------------------------------------------------------*/

struct dw1000_emulation_sim *dw1000_emulation_sim_create(uint64_t start) {
    struct dw1000_emulation_sim *sim = calloc(1, sizeof(*sim));
    if (sim == NULL)
	EMU_FATAL("out of memory allocating the sim");

    sim->owner = pthread_self();
    sim->now   = start;
    sim->last  = &sim->first;
    return sim;
}

struct dw1000_emulation *
dw1000_emulation_sim_node(struct dw1000_emulation_sim *sim,
			  const struct dw1000_emulation_air *air, void *ctx,
			  void (*line_cb)(int line, void *args),
			  void *line_args) {
    e_sim_owner(sim, "dw1000_emulation_sim_node()");

    struct e_vnode *n = calloc(1, sizeof(*n));
    if (n == NULL)
	EMU_FATAL("out of memory allocating the emulation");
    struct dw1000_emulation *e = &n->e;

    e->rt         = &e_virtual_runtime;
    e->rt_ctx     = n;
    e->medium     = &emu_medium_air;
    e->medium_ctx = e_air_new(air, ctx);
    e->line_cb    = line_cb;
    e->line_args  = line_args;
    emu_core_init(&e->core);

    n->sim           = sim;
    n->deadline.rank = E_EV_DEADLINE;
    n->deadline.tie  = sim->nodes++;
    n->deadline.pos  = E_EV_NOWHERE;
    n->deadline.node = n;
    n->irq.rank      = E_EV_IRQ;
    n->irq.pos       = E_EV_NOWHERE;
    n->irq.node      = n;

    *sim->last = n;
    sim->last  = &n->next;
    return e;
}

void dw1000_emulation_sim_destroy(struct dw1000_emulation_sim *sim) {
    if (sim == NULL)
	return;
    e_sim_owner(sim, "dw1000_emulation_sim_destroy()");
    if (sim->running)
	EMU_FATAL("dw1000_emulation_sim_destroy() from inside a run");

    for (size_t i = 0 ; i < sim->len ; i++)
	if (sim->heap[i]->rank == E_EV_CALL)
	    free(sim->heap[i]);
    free(sim->heap);

    struct e_vnode *n = sim->first;
    while (n != NULL) {
	struct e_vnode *next = n->next;
	n->e.medium->detach(n->e.medium_ctx, &n->e);
	free(n);
	n = next;
    }
    free(sim);
}


/*-- Time --------------------------------------------------------------*/

uint64_t dw1000_emulation_sim_now(const struct dw1000_emulation_sim *sim) {
    e_sim_owner(sim, "dw1000_emulation_sim_now()");
    return sim->now;
}

bool dw1000_emulation_sim_next(const struct dw1000_emulation_sim *sim,
			       uint64_t *at) {
    e_sim_owner(sim, "dw1000_emulation_sim_next()");
    if (sim->len == 0)
	return false;
    *at = sim->heap[0]->at;
    return true;
}

void dw1000_emulation_sim_at(struct dw1000_emulation_sim *sim, uint64_t at,
			     void (*fn)(void *arg), void *arg) {
    e_sim_owner(sim, "dw1000_emulation_sim_at()");
    if (at < sim->now)
	EMU_FATAL("dw1000_emulation_sim_at() before now");

    struct e_ev *ev = calloc(1, sizeof(*ev));
    if (ev == NULL)
	EMU_FATAL("out of memory queuing a sim event");
    ev->at   = at;
    ev->rank = E_EV_CALL;
    ev->tie  = sim->seq++;
    ev->pos  = E_EV_NOWHERE;
    ev->fn   = fn;
    ev->arg  = arg;
    e_queue_push(sim, ev);
}

/* The edges handed over by the time the entry runs: one line_cb call
 * each, outside the hold. The edges that a callback's own driver calls
 * hand over queue the entry again, after this one.
 */
static void e_virtual_irq(struct e_vnode *n) {
    struct dw1000_emulation *e     = &n->e;
    unsigned		     edges = e->irq_pending;

    for (unsigned i = 0 ; i < edges ; i++) {
	e->irq_pending--;
	e->line_cb(DW1000_IOLINE_IRQ, e->line_args);
    }
}

static void e_virtual_run(struct e_ev *ev) {
    switch (ev->rank) {
    case E_EV_CALL:
	ev->fn(ev->arg);
	free(ev);
	break;
    case E_EV_DEADLINE:
	emu_node_advance(&ev->node->e);
	break;
    case E_EV_IRQ:
	e_virtual_irq(ev->node);
	break;
    }
}

/* What no run may leave behind: an edge not delivered, a deadline due
 * and not run.
 */
static void e_virtual_check(const struct dw1000_emulation_sim *sim,
			    emu_time_t t) {
    for (const struct e_vnode *n = sim->first ; n != NULL ; n = n->next) {
	const struct dw1000_emulation *e = &n->e;
	emu_time_t at;

	if ((emu_core_irq_edges(&e->core) != 0) || (e->irq_pending != 0))
	    EMU_FATAL("sim node %" PRIu64 " still owes a line callback",
		      n->deadline.tie);
	if (emu_core_next_deadline(&e->core, &at) && (at <= t))
	    EMU_FATAL("sim node %" PRIu64 " has a deadline not run",
		      n->deadline.tie);
    }
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_sim_jump(struct dw1000_emulation_sim *sim, uint64_t t) {
    e_sim_owner(sim, "dw1000_emulation_sim_jump()");
    if (sim->running)
	EMU_FATAL("dw1000_emulation_sim_jump() from inside a run");
    if (t < sim->now)
	EMU_FATAL("dw1000_emulation_sim_jump() before now");
    for (const struct e_vnode *n = sim->first ; n != NULL ; n = n->next)
	if (n->held)
	    EMU_FATAL("dw1000_emulation_sim_jump() inside a node's hold");

    /* A line callback owed is keyed at the instant its edges were
     * handed over: re-keyed at t, or run_until would set the clock
     * back to it. Anything else due before t would be skipped. */
    for (size_t i = 0 ; i < sim->len ; i++) {
	const struct e_ev *ev = sim->heap[i];
	if ((ev->at < t) && (ev->rank != E_EV_IRQ))
	    EMU_FATAL("dw1000_emulation_sim_jump() over an event due before"
		      " its instant");
    }
    for (struct e_vnode *n = sim->first ; n != NULL ; n = n->next) {
	if ((n->irq.pos != E_EV_NOWHERE) && (n->irq.at < t)) {
	    e_queue_remove(sim, &n->irq);
	    n->irq.at = t;
	    e_queue_push(sim, &n->irq);
	}
    }
    sim->now = t;
}
#endif

void dw1000_emulation_sim_run_until(struct dw1000_emulation_sim *sim,
				    uint64_t t) {
    e_sim_owner(sim, "dw1000_emulation_sim_run_until()");
    if (sim->running)
	EMU_FATAL("dw1000_emulation_sim_run_until() from inside a run");
    if (t < sim->now)
	EMU_FATAL("dw1000_emulation_sim_run_until() before now");

    sim->running = true;
    for (unsigned count = 0 ; (sim->len > 0) && (sim->heap[0]->at <= t) ;) {
	if (++count > E_SIM_EVENT_CAP)
	    EMU_FATAL("more than %u sim events in one run_until()",
		      E_SIM_EVENT_CAP);
	struct e_ev *ev = e_queue_pop(sim);
	sim->now = ev->at;
	e_virtual_run(ev);
    }
    sim->now     = t;
    sim->running = false;

    e_virtual_check(sim, t);
}
