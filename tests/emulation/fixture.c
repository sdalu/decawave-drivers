/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The emulation tests' medium: the air (fx) and the wire (fx_wire).
 * fixture.h says what each does.
 */

#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "dw1000/dw1000.h"
#include "dw1000/emulation.h"
#include "dw1000/emulation_sim.h"
#include "rsvc.h"

#include "fixture.h"
#include "stub.h"


#define FX_CLOCK_MASK   ((1ull << DW1000_TIME_CLOCK_BITS) - 1)
#define FX_WIRE_SEED    0x5EEDF00Du

/* A fixture's own mistake: nothing sensible follows it. */
static void
fx_fatal(const char *what)
{
    fprintf(stderr, "fixture: %s\n", what);
    abort();
}


/*----------------------------------------------------------------------*/
/* The air                                                              */
/*----------------------------------------------------------------------*/

enum fx_ev_kind { FX_EV_CALL, FX_EV_DELIVER, FX_EV_COMPLETE };

/* A call run at due: by the courier on live, by the sim on the sim. */
struct fx_ev {
    struct fx_ev   *next;
    struct fx      *f;
    struct timespec due;                /* CLOCK_MONOTONIC, live only */
    enum fx_ev_kind kind;
    void          (*fn)(struct fx *f, void *arg);  /* FX_EV_CALL */
    void           *arg;
    uint8_t         frame[DW1000_FRAME_MAXSIZE];   /* FX_EV_DELIVER */
    size_t          len;
    bool            ranging;
    uint32_t        seq;                           /* FX_EV_COMPLETE */
    uint16_t        antd;
};

/* A completion held back (hold_tx_done, hold_for_step), with its send's
 * frame for the answer.
 */
struct fx_held {
    uint32_t seq;
    uint64_t stamp;                     /* taken at the send */
    bool     by_step;                   /* fx_release_held() lets it go */
    bool     answer;                    /* answer_tx, at the send */
    bool     ranging;
    size_t   len;
    uint8_t  frame[DW1000_FRAME_MAXSIZE];
};

struct fx {
    struct dw1000_emulation     *e;     /* set before any thread reads it */
    struct dw1000_emulation_sim *sim;   /* NULL on live */

    pthread_mutex_t  lock;              /* guards policy, counts */
    struct fx_policy policy;
    struct fx_counts counts;
    bool             have_frame;        /* counts.frame holds a send */
    struct fx_held  *held;              /* the completion held, or NULL */

    pthread_mutex_t  clock;             /* guards queue, stop */
    pthread_cond_t   wake;              /* on CLOCK_MONOTONIC */
    struct fx_ev    *queue;             /* live: by due, then by arrival;
                                         * sim: not run yet, any order */
    bool             stop;
    /* Live only: the courier serves the two lead steps that need chip
     * time inside one driver call (tx_lead_measure, tx_late_no_retry in
     * the profiling builds). */
    pthread_t        courier;
};

uint64_t
fx_now(struct fx *f)
{
    if (f->sim != NULL)
	return dw1000_emulation_sim_now(f->sim);
    return dw1000_emulation_clock();
}

static void
fx_deliver_now(struct fx *f, const uint8_t *frame, size_t len, bool ranging)
{
    uint64_t stamp = fx_now(f);

    pthread_mutex_lock(&f->lock);
    f->counts.rx_time       = stamp;
    f->counts.last_rx_stamp = stamp;
    pthread_mutex_unlock(&f->lock);

    dw1000_emulation_air_rx(f->e, stamp, ranging, frame, len);
}

/* The port asserts that TX_STAMP less its own TX_ANTD lands on a 512-tick
 * boundary: round first, then add the antenna delay the node supplied.
 */
static uint64_t
fx_tx_stamp(struct fx *f, uint16_t antd)
{
    return (DW1000_CLOCK_ROUNDUP(fx_now(f)) + antd) & FX_CLOCK_MASK;
}

static void
fx_complete_now(struct fx *f, uint32_t seq, uint16_t antd)
{
    uint64_t stamp = fx_tx_stamp(f, antd);

    pthread_mutex_lock(&f->lock);
    f->counts.tx_done_time = stamp;
    pthread_mutex_unlock(&f->lock);

    dw1000_emulation_air_tx_done(f->e, stamp, seq);
}

static void
fx_ev_run(struct fx *f, struct fx_ev *ev)
{
    switch (ev->kind) {
    case FX_EV_CALL:
	ev->fn(f, ev->arg);
	break;
    case FX_EV_DELIVER:
	fx_deliver_now(f, ev->frame, ev->len, ev->ranging);
	break;
    case FX_EV_COMPLETE:
	fx_complete_now(f, ev->seq, ev->antd);
	break;
    }
}

static bool
ts_before(const struct timespec *a, const struct timespec *b)
{
    return a->tv_sec < b->tv_sec ||
	   (a->tv_sec == b->tv_sec && a->tv_nsec < b->tv_nsec);
}

/* The sim runs @p arg, an event of the fixture's: out of the list of
 * those not run yet, run, freed.
 */
static void
fx_ev_sim_run(void *arg)
{
    struct fx_ev  *ev = arg;
    struct fx     *f  = ev->f;
    struct fx_ev **p;

    for (p = &f->queue; *p != ev; p = &(*p)->next)
	;
    *p = ev->next;

    fx_ev_run(f, ev);
    free(ev);
}

/* Queue @p ev @p ticks from now, after every event due no later: on the
 * sim, as a dw1000_emulation_sim_at() call, kept in the list until it
 * runs, so that fx_destroy() frees one that never did.
 */
static void
fx_ev_queue(struct fx *f, struct fx_ev *ev, uint64_t ticks)
{
    /* ticks to ns: DW1000_TIME_CLOCK_HZ is 63.8976 GHz */
    uint64_t ns = ticks * 10000ull / 638976ull;
    struct fx_ev **p;

    ev->f = f;
    if (f->sim != NULL) {
	ev->next = f->queue;
	f->queue = ev;
	dw1000_emulation_sim_at(f->sim, dw1000_emulation_sim_now(f->sim) +
				ticks, fx_ev_sim_run, ev);
	return;
    }

    clock_gettime(CLOCK_MONOTONIC, &ev->due);
    ev->due.tv_sec  += (time_t)(ns / 1000000000ull);
    ev->due.tv_nsec += (long)(ns % 1000000000ull);
    if (ev->due.tv_nsec >= 1000000000L) {
	ev->due.tv_sec  += 1;
	ev->due.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&f->clock);
    for (p = &f->queue; *p != NULL && !ts_before(&ev->due, &(*p)->due);
	 p = &(*p)->next)
	;
    ev->next = *p;
    *p       = ev;
    pthread_cond_signal(&f->wake);
    pthread_mutex_unlock(&f->clock);
}

static struct fx_ev *
fx_ev_new(enum fx_ev_kind kind)
{
    struct fx_ev *ev = calloc(1, sizeof(*ev));

    if (ev == NULL)
	fx_fatal("out of memory queuing a courier event");
    ev->kind = kind;
    return ev;
}

static void *
fx_courier(void *arg)
{
    struct fx *f = arg;

    pthread_mutex_lock(&f->clock);
    while (!f->stop) {
	struct timespec now;
	struct fx_ev   *ev = f->queue;

	if (ev == NULL) {
	    pthread_cond_wait(&f->wake, &f->clock);
	    continue;
	}
	clock_gettime(CLOCK_MONOTONIC, &now);
	if (ts_before(&now, &ev->due)) {
	    (void)pthread_cond_timedwait(&f->wake, &f->clock, &ev->due);
	    continue;
	}
	f->queue = ev->next;
	pthread_mutex_unlock(&f->clock);

	fx_ev_run(f, ev);
	free(ev);

	pthread_mutex_lock(&f->clock);
    }
    pthread_mutex_unlock(&f->clock);
    return NULL;
}

void
fx_after(struct fx *f, uint64_t ticks,
	 void (*fn)(struct fx *f, void *arg), void *arg)
{
    if (ticks == 0) {
	fn(f, arg);
	return;
    }

    struct fx_ev *ev = fx_ev_new(FX_EV_CALL);
    ev->fn  = fn;
    ev->arg = arg;
    fx_ev_queue(f, ev, ticks);
}

void
fx_deliver(struct fx *f, uint64_t after,
	   const uint8_t *frame, size_t len, bool ranging)
{
    if (after == 0) {
	fx_deliver_now(f, frame, len, ranging);
	return;
    }
    if (len > DW1000_FRAME_MAXSIZE)
	fx_fatal("a frame to deliver is longer than a frame");

    struct fx_ev *ev = fx_ev_new(FX_EV_DELIVER);
    memcpy(ev->frame, frame, len);
    ev->len     = len;
    ev->ranging = ranging;
    fx_ev_queue(f, ev, after);
}

void
fx_complete(struct fx *f, uint64_t after, uint32_t seq, uint16_t antd)
{
    if (after == 0) {
	fx_complete_now(f, seq, antd);
	return;
    }

    struct fx_ev *ev = fx_ev_new(FX_EV_COMPLETE);
    ev->seq  = seq;
    ev->antd = antd;
    fx_ev_queue(f, ev, after);
}

#define FX_BURST_PAYLOAD_LEN    (FX_BURST_FRAME_LEN - DW1000_CRC_LENGTH)

size_t
fx_burst_frame(uint8_t *frame, unsigned id)
{
    uint16_t fcs;

    memset(frame, 0xA5, FX_BURST_PAYLOAD_LEN);
    frame[0] = (uint8_t)id;
    fcs = crc16_ccitt(frame, FX_BURST_PAYLOAD_LEN);
    frame[FX_BURST_PAYLOAD_LEN    ] = (uint8_t)(fcs & 0xFF);
    frame[FX_BURST_PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    return FX_BURST_FRAME_LEN;
}

/* The burst an RX_CONFIG asked for, back to back, each stamped now and
 * counted landed once the node has taken it.
 */
static void
fx_burst_send(struct fx *f, unsigned first, unsigned n, int corrupt)
{
    for (unsigned i = 0; i < n; i++) {
	uint8_t frame[FX_BURST_FRAME_LEN];
	size_t  len = fx_burst_frame(frame, first + i);

	if (corrupt >= 0 && (unsigned)corrupt == i)
	    frame[len - 1] ^= 0xFF;
	fx_deliver_now(f, frame, len, false);

	pthread_mutex_lock(&f->lock);
	f->counts.landed++;
	pthread_mutex_unlock(&f->lock);
    }
}

/* The held completion, then its answer if its send asked for one. */
static void
fx_held_send(struct fx *f, struct fx_held *h)
{
    dw1000_emulation_air_tx_done(f->e, h->stamp, h->seq);
    if (h->answer)
	fx_deliver_now(f, h->frame, h->len, h->ranging);
    free(h);
}

/* Hold the completion of @p tx, as the policy asks: called with f->lock
 * held, and none taken yet.
 */
static void
fx_hold(struct fx *f, const struct dw1000_emulation_tx *tx)
{
    struct fx_held *h = calloc(1, sizeof(*h));

    if (h == NULL)
	fx_fatal("out of memory holding a completion");
    h->seq     = tx->seq;
    h->stamp   = fx_tx_stamp(f, tx->antenna_delay);
    h->by_step = f->policy.hold_for_step;
    h->answer  = f->policy.answer_tx;
    h->ranging = tx->ranging;
    h->len     = tx->len;
    memcpy(h->frame, tx->frame, tx->len);

    f->counts.tx_done_time = h->stamp;
    f->held                = h;
    f->policy.hold_tx_done  = false;
    f->policy.hold_for_step = false;
}

/* A send: keep its frame, then hold its completion, or complete it and
 * answer it if asked. A completion held for the next send goes first.
 */
static void
fx_air_tx(void *ctx, struct dw1000_emulation *e,
	  const struct dw1000_emulation_tx *tx)
{
    struct fx      *f    = ctx;
    uint64_t        now  = fx_now(f);
    struct fx_held *late = NULL;
    uint64_t        delay;
    bool            answer;
    bool            hold;

    (void)e;
    if (tx->len > sizeof(f->counts.frame))
	fx_fatal("the node sent a frame longer than a frame");

    pthread_mutex_lock(&f->lock);
    memcpy(f->counts.frame, tx->frame, tx->len);
    f->counts.framelen   = tx->len;
    f->counts.ranging    = tx->ranging;
    f->counts.tx_seen_at = now;
    f->counts.tx++;
    f->have_frame = true;
    delay  = f->policy.tx_done_delay;
    answer = f->policy.answer_tx;
    hold   = f->held == NULL &&
	     (f->policy.hold_tx_done || f->policy.hold_for_step);
    if (f->held != NULL && !f->held->by_step) {
	late    = f->held;
	f->held = NULL;
	f->counts.held_sent++;
    }
    if (hold)
	fx_hold(f, tx);
    pthread_mutex_unlock(&f->lock);

    if (late != NULL)
	fx_held_send(f, late);
    if (hold)
	return;
    fx_complete(f, delay, tx->seq, tx->antenna_delay);
    if (answer)
	fx_deliver(f, delay, tx->frame, tx->len, tx->ranging);
}

/* A receiver enable: the burst asked for, if any, then the frame kept,
 * unless told not to. Both burst knobs go back to none either way.
 */
static void
fx_air_rx_on(void *ctx, struct dw1000_emulation *e)
{
    struct fx *f = ctx;
    uint8_t    frame[DW1000_FRAME_MAXSIZE];
    size_t     len     = 0;
    bool       ranging = false;
    bool       deliver;
    uint64_t   delay   = 0;
    unsigned   burst, first;
    int        corrupt;

    (void)e;
    pthread_mutex_lock(&f->lock);
    f->counts.rx_config++;
    burst   = f->policy.burst;
    corrupt = f->policy.corrupt;
    first   = f->counts.sent;
    f->counts.sent   += burst;
    f->policy.burst   = 0;
    f->policy.corrupt = -1;
    deliver = f->policy.deliver && !f->policy.silent && f->have_frame;
    if (deliver) {
	f->counts.delivered++;
	if (f->counts.delivered == f->policy.corrupt_nth)
	    f->counts.frame[f->counts.framelen - 1] ^= 0xFF;
	len     = f->counts.framelen;
	ranging = f->counts.ranging;
	delay   = f->policy.rx_frame_delay;
	memcpy(frame, f->counts.frame, len);
    }
    pthread_mutex_unlock(&f->lock);

    fx_burst_send(f, first, burst, corrupt);
    if (deliver)
	fx_deliver(f, delay, frame, len, ranging);
}

static const struct dw1000_emulation_air fx_air = {
    .tx    = fx_air_tx,
    .rx_on = fx_air_rx_on,
};

/* A fixture with the default policy and no node yet. */
static struct fx *
fx_new(void)
{
    struct fx          *f = calloc(1, sizeof(*f));
    pthread_condattr_t  ca;

    if (f == NULL)
	fx_fatal("out of memory creating the fixture");

    pthread_mutex_init(&f->lock, NULL);
    pthread_mutex_init(&f->clock, NULL);
    if (pthread_condattr_init(&ca) != 0 ||
	pthread_condattr_setclock(&ca, CLOCK_MONOTONIC) != 0 ||
	pthread_cond_init(&f->wake, &ca) != 0)
	fx_fatal("cannot make the courier's condition variable");
    pthread_condattr_destroy(&ca);

    f->policy.deliver = true;
    f->policy.corrupt = -1;
    return f;
}

struct fx *
fx_create_live(void (*line_cb)(int line, void *args), void *args)
{
    struct fx *f = fx_new();

    f->e = dw1000_emulation_create_air(&fx_air, f, line_cb, args);
    if (f->e == NULL)
	fx_fatal("dw1000_emulation_create_air failed");

    if (pthread_create(&f->courier, NULL, fx_courier, f) != 0)
	fx_fatal("cannot start the courier");
    return f;
}

struct fx *
fx_create_sim(uint64_t start, void (*line_cb)(int line, void *args),
	      void *args)
{
    struct fx *f = fx_new();

    f->sim = dw1000_emulation_sim_create(start);
    f->e   = dw1000_emulation_sim_node(f->sim, &fx_air, f, line_cb, args);
    return f;
}

void
fx_destroy(struct fx *f)
{
    if (f->sim != NULL) {
	// The node goes with its sim, and the events not run with it.
	dw1000_emulation_sim_destroy(f->sim);
    } else {
	pthread_mutex_lock(&f->clock);
	f->stop = true;
	pthread_cond_signal(&f->wake);
	pthread_mutex_unlock(&f->clock);
	pthread_join(f->courier, NULL);

	/* The model's threads may still queue: free the queue after
	 * them.
	 */
	dw1000_emulation_stop(f->e);
	dw1000_emulation_destroy(f->e);
    }

    while (f->queue != NULL) {
	struct fx_ev *ev = f->queue;
	f->queue = ev->next;
	free(ev);
    }
    free(f->held);
    pthread_cond_destroy(&f->wake);
    pthread_mutex_destroy(&f->clock);
    pthread_mutex_destroy(&f->lock);
    free(f);
}

struct dw1000_emulation *
fx_emulation(struct fx *f)
{
    return f->e;
}

struct dw1000_emulation_sim *
fx_sim(struct fx *f)
{
    return f->sim;
}

void
fx_quiet(struct fx *f)
{
    if (f->sim == NULL)
	fx_fatal("fx_quiet() on a live fixture");
    dw1000_emulation_sim_run_until(f->sim, dw1000_emulation_sim_now(f->sim));
}

struct fx_policy *
fx_lock(struct fx *f)
{
    pthread_mutex_lock(&f->lock);
    return &f->policy;
}

void
fx_unlock(struct fx *f)
{
    pthread_mutex_unlock(&f->lock);
}

struct fx_counts
fx_counts(struct fx *f)
{
    pthread_mutex_lock(&f->lock);
    struct fx_counts c = f->counts;
    pthread_mutex_unlock(&f->lock);
    return c;
}

bool
fx_release_held(struct fx *f)
{
    pthread_mutex_lock(&f->lock);
    struct fx_held *h = f->held;
    f->held                 = NULL;
    f->policy.hold_tx_done  = false;
    f->policy.hold_for_step = false;
    if (h != NULL)
	f->counts.held_sent++;
    pthread_mutex_unlock(&f->lock);

    if (h == NULL)
	return false;
    fx_held_send(f, h);
    return true;
}


/*----------------------------------------------------------------------*/
/* The wire                                                             */
/*----------------------------------------------------------------------*/

struct fx_wire {
    int      fd;                        /* the bound server socket */
    char     dir[128];
    char     path[sizeof(((struct sockaddr_un *)0)->sun_path)];
    pthread_t thread;

    pthread_mutex_t       lock;         /* guards everything below */
    struct fx_wire_policy policy;
    struct fx_counts      counts;
    bool                  have_frame;   /* counts.frame holds a send */
    uint8_t               queued[DW1000_FRAME_MAXSIZE];
    size_t                queuedlen;    /* 0: nothing queued */
    struct sockaddr_un    peer;         /* who sent RSVC_OPEN last */
    socklen_t             peerlen;      /* 0 until one has */
};

/* Interrupt datagrams the protocol does not allow: too short to hold the
 * type, an RX that stops inside its header, an RX with a one-byte frame
 * (no room for the FCS), an RX whose frame is longer than the model's
 * packet carries, and a TX_DONE without its timestamp. The node has to
 * drop each and carry on.
 */
static void
fx_wire_send_malformed(struct fx_wire *w, const struct sockaddr_un *peer,
		       socklen_t peerlen)
{
    struct dw1000_driver_iopkt pkt;
    const size_t frame_off = offsetof(struct dw1000_driver_iopkt, rx.frame);
    size_t big = sizeof(pkt.rx.frame) + 1;

    memset(&pkt, 0, sizeof(pkt));
    pkt.type = DW1000_RSVC_RX;

    /* Nothing at all, then the id without the type */
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, NULL, 0);
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, DW1000_DRIVER_PKT_HDRLEN - 1);

    /* The type and no body, then a body that stops before the frame */
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, DW1000_DRIVER_PKT_HDRLEN);
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, frame_off);

    /* A frame shorter than its FCS */
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, frame_off + 1);

    /* A frame longer than the packet holds, when the medium can carry
     * one: its payload is capped by RSVC_DATA_MAXLEN.
     */
    if (frame_off + big <= RSVC_DATA_MAXLEN) {
	uint8_t buf[RSVC_DATA_MAXLEN];

	memset(buf, 0, sizeof(buf));
	memcpy(buf, &pkt, frame_off);
	stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		  RSVC_HDR_FLG_INTERRUPT, buf, frame_off + big);
    }

    /* A completion that stops before its timestamp */
    pkt.type = DW1000_RSVC_TX_DONE;
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, DW1000_DRIVER_PKT_HDRLEN);
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt,
	      offsetof(struct dw1000_driver_iopkt, tx_done.timestamp) + 4);

    /* A type nobody defined */
    pkt.type = 0xee;
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, DW1000_DRIVER_PKT_HDRLEN);
}

/* A TX: keep the frame, answer, then complete it. */
static void
fx_wire_tx(struct fx_wire *w, const struct sockaddr_un *peer,
	   socklen_t peerlen, uint64_t id, const struct dw1000_driver_iopkt *in,
	   size_t paylen)
{
    size_t   framelen = paylen - offsetof(struct dw1000_driver_iopkt, tx.frame);
    uint64_t now      = dw1000_emulation_clock();
    uint64_t stamp    = (DW1000_CLOCK_ROUNDUP(now) + in->tx.antenna_delay)
			& FX_CLOCK_MASK;
    struct dw1000_driver_iopkt out;

    pthread_mutex_lock(&w->lock);
    memcpy(w->counts.frame, in->tx.frame, framelen);
    w->counts.framelen     = framelen;
    w->counts.ranging      = (in->tx.flags & DW1000_RSVC_FLG_RANGING) != 0;
    w->counts.tx_seen_at   = now;
    w->counts.tx_done_time = stamp;
    w->counts.tx++;
    w->have_frame = true;
    pthread_mutex_unlock(&w->lock);

    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

    memset(&out, 0, sizeof(out));
    out.drvid             = in->drvid;
    out.type              = DW1000_RSVC_TX_DONE;
    out.tx_done.timestamp = stamp;
    out.tx_done.seq       = in->tx.seq;
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &out,
	      offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
	      sizeof(out.tx_done.seq));
}

/* An RX_CONFIG: answered by the policy, then the frame queued, else the
 * last TX frame, if any is due. Whether a frame is due is decided as the
 * request arrives: a step may change the policy as soon as its start
 * returns, and that must not decide what this start gets.
 */
static void
fx_wire_rx_config(struct fx_wire *w, const struct sockaddr_un *peer,
		  socklen_t peerlen, uint64_t id)
{
    struct dw1000_driver_iopkt out;
    unsigned late_ms;
    unsigned delay_ms = 0;
    bool     malformed;
    bool     deliver  = false;
    size_t   framelen = 0;

    memset(&out, 0, sizeof(out));
    pthread_mutex_lock(&w->lock);
    w->counts.rx_config++;
    if (w->policy.swallow) {
	pthread_mutex_unlock(&w->lock);
	return;                         /* no reply, deliberately */
    }
    late_ms   = w->policy.reply_late_ms;
    malformed = w->policy.malformed;
    if (!malformed && w->queuedlen > 0) {
	deliver  = true;
	framelen = w->queuedlen;
	memcpy(out.rx.frame, w->queued, framelen);
	w->queuedlen = 0;
    } else if (!malformed && w->policy.deliver && w->have_frame) {
	deliver      = true;
	framelen     = w->counts.framelen;
	out.rx.flags = w->counts.ranging ? DW1000_RSVC_FLG_RANGING : 0;
	memcpy(out.rx.frame, w->counts.frame, framelen);
    }
    if (deliver)
	delay_ms = w->policy.rx_frame_delay_ms;
    pthread_mutex_unlock(&w->lock);

    if (late_ms)
	usleep(late_ms * 1000);
    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

    if (malformed) {
	fx_wire_send_malformed(w, peer, peerlen);
	return;
    }
    if (!deliver)
	return;
    if (delay_ms)
	usleep(delay_ms * 1000);

    /* The RX interrupt carries no node-local pointer. */
    out.drvid        = 0;
    out.type         = DW1000_RSVC_RX;
    out.rx.timestamp = dw1000_emulation_clock();
    pthread_mutex_lock(&w->lock);
    w->counts.rx_time       = out.rx.timestamp;
    w->counts.last_rx_stamp = out.rx.timestamp;
    w->counts.delivered++;
    pthread_mutex_unlock(&w->lock);

    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &out,
	      offsetof(struct dw1000_driver_iopkt, rx.frame) + framelen);
}

static void
fx_wire_uwb_io(struct fx_wire *w, const struct sockaddr_un *peer,
	       socklen_t peerlen, uint64_t id, const uint8_t *payload,
	       size_t paylen)
{
    struct dw1000_driver_iopkt in;

    /* Copied out of the datagram rather than cast onto it: the payload
     * starts 11 bytes into the buffer, so a pointer into it would be a
     * misaligned pointer to a packed struct.
     */
    memset(&in, 0, sizeof(in));
    memcpy(&in, payload, paylen < sizeof(in) ? paylen : sizeof(in));

    switch (in.type) {
    case DW1000_RSVC_TX:
	if (paylen < offsetof(struct dw1000_driver_iopkt, tx.frame) ||
	    paylen > sizeof(in)) {
	    fprintf(stderr, "fx_wire: TX packet of %zu bytes\n", paylen);
	    stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, id, -1, 0, NULL, 0);
	    break;
	}
	fx_wire_tx(w, peer, peerlen, id, &in, paylen);
	break;
    case DW1000_RSVC_RX_CONFIG:
	fx_wire_rx_config(w, peer, peerlen, id);
	break;
    default:
	fprintf(stderr, "fx_wire: unknown UWB packet type 0x%02x\n", in.type);
	stub_send(w->fd, peer, peerlen, RSVC_UWB_IO, id, -1, 0, NULL, 0);
	break;
    }
}

/* One request; whether the server goes on. */
static bool
fx_wire_request(struct fx_wire *w, const struct sockaddr_un *peer,
		socklen_t peerlen, const uint8_t *buf, size_t n)
{
    struct rsvc_inhdr hdr;
    const uint8_t    *payload;
    size_t            paylen;

    memcpy(&hdr, buf, sizeof(hdr));
    payload = buf + sizeof(hdr);
    paylen  = n - sizeof(hdr);

    /* The nickname sits between the header and the payload, and only
     * RSVC_OPEN carries one. Nothing here looks a node up, so it is
     * stepped over rather than read.
     */
    if (hdr.flags & RSVC_HDR_FLG_INCLUDE_NICKNAME) {
	size_t nicklen = strnlen((const char *)payload, paylen);
	if (nicklen < paylen)
	    nicklen++;                  /* the NUL */
	payload += nicklen;
	paylen  -= nicklen;
    }

    switch (hdr.type) {
    case RSVC_OPEN:
	pthread_mutex_lock(&w->lock);
	w->peer    = *peer;
	w->peerlen = peerlen;
	pthread_mutex_unlock(&w->lock);
	stub_send(w->fd, peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	return true;

    case RSVC_SEED_GET: {
	uint32_t seed = FX_WIRE_SEED;
	stub_send(w->fd, peer, peerlen, hdr.type, hdr.id, 0, 0,
		  &seed, sizeof(seed));
	return true;
    }

    case RSVC_UWB_IO:
	if (paylen < DW1000_DRIVER_PKT_HDRLEN) {
	    fprintf(stderr, "fx_wire: short UWB packet (%zu bytes)\n", paylen);
	    stub_send(w->fd, peer, peerlen, hdr.type, hdr.id, -1, 0, NULL, 0);
	    return true;
	}
	fx_wire_uwb_io(w, peer, peerlen, hdr.id, payload, paylen);
	return true;

    /* A server outlives the connections it serves unless told to end
     * with one: close is answered always, obeyed under shutdown only.
     */
    case RSVC_CLOSE: {
	stub_send(w->fd, peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	pthread_mutex_lock(&w->lock);
	bool last = w->policy.shutdown;
	pthread_mutex_unlock(&w->lock);
	return !last;
    }

    default:
	fprintf(stderr, "fx_wire: unknown service type 0x%04x\n", hdr.type);
	stub_send(w->fd, peer, peerlen, hdr.type, hdr.id, -1, 0, NULL, 0);
	return true;
    }
}

static void *
fx_wire_serve(void *arg)
{
    struct fx_wire *w = arg;
    bool running = true;

    while (running) {
	uint8_t buf[sizeof(struct rsvc_inhdr) +
		    RSVC_NICKNAME_MAXLEN + 1 + RSVC_DATA_MAXLEN];
	struct sockaddr_un peer;
	socklen_t peerlen = sizeof(peer);
	ssize_t   n;

	n = recvfrom(w->fd, buf, sizeof(buf), 0,
		     (struct sockaddr *)&peer, &peerlen);
	if (n < 0) {
	    if (errno == EINTR)
		continue;
	    fprintf(stderr, "fx_wire: recvfrom: %s\n", strerror(errno));
	    break;
	}
	/* Zero bytes: the socket was shut down under the server, which is
	 * how fx_wire_stop() releases it. Nothing in the protocol sends
	 * an empty datagram, and a shut-down socket returns zero for ever.
	 */
	if (n == 0)
	    break;
	if ((size_t)n < sizeof(struct rsvc_inhdr)) {
	    fprintf(stderr, "fx_wire: short datagram (%zd bytes)\n", n);
	    continue;
	}
	running = fx_wire_request(w, &peer, peerlen, buf, (size_t)n);
    }
    return NULL;
}

struct fx_wire *
fx_wire_start(const char *name)
{
    struct fx_wire    *w = calloc(1, sizeof(*w));
    struct sockaddr_un addr;

    if (w == NULL)
	return NULL;
    w->fd = -1;
    w->policy.deliver = true;
    pthread_mutex_init(&w->lock, NULL);

    if (!make_socket_dir(name, w->dir, sizeof(w->dir),
			 w->path, sizeof(w->path)))
	goto err_free;

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    memcpy(addr.sun_path, w->path, strlen(w->path));

    if ((w->fd = socket(AF_UNIX, SOCK_DGRAM, 0)) < 0)
	goto err_dir;
    if (bind(w->fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
	goto err_close;
    if (pthread_create(&w->thread, NULL, fx_wire_serve, w) != 0)
	goto err_unlink;
    return w;

err_unlink:
    unlink(w->path);
err_close:
    close(w->fd);
err_dir:
    rmdir(w->dir);
err_free:
    pthread_mutex_destroy(&w->lock);
    free(w);
    return NULL;
}

const char *
fx_wire_path(const struct fx_wire *w)
{
    return w->path;
}

struct fx_wire_policy *
fx_wire_lock(struct fx_wire *w)
{
    pthread_mutex_lock(&w->lock);
    return &w->policy;
}

void
fx_wire_unlock(struct fx_wire *w)
{
    pthread_mutex_unlock(&w->lock);
}

struct fx_counts
fx_wire_counts(struct fx_wire *w)
{
    pthread_mutex_lock(&w->lock);
    struct fx_counts c = w->counts;
    pthread_mutex_unlock(&w->lock);
    return c;
}

void
fx_wire_queue_rx(struct fx_wire *w, const uint8_t *frame, size_t len)
{
    if (len == 0 || len > sizeof(w->queued))
	fx_fatal("a frame to queue is empty or longer than a frame");

    pthread_mutex_lock(&w->lock);
    memcpy(w->queued, frame, len);
    w->queuedlen = len;
    pthread_mutex_unlock(&w->lock);
}

void
fx_wire_send_rx(struct fx_wire *w, const uint8_t *frame, size_t len)
{
    struct dw1000_driver_iopkt pkt;
    struct rsvc_outhdr hdr = {
	.type  = RSVC_UWB_IO,
	.flags = RSVC_HDR_FLG_INTERRUPT,
    };
    const size_t frame_off = offsetof(struct dw1000_driver_iopkt, rx.frame);
    uint8_t buf[sizeof(struct rsvc_outhdr) + sizeof(pkt)];

    if (len > sizeof(pkt.rx.frame))
	fx_fatal("a frame to send is longer than the packet holds");

    memset(&pkt, 0, sizeof(pkt));
    pkt.type         = DW1000_RSVC_RX;
    pkt.rx.timestamp = dw1000_emulation_clock();
    memcpy(pkt.rx.frame, frame, len);
    memcpy(buf, &hdr, sizeof(hdr));
    memcpy(buf + sizeof(hdr), &pkt, frame_off + len);

    pthread_mutex_lock(&w->lock);
    struct sockaddr_un peer    = w->peer;
    socklen_t          peerlen = w->peerlen;
    pthread_mutex_unlock(&w->lock);

    /* Not stub_send(): a flood must not block on a full socket. */
    if (peerlen > 0)
	(void)sendto(w->fd, buf, sizeof(hdr) + frame_off + len, MSG_DONTWAIT,
		     (const struct sockaddr *)&peer, peerlen);
}

void
fx_wire_vanish(struct fx_wire *w)
{
    if (w->fd < 0)
	return;
    /* Wakes the server's recvfrom(), or does nothing to one that ended
     * on RSVC_CLOSE.
     */
    (void)shutdown(w->fd, SHUT_RDWR);
    pthread_join(w->thread, NULL);
    close(w->fd);
    w->fd = -1;
    unlink(w->path);
}

void
fx_wire_stop(struct fx_wire *w)
{
    fx_wire_vanish(w);
    if (rmdir(w->dir) != 0)
	fprintf(stderr, "fx_wire: cannot remove %s: %s\n", w->dir,
		strerror(errno));
    pthread_mutex_destroy(&w->lock);
    free(w);
}
