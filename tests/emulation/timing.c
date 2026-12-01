/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The parts of port/emulation that need a clock: SYS_TIME, the delayed
 * send of UM 3.3 with the lead measurement and the too-late counters
 * built on it, the delayed receive of UM 4.2, and the two receive
 * timeouts the model can raise (RXRFTO and RXPTO).
 *
 * tests/emulation/smoke.c already covers a frame going out and coming
 * back, and its medium runs a fake clock of its own stepping by a
 * millisecond per stamp: fine for checking that a timestamp arrives,
 * useless for checking when. The medium here stamps with
 * dw1000_emulation_clock() instead, the same clock the model's SYS_TIME
 * reads, which is the only way the two halves can be compared at all.
 *
 * It also holds its frames: nothing is delivered unless a step says so,
 * because a timeout is a thing that happens when no frame arrives.
 *
 * The rule smoke.c states about any medium holds here too: every
 * request is answered. The line callback here only signals, and the
 * steps run the driver from their own thread, because what they check
 * is what the driver does between two of their own actions.
 *
 * The whole run is under alarm(60): the steps here deliberately wait for
 * timeouts, so it needs more room than the smoke test's alarm(20).
 */

#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"
#include "dw1000/dw1000_lead.h"
#include "dw1000/emulation.h"
#include "dw1000/osal.h"
#include "rsvc.h"

#include "../common/check.h"
#include "stub.h"

#if defined(__FreeBSD__)
#include <sys/sysctl.h>
#include <sys/user.h>
#endif


/*----------------------------------------------------------------------*/
/* How many threads this process has                                    */
/*----------------------------------------------------------------------*/

/* Used by one step, to tell a model that was joined from one that was
 * merely abandoned. Where the answer cannot be had, the step says so and
 * checks what it still can.
 */
static int
thread_count(void)
{
#if defined(__FreeBSD__)
    int mib[4] = { CTL_KERN, KERN_PROC,
		   KERN_PROC_PID | KERN_PROC_INC_THREAD, (int)getpid() };
    size_t len = 0;
    if (sysctl(mib, 4, NULL, &len, NULL, 0) != 0)
	return -1;
    return (int)(len / sizeof(struct kinfo_proc));
#elif defined(__linux__)
    FILE *f = fopen("/proc/self/status", "r");
    char  line[256];
    int   n = -1;
    if (f == NULL)
	return -1;
    while (fgets(line, sizeof(line), f))
	if (sscanf(line, "Threads: %d", &n) == 1)
	    break;
    fclose(f);
    return n;
#else
    return -1;
#endif
}


#define STUB_SEED                       0x715E00Du


/*----------------------------------------------------------------------*/
/* The stub medium                                                      */
/*----------------------------------------------------------------------*/

struct stub {
    int      fd;
    char     path[sizeof(((struct sockaddr_un *)0)->sun_path)];

    pthread_mutex_t lock;

    /* Set by a step before it runs, read by the stub thread. */
    bool     deliver;                   /* loop a transmitted frame back */

    /* A medium serving more than one node cannot take any one node's
     * RSVC_CLOSE as its cue to shut down, and the lifecycle step opens
     * and closes thirty connections of its own. So closing is answered
     * always and obeyed only once, when main() says the run is over.
     */
    bool     shutdown;

    /* When set, an RX_CONFIG is received and simply not answered:
     * the behaviour of a server that does not know a service type, or
     * has stopped between the request and the reply.
     */
    bool     swallow;

    /* When set, an RX_CONFIG is answered, but only this long after it
     * arrived: the behaviour of a server that stalls once and recovers,
     * whose reply reaches a caller that has already given up.
     */
    unsigned reply_late_ms;

    /* When set, the completion of a send is held back this long
     * before it is sent, so that a step can act on the chip while
     * the frame is still on the air.
     */
    unsigned tx_done_delay_ms;

    /* When set, the frame an RX_CONFIG is answered with is held back
     * this long after the reply, so that it is still in the medium when
     * the step that asked for it turns the receiver off.
     */
    unsigned rx_frame_delay_ms;

    /* When set, a send is answered with its own frame right after its
     * completion, as a responder answers inside the WAIT4RESP window:
     * no RX_CONFIG asks for it, the chip's receiver being its own.
     */
    bool     answer_tx;

    /* When set, the completion of the next send is held back until the
     * send after it has been answered, and is then sent ahead of that
     * send's own: the late completion of a send the host has since
     * abandoned for another. The stub clears it as it holds one.
     */
    bool     hold_tx_done;

    /* When set, the completion of the next send is held the same way,
     * but released only by stub_release_tx_done(), from the step, and
     * not by the next send. The stub clears it as it holds one. A held
     * send that had answer_tx set is answered at that release, right
     * after its completion, as answer_tx answers an unheld one.
     */
    bool     hold_for_step;
    bool     held_by_step;              /* the held one waits for it */
    struct sockaddr_un held_peer;       /* where it goes, when released */
    socklen_t held_peerlen;

    bool     held;                      /* a completion is held */
    struct dw1000_driver_iopkt held_out;
    uint64_t held_time;                 /* what the held one carries */
    bool     held_answer;               /* answer_tx, at the held send */
    uint8_t  held_frame[DW1000_FRAME_MAXSIZE]; /* its frame, for that */
    size_t   held_framelen;
    bool     held_ranging;
    unsigned held_sent;                 /* held completions released */

    /* Written by the stub thread, read by a step once it has finished. */
    uint8_t  frame[DW1000_FRAME_MAXSIZE];
    size_t   framelen;
    bool     ranging;
    bool     have_frame;
    unsigned tx_count;                  /* TX requests seen */
    unsigned rxcfg_count;               /* RX_CONFIG requests seen */
    uint64_t tx_seen_at;                /* when the TX request arrived */
    uint64_t tx_done_time;              /* what the last TX_DONE carried */
};

static void
stub_uwb_io(struct stub *s, const struct sockaddr_un *peer, socklen_t peerlen,
	    uint64_t id, const uint8_t *payload, size_t paylen)
{
    struct dw1000_driver_iopkt in, out;

    memset(&in, 0, sizeof(in));
    memcpy(&in, payload, paylen < sizeof(in) ? paylen : sizeof(in));

    switch (in.type) {
    case DW1000_RSVC_TX: {
	size_t   framelen = paylen -
	    offsetof(struct dw1000_driver_iopkt, tx.frame);
	uint64_t now      = dw1000_emulation_clock();
	uint64_t stamp;
	unsigned delay_ms;
	bool     answer;
	bool     hold;
	bool     release;

	pthread_mutex_lock(&s->lock);
	memcpy(s->frame, in.tx.frame, framelen);
	s->framelen   = framelen;
	s->ranging    = (in.tx.flags & DW1000_RSVC_FLG_RANGING) != 0;
	s->have_frame = true;
	s->tx_count++;
	s->tx_seen_at = now;

	/* The model asserts, for an immediate send, that TX_STAMP less
	 * its own TX_ANTD lands on a 512-tick boundary. So round first,
	 * then add the antenna delay the node supplied, which is the
	 * convention port/emulation/README.md states.
	 */
	stamp = (DW1000_CLOCK_ROUNDUP(now) + in.tx.antenna_delay)
	        & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
	s->tx_done_time = stamp;
	delay_ms        = s->tx_done_delay_ms;
	answer          = s->answer_tx;
	hold            = (s->hold_tx_done || s->hold_for_step) && !s->held;
	release         = s->held && !s->held_by_step;
	pthread_mutex_unlock(&s->lock);

	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

	if (delay_ms)
	    usleep(delay_ms * 1000);

	memset(&out, 0, sizeof(out));
	out.drvid             = in.drvid;
	out.type              = DW1000_RSVC_TX_DONE;
	out.tx_done.timestamp = stamp;
	out.tx_done.seq       = in.tx.seq;

	if (hold) {
	    pthread_mutex_lock(&s->lock);
	    s->held_out     = out;
	    s->held_time    = stamp;
	    s->held_answer  = answer;
	    memcpy(s->held_frame, in.tx.frame, framelen);
	    s->held_framelen = framelen;
	    s->held_ranging  = (in.tx.flags & DW1000_RSVC_FLG_RANGING) != 0;
	    s->held         = true;
	    s->held_by_step = s->hold_for_step;
	    s->held_peer    = *peer;
	    s->held_peerlen = peerlen;
	    s->hold_tx_done = false;
	    s->hold_for_step = false;
	    pthread_mutex_unlock(&s->lock);
	    break;
	}
	if (release) {
	    struct dw1000_driver_iopkt late;

	    pthread_mutex_lock(&s->lock);
	    late    = s->held_out;
	    s->held = false;
	    s->held_sent++;
	    pthread_mutex_unlock(&s->lock);
	    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		      RSVC_HDR_FLG_INTERRUPT, &late,
		      offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
		      sizeof(late.tx_done.seq));
	}

	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		  RSVC_HDR_FLG_INTERRUPT, &out,
		  offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
		  sizeof(out.tx_done.seq));

	if (answer) {
	    memset(&out, 0, sizeof(out));
	    out.type         = DW1000_RSVC_RX;
	    out.rx.flags     = (in.tx.flags & DW1000_RSVC_FLG_RANGING)
			       ? DW1000_RSVC_FLG_RANGING : 0;
	    out.rx.timestamp = dw1000_emulation_clock();
	    memcpy(out.rx.frame, in.tx.frame, framelen);
	    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		      RSVC_HDR_FLG_INTERRUPT, &out,
		      offsetof(struct dw1000_driver_iopkt, rx.frame) +
		      framelen);
	}
	break;
    }

    case DW1000_RSVC_RX_CONFIG: {
	bool     deliver;
	unsigned delay_ms;
	unsigned late_ms;
	size_t   framelen = 0;

	pthread_mutex_lock(&s->lock);
	s->rxcfg_count++;
	if (s->swallow) {
	    pthread_mutex_unlock(&s->lock);
	    return;                     /* no reply, deliberately */
	}
	/* Decided as the request arrives, not once it is answered: a step
	 * may change deliver as soon as its start returns, and whether this
	 * start gets a frame must not depend on which thread runs first. */
	deliver  = s->deliver && s->have_frame;
	delay_ms = deliver ? s->rx_frame_delay_ms : 0;
	late_ms  = s->reply_late_ms;
	pthread_mutex_unlock(&s->lock);

	if (late_ms)
	    usleep(late_ms * 1000);

	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

	if (delay_ms)
	    usleep(delay_ms * 1000);

	memset(&out, 0, sizeof(out));
	pthread_mutex_lock(&s->lock);
	if (deliver) {
	    framelen         = s->framelen;
	    out.drvid        = 0;
	    out.type         = DW1000_RSVC_RX;
	    out.rx.flags     = s->ranging ? DW1000_RSVC_FLG_RANGING : 0;
	    out.rx.timestamp = dw1000_emulation_clock();
	    memcpy(out.rx.frame, s->frame, framelen);
	}
	pthread_mutex_unlock(&s->lock);

	if (deliver)
	    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		      RSVC_HDR_FLG_INTERRUPT, &out,
		      offsetof(struct dw1000_driver_iopkt, rx.frame) +
		      framelen);
	break;
    }

    default:
	fprintf(stderr, "stub: unknown UWB packet type 0x%02x\n", in.type);
	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, -1, 0, NULL, 0);
	break;
    }
}

static void *
stub_medium(void *args)
{
    struct stub *s = args;
    bool running = true;

    while (running) {
	uint8_t buf[sizeof(struct rsvc_inhdr) +
		    RSVC_NICKNAME_MAXLEN + 1 + RSVC_DATA_MAXLEN];
	struct sockaddr_un peer;
	socklen_t peerlen = sizeof(peer);
	struct rsvc_inhdr hdr;
	uint8_t *payload;
	size_t   paylen;
	ssize_t  n;

	n = recvfrom(s->fd, buf, sizeof(buf), 0,
		     (struct sockaddr *)&peer, &peerlen);
	if (n < 0) {
	    if (errno == EINTR)
		continue;
	    fprintf(stderr, "stub: recvfrom: %s\n", strerror(errno));
	    break;
	}
	/* Zero bytes means the socket has been shut down under us, which
	 * is how step_medium_vanishes() releases this thread once it has
	 * taken the socket's path away. Nothing in the protocol sends an
	 * empty datagram, so there is no legitimate reading to confuse it
	 * with, and continuing would spin, since a shut-down socket
	 * returns zero for ever.
	 */
	if (n == 0) {
	    running = false;
	    continue;
	}
	if ((size_t)n < sizeof(hdr)) {
	    fprintf(stderr, "stub: short datagram (%zd bytes)\n", n);
	    continue;
	}

	memcpy(&hdr, buf, sizeof(hdr));
	payload = buf + sizeof(hdr);
	paylen  = (size_t)n - sizeof(hdr);

	if (hdr.flags & RSVC_HDR_FLG_INCLUDE_NICKNAME) {
	    size_t nicklen = strnlen((char *)payload, paylen);
	    if (nicklen < paylen)
		nicklen++;
	    payload += nicklen;
	    paylen  -= nicklen;
	}

	switch (hdr.type) {
	case RSVC_OPEN:
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    break;

	case RSVC_SEED_GET: {
	    uint32_t seed = STUB_SEED;
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0,
		      &seed, sizeof(seed));
	    break;
	}

	case RSVC_UWB_IO:
	    if (paylen < DW1000_DRIVER_PKT_HDRLEN) {
		fprintf(stderr, "stub: short UWB packet (%zu bytes)\n", paylen);
		stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, -1, 0, NULL, 0);
		break;
	    }
	    stub_uwb_io(s, &peer, peerlen, hdr.id, payload, paylen);
	    break;

	case RSVC_CLOSE: {
	    bool last;
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    pthread_mutex_lock(&s->lock);
	    last = s->shutdown;
	    pthread_mutex_unlock(&s->lock);
	    if (last)
		running = false;
	    break;
	}

	default:
	    fprintf(stderr, "stub: unknown service type 0x%04x\n", hdr.type);
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, -1, 0, NULL, 0);
	    break;
	}
    }

    return NULL;
}


/*----------------------------------------------------------------------*/
/* The node                                                             */
/*----------------------------------------------------------------------*/

static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake;
    bool            irq;
    uint64_t        irq_at;     /* the model's clock when the line rose */

    bool     tx_done;
    bool     rx_ok;
    bool     rx_error;
    uint32_t rx_error_status;
    bool     rx_timeout;
    uint32_t rx_timeout_status;
    int      rx_start_rc;               /* from a callback, when rearm */
    bool     tx_dropped;
} evt = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
};

/* The line's condition variable times out on the monotonic clock, as
 * wait_line() computes its deadline on it: a step's wait does not
 * stretch or shrink with a wall-clock adjustment. Called once, before
 * any thread signals it. */
static void
evt_init(void)
{
    pthread_condattr_t attr;

    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&evt.wake, &attr);
    pthread_condattr_destroy(&attr);
}

static void cb_tx_done(dw1000_t *dw, uint32_t status)
{ (void)dw; (void)status; evt.tx_done = true; }

/* Set by a step: the rx_ok and rx_error callbacks re-arm the receiver,
 * the way a single buffered host's do, and record what the call said. */
static bool rearm;

static void cb_rx_ok(dw1000_t *dw, uint32_t status, size_t length, bool rng)
{
    (void)status; (void)length; (void)rng;
    evt.rx_ok = true;
    if (rearm)
	evt.rx_start_rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

static void cb_rx_error(dw1000_t *dw, uint32_t status)
{
    evt.rx_error = true;
    evt.rx_error_status = status;
    if (rearm)
	evt.rx_start_rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

static void cb_rx_timeout(dw1000_t *dw, uint32_t status)
{ (void)dw; evt.rx_timeout = true; evt.rx_timeout_status = status; }

static void cb_tx_dropped(dw1000_t *dw)
{ (void)dw; evt.tx_dropped = true; }

/* Called by the model on its IRQ thread, once per edge. Signals, and
 * nothing else: the steps run the driver from their own thread.
 */
static void
line_cb(int line, void *args)
{
    (void)args;
    if (line != DW1000_IOLINE_IRQ)
	return;

    pthread_mutex_lock(&evt.lock);
    evt.irq    = true;
    evt.irq_at = dw1000_emulation_clock();
    pthread_cond_signal(&evt.wake);
    pthread_mutex_unlock(&evt.lock);
}

static struct dw1000_emulation *emup;      /* the model, for its knobs */

/* The line callback runs on the model's IRQ thread, after the call that
 * raised the edge has returned: the edges already raised are delivered
 * before the flag is cleared, or one the step's previous action raised
 * would land after the clear and pass for one of the next action's.
 */
#define DRAIN_TIMEOUT_MS 2000

static void
evt_reset(void)
{
    if ((emup != NULL) && !dw1000_emulation_irq_drain(emup, DRAIN_TIMEOUT_MS))
	fprintf(stderr, "timing: the line callback did not drain in %d ms\n",
		DRAIN_TIMEOUT_MS);

    pthread_mutex_lock(&evt.lock);
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    evt.tx_done    = false;
    evt.rx_ok      = false;
    evt.rx_error   = false;
    evt.rx_error_status = 0;
    evt.rx_timeout = false;
    evt.rx_timeout_status = 0;
    evt.rx_start_rc = 0;
    evt.tx_dropped = false;
}

/* Whether the line has risen since it was last waited for, and in *at,
 * when given, the model's clock as it last rose: line_cb() writes both
 * under evt.lock from another thread, so they are read under it. */
static bool
line_state(uint64_t *at)
{
    bool raised;

    pthread_mutex_lock(&evt.lock);
    raised = evt.irq;
    if (at != NULL)
	*at = evt.irq_at;
    pthread_mutex_unlock(&evt.lock);

    return raised;
}

/* Wait for the interrupt line, and leave whatever raised it unprocessed. */
static bool
wait_line(unsigned timeout_ms)
{
    struct timespec deadline;
    bool got;

    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_sec  += timeout_ms / 1000;
    deadline.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (deadline.tv_nsec >= 1000000000L) {
	deadline.tv_sec  += 1;
	deadline.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&evt.lock);
    while (!evt.irq) {
	if (pthread_cond_timedwait(&evt.wake, &evt.lock, &deadline) != 0)
	    break;
    }
    got = evt.irq;
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    return got;
}

static bool
wait_irq(dw1000_t *dw, unsigned timeout_ms)
{
    bool got = wait_line(timeout_ms);

    if (got)
	dw1000_process_events(dw);

    return got;
}

/* The monotonic clock, in milliseconds. */
static uint64_t
monotonic_ms(void)
{
    struct timespec now;

    clock_gettime(CLOCK_MONOTONIC, &now);
    return (uint64_t)now.tv_sec * 1000 + (uint64_t)now.tv_nsec / 1000000;
}

/* Process every interrupt for up to timeout_ms, and stop early only once
 * *flag is set: an edge of something else, a frame of the receiver's
 * re-enable or a completion, is processed and the wait goes on. Whether
 * *flag was set. */
static bool
wait_for(dw1000_t *dw, const bool *flag, unsigned timeout_ms)
{
    const uint64_t end = monotonic_ms() + timeout_ms;
    uint64_t       now;

    while (!*flag && ((now = monotonic_ms()) < end))
	wait_irq(dw, (unsigned)(end - now));

    return *flag;
}


/*----------------------------------------------------------------------*/
/* Steps on the frozen clock                                            */
/*----------------------------------------------------------------------*/

/* A step converted to the test clock freezes it, drives the driver,
 * waits for the stub, and then moves the clock to each armed deadline in
 * turn, settling after each, so that what it asserts is an exact tick
 * count and no wait of its own can be outrun by the model. It thaws
 * before it returns, every way out.
 */
#define SETTLE_TIMEOUT_MS 2000

/* Moves the frozen clock on by @p ticks and waits for the model to be
 * done with whatever that made due. */
static const char *
advance(uint64_t ticks)
{
    dw1000_emulation_clock_advance(ticks);
    if (!dw1000_emulation_settle(emup, SETTLE_TIMEOUT_MS))
	return REASON("the model did not settle within %d ms of an advance"
		      " of %" PRIu64 " ticks", SETTLE_TIMEOUT_MS, ticks);
    return NULL;
}

/* Runs @p fn with the clock frozen. */
static const char *
frozen(const char *(*fn)(dw1000_t *, struct stub *),
       dw1000_t *dw, struct stub *s)
{
    const char *why;

    dw1000_emulation_clock_freeze();
    why = fn(dw, s);
    dw1000_emulation_clock_thaw();
    return why;
}

/* Waits for the stub to hold a completion for the step (hold_for_step):
 * it holds it on its own thread, after it has answered the send. */
static bool
stub_wait_held(struct stub *s, unsigned timeout_ms)
{
    const uint64_t end = monotonic_ms() + timeout_ms;
    bool           held;

    for (;;) {
	pthread_mutex_lock(&s->lock);
	held = s->held && s->held_by_step;
	pthread_mutex_unlock(&s->lock);
	if (held || (monotonic_ms() >= end))
	    return held;
	usleep(1000);
    }
}

/* Sends the completion held for the step, if one is, and then, if its
 * send had answer_tx set, that send's frame as its response. Whether a
 * completion was held. */
static bool
stub_release_tx_done(struct stub *s)
{
    struct dw1000_driver_iopkt late, rx;
    struct sockaddr_un         peer;
    socklen_t                  peerlen;
    bool                       answer;
    size_t                     framelen;

    pthread_mutex_lock(&s->lock);
    if (!s->held || !s->held_by_step) {
	s->hold_for_step = false;
	pthread_mutex_unlock(&s->lock);
	return false;
    }
    late            = s->held_out;
    peer            = s->held_peer;
    peerlen         = s->held_peerlen;
    answer          = s->held_answer;
    framelen        = s->held_framelen;
    memset(&rx, 0, sizeof(rx));
    rx.type         = DW1000_RSVC_RX;
    rx.rx.flags     = s->held_ranging ? DW1000_RSVC_FLG_RANGING : 0;
    memcpy(rx.rx.frame, s->held_frame, framelen);
    s->held_answer  = false;
    s->held         = false;
    s->held_by_step = false;
    s->held_sent++;
    pthread_mutex_unlock(&s->lock);

    stub_send(s->fd, &peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &late,
	      offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
	      sizeof(late.tx_done.seq));
    if (answer) {
	rx.rx.timestamp = dw1000_emulation_clock();
	stub_send(s->fd, &peer, peerlen, RSVC_UWB_IO, 0, 0,
		  RSVC_HDR_FLG_INTERRUPT, &rx,
		  offsetof(struct dw1000_driver_iopkt, rx.frame) + framelen);
    }
    return true;
}

/* Waits for the model to be done with whatever is due, the clock not
 * moving: a start it drops or a send it refuses has then left nothing
 * on its way to the medium. An immediate send reaches the medium before
 * its start returns. */
static const char *
settle(void)
{
    return advance(0);
}

/* dw1000_now(), through the link's --wrap (tests/tests-emulation.sh):
 * the port's clock, or a reading a step froze. Only the main thread
 * calls the driver, so only it reads the frozen value. */
dw1000_time_t __real_dw1000_now(void);
dw1000_time_t __wrap_dw1000_now(void);

static dw1000_time_t now_frozen;        /* 0: the clock runs */
static dw1000_time_t now_stride;        /* added at each reading */
static dw1000_time_t now_offset;        /* the strides added so far */

dw1000_time_t
__wrap_dw1000_now(void)
{
    if (now_frozen != 0)
	return now_frozen;
    now_offset += now_stride;
    return __real_dw1000_now() + now_offset;
}

/* The driver's dropped-send check dates its sightings on the host clock
 * with DW1000_HOST_CLOCK and on the chip's without. A step that judges
 * it runs with both frozen (frozen_sighted()) and moves both by the same
 * span (sightings_advance()), so the span between two sightings is
 * exact whichever clock the build dates them on. */
static const char *
sightings_advance(unsigned usec)
{
#if DW1000_HOST_CLOCK
    now_frozen += usec;
#endif
    return advance(DW1000_USEC_TO_CLOCK(usec));
}

/* Runs @p fn with the test clock frozen, and the host clock too. */
static const char *
frozen_sighted(const char *(*fn)(dw1000_t *, struct stub *),
	       dw1000_t *dw, struct stub *s)
{
    const char *why;

    now_frozen = __real_dw1000_now();
    why        = frozen(fn, dw, s);
    now_frozen = 0;
    return why;
}


/*----------------------------------------------------------------------*/
/* Steps                                                                */
/*----------------------------------------------------------------------*/

/* The receive mode this build runs the suite in: tests/tests-emulation.sh
 * builds it twice, single and double buffered, since the driver's paths
 * differ by mode and every step has to hold in both. */
#ifndef TIMING_DBLBUFF
#define TIMING_DBLBUFF  0
#endif

#define PAYLOAD_LEN     20
#define FRAME_LEN       (PAYLOAD_LEN + DW1000_CRC_LENGTH)
#define IRQ_TIMEOUT_MS  2000

/* The radio this test configures, the main model and the throwaway ones
 * alike: channel 5, 64 MHz PRF, 6.8 Mbps, PAC 8, a 128-symbol preamble.
 * One preamble symbol is then 508 * 128 ticks and Ton is 136 of them:
 * 8 843 264 ticks, about 138.4 us. Every lead below is chosen against
 * that, and the steps are sized against these numbers. Not const:
 * dw1000_configure() takes it as it is and copies it.
 */
static struct dw1000_radio radio = {
    .channel  = 5,
    .prf      = DW1000_PRF_64MHZ,
    .rx_pac   = DW1000_PAC8,
    .tx_plen  = DW1000_PLEN_128,
    .tx_pcode = 10,
    .rx_pcode = 10,
    .bitrate  = DW1000_BITRATE_6800KBPS,
    .tx_power = DW1000_TX_POWER_AUTO,
    .proprietary.sfd = 0,
};

#define USEC(x)         ((uint64_t)DW1000_USEC_TO_CLOCK(x))
#define MSEC(x)         USEC((x) * 1000)

static rsvc_t *g_rsvc;          /* the connection step_unanswered_call tunes */

/* The rx_keep_on/manual policy is flipped per step through this: main()
 * points it at its config before dw1000_initialise(), and a keep-on step
 * sets rx_keep_on at its start and clears it before every return.
 */
static dw1000_config_t *cfgp;

static const uint8_t payload[PAYLOAD_LEN] = {
    0x41, 0x88, 0x00, 0xcf, 0xbc, 0x01, 0x00, 0x02, 0x00, 0x2a,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99,
};

/* TX_TIME.TX_RAWST, which has no public accessor: the driver exposes the
 * RMARKER (TX_STAMP) and nothing else, and it is exactly the difference
 * between the two that a delayed send is being checked on here.
 */
static uint64_t
tx_get_rawst(dw1000_t *dw)
{
    uint64_t raw = 0;
    _dw1000_reg_read(dw, DW1000_REG_TX_TIME, DW1000_OFF_TX_TIME_TX_RAWST,
		     (uint8_t *)&raw, 5);
    return dw1000_le64_to_cpu(raw);
}

/* Signed distance on the 40-bit clock, as the model computes it. */
static int64_t
delta(uint64_t a, uint64_t b)
{
    uint64_t d = (b - a) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    return (d & (1ull << (DW1000_TIME_CLOCK_BITS - 1)))
	 ? (int64_t)d - (int64_t)(1ull << DW1000_TIME_CLOCK_BITS)
	 : (int64_t)d;
}

/* SYS_TIME reads the clock the medium stamps with, and moves with it.
 * On the frozen clock it reads that clock to the tick, and 20 ms of it
 * later reads exactly 20 ms more.
 */
static const char *
sys_time_frozen(dw1000_t *dw, struct stub *s)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    uint64_t       clock, reg, later;
    const char    *why;

    (void)s;

    clock = dw1000_emulation_clock();
    reg   = dw1000_get_system_time(dw);

    if (reg == 0)
	return "SYS_TIME reads zero";
    if (reg != clock)
	return REASON("SYS_TIME reads 0x%010" PRIx64 ", the clock 0x%010"
		      PRIx64, reg, clock);

    if ((why = advance(MSEC(20))) != NULL)
	return why;
    later = dw1000_get_system_time(dw);
    if (later != ((reg + MSEC(20)) & mask))
	return REASON("SYS_TIME advanced %" PRId64 " ticks over 20 ms of"
		      " clock, want %" PRIu64, delta(reg, later), MSEC(20));

    return NULL;
}

static const char *
step_sys_time(dw1000_t *dw, struct stub *s)
{
    return frozen(sys_time_frozen, dw, s);
}

/* A delayed send, on the frozen clock. The frame must leave at the
 * programmed time to the tick, and TX_RAWST must be that time exactly:
 * UM 3.3 makes the RMARKER the programmed value by construction, so
 * there is nothing to round. One tick short of it nothing has gone out
 * and the line is low; at it, the medium has seen the request, stamped
 * with that very tick.
 */
static const char *
tx_delayed_frozen(dw1000_t *dw, struct stub *s)
{
    uint64_t    now, dx, want_raw, raw, stamp, seen;
    int64_t     ahead;
    unsigned    before, count;
    uint16_t    antd = 16436;
    const char *why;

    evt_reset();
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    /* 5 ms ahead: neither HPDWARN (the start time behind us) nor TXPUTE
     * (within a few microseconds) applies, and the clock does not move
     * until the step moves it.
     */
    now = dw1000_get_system_time(dw);
    dx  = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    want_raw = dx & ~0x1FFull;
    ahead    = delta(now, want_raw);

    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);

    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) != 0)
	return "dw1000_tx_start refused a send programmed 5 ms ahead";

    if ((why = advance((uint64_t)ahead - 1)) != NULL)
	return why;
    pthread_mutex_lock(&s->lock);
    count = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (count != before)
	return "the frame went out a tick before its programmed time";
    if (line_state(NULL))
	return "the line rose a tick before the programmed time";

    if ((why = advance(1)) != NULL)
	return why;
    pthread_mutex_lock(&s->lock);
    count = s->tx_count;
    seen  = s->tx_seen_at;
    pthread_mutex_unlock(&s->lock);
    if (count != before + 1)
	return REASON("the medium saw %u sends at the programmed time,"
		      " want 1", count - before);
    if (seen != want_raw)
	return REASON("the medium saw the frame at 0x%010" PRIx64 ", want"
		      " the programmed 0x%010" PRIx64, seen, want_raw);

    /* The completion is a datagram the medium sent after its reply. */
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS))
	return "the tx_done callback was not called";

    raw   = tx_get_rawst(dw);
    stamp = dw1000_tx_get_rmarker_time(dw);

    if (raw != want_raw)
	return REASON("TX_RAWST is 0x%010" PRIx64 ", programmed 0x%010"
		      PRIx64, raw, want_raw);
    if (stamp != ((want_raw + antd) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1)))
	return REASON("TX_STAMP is 0x%010" PRIx64 ", want raw + antenna"
		      " delay 0x%010" PRIx64, stamp, want_raw + antd);

    return NULL;
}

static const char *
step_tx_delayed(dw1000_t *dw, struct stub *s)
{
    return frozen(tx_delayed_frozen, dw, s);
}

/* TX_ANTD rewritten between a send and its completion: the send keeps
 * the antenna delay it was built with, the one the medium was told, so
 * TX_STAMP and TX_RAWST are those of the old value. Delayed, TX_STAMP is
 * DX_TIME plus the old delay; immediate, TX_RAWST is the medium's stamp
 * less it. The new value is 512 ticks on, so that a model taking it would
 * still find the raw stamp on its 512-tick boundary and report wrong
 * stamps rather than stop.
 */
static const char *
tx_antd_kept_frozen(dw1000_t *dw, struct stub *s)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    uint16_t       antd = _dw1000_reg_read16(dw, DW1000_REG_TX_ANTD,
					     DW1000_OFF_NONE);
    uint64_t       now, dx, want_raw, raw, stamp, medium;
    int64_t        ahead;
    const char    *why = NULL;

    evt_reset();
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    // Delayed: the stamps are worked out from DX_TIME at the completion
    now      = dw1000_get_system_time(dw);
    dx       = (now + MSEC(5)) & mask;
    want_raw = dx & ~0x1FFull;
    ahead    = delta(now, want_raw);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) != 0) {
	why = "dw1000_tx_start refused a send programmed 5 ms ahead";
	goto done;
    }
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE,
			(uint16_t)(antd + 512));
    if ((why = advance((uint64_t)ahead)) != NULL)
	goto done;
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS)) {
	why = "no completion for the delayed send";
	goto done;
    }
    stamp = dw1000_tx_get_rmarker_time(dw);
    if (stamp != ((want_raw + antd) & mask)) {
	why = REASON("delayed: TX_STAMP is 0x%010" PRIx64 ", want DX_TIME"
		     " plus the antenna delay the send carried, 0x%010"
		     PRIx64, stamp, (want_raw + antd) & mask);
	goto done;
    }

    // Immediate: the medium's stamp, held until TX_ANTD has changed
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE, antd);
    evt_reset();
    pthread_mutex_lock(&s->lock);
    s->hold_for_step = true;
    pthread_mutex_unlock(&s->lock);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    if (dw1000_tx_start(dw, DW1000_TX_IMMEDIATE) != 0) {
	why = "dw1000_tx_start refused an immediate send";
	goto done;
    }
    if (!stub_wait_held(s, IRQ_TIMEOUT_MS)) {
	why = "the stub holds no completion for the immediate send";
	goto done;
    }
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE,
			(uint16_t)(antd + 512));
    pthread_mutex_lock(&s->lock);
    medium = s->held_time;
    pthread_mutex_unlock(&s->lock);
    stub_release_tx_done(s);
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS)) {
	why = "no completion for the immediate send";
	goto done;
    }
    raw   = tx_get_rawst(dw);
    stamp = dw1000_tx_get_rmarker_time(dw);
    if (raw != ((medium - antd) & mask))
	why = REASON("immediate: TX_RAWST is 0x%010" PRIx64 ", want the"
		     " medium's stamp less the antenna delay the send"
		     " carried, 0x%010" PRIx64, raw, (medium - antd) & mask);
    else if (stamp != medium)
	why = REASON("immediate: TX_STAMP is 0x%010" PRIx64 ", want the"
		     " medium's 0x%010" PRIx64, stamp, medium);

done:
    stub_release_tx_done(s);
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE, antd);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_antd_kept(dw1000_t *dw, struct stub *s)
{
    return frozen(tx_antd_kept_frozen, dw, s);
}

/* A delayed send programmed for a time already gone by. UM 3.3 raises
 * HPDWARN and leaves the decision to the host; the driver's decision is
 * to cancel and report -1.
 *
 * On the frozen clock the programmed time is 5 ms behind the clock to
 * the tick, and 50 ms of clock after the refusal nothing has gone out.
 */
static const char *
tx_delayed_late_frozen(dw1000_t *dw, struct stub *s)
{
    unsigned    before, after;
    uint64_t    dx;
    const char *why;

    evt_reset();
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    dx = (dw1000_get_system_time(dw) - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);

    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);

    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) == 0)
	return "dw1000_tx_start accepted a send programmed in the past";

    /* The driver answered TRXOFF, so the held frame must have been
     * dropped rather than going out a lap later.
     */
    if ((why = advance(MSEC(50))) != NULL)
	return why;
    pthread_mutex_lock(&s->lock);
    after = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (after != before)
	return "the cancelled frame was transmitted anyway";

    /* UM 7.2.17: HPDWARN "is READ ONLY. It will clear when the delayed
     * TX/RX is cancelled". The driver's answer to the warning was a
     * TRXOFF, which is that cancellation, so the bit must now be gone,
     * without the host writing anything, because writing it does
     * nothing. A model that latched it would leave it set here.
     */
    if ((_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	 DW1000_FLG_SYS_STATUS_HPDWARN) != 0)
	return "HPDWARN survived the TRXOFF that cancelled the send";

    /* And the bit being read only is not a detail: try writing 1 to it,
     * the way a host would clear an ordinary status bit, and check that
     * nothing happens, here by confirming the next delayed send still
     * works. This is the consequence that matters. A model that latched
     * HPDWARN would refuse every delayed operation from here on, which
     * is a node that has silently lost delayed send for the rest of the
     * run after one late response.
     */
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_FLG_SYS_STATUS_HPDWARN);

    return NULL;
}

static const char *
step_tx_delayed_late(dw1000_t *dw, struct stub *s)
{
    return frozen(tx_delayed_late_frozen, dw, s);
}

/* The step above left a node that has seen one late send. A good delayed
 * send must still work: this is what fails when HPDWARN is latched.
 */
static const char *
step_tx_delayed_after_late(dw1000_t *dw, struct stub *s)
{
    return step_tx_delayed(dw, s);
}

/* A send issued while the previous one is still in flight is refused.
 *
 * The send functions have always documented "the DW1000 is in IDLE
 * state" as a precondition and never checked it. Errata 1.4 3.3 (TX-2)
 * is what that costs: "the new data written is written erroneously at
 * offset 0, thus corrupting the data currently being transmitted". So a
 * caller sending faster than the air allows was accepted every time and
 * lost nearly every frame. Measured on the bench at 6.8 Mbps, a 27 byte
 * frame every 0.15 ms against 0.17 ms of airtime: 1 frame of 20000
 * arrived, every call having returned success.
 *
 * The refusal is on dw->tx_pending, the driver's own record, so it costs
 * no SPI. What this step pins down is the release as much as the
 * refusal: a flag that were never cleared would pass the middle check
 * here and fail the last one.
 *
 * Runs after the receive steps on purpose. With the guard removed the
 * sends here go out on top of one another and leave the transmitter
 * busy, which fails whatever follows; put earlier, a regression reports
 * as four receive failures with the real one buried first.
 */
static const char *
step_tx_while_busy(dw1000_t *dw, struct stub *s)
{
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 100;         /* the stub completes at once: hold it, so the second send finds the first on the air */
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the first send was refused with an idle transmitter";

    /* Straight away, before anything has processed the completion. */
    int busy = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			      DW1000_TX_IMMEDIATE);
    if (busy != DW1000_TX_ERR_BUSY)
	return REASON("a second send while the first was in flight"
		      " answered %d, not DW1000_TX_ERR_BUSY (%d): its"
		      " buffer write would have corrupted the frame on air",
		      busy, DW1000_TX_ERR_BUSY);

    /* The completion releases the transmitter. */
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "no completion for the first send";

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the transmitter was still held after its completion was"
	       " reported: the flag is set somewhere and cleared nowhere";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "no completion for the send after the release";

    /* And dw1000_txrx_idle() releases it too, for a caller that abandons
     * a transmission rather than waiting for it.
     */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the third send was refused";
    dw1000_txrx_idle(dw);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "dw1000_txrx_idle() did not release the transmitter";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "no completion for the send after the idle";

    pthread_mutex_lock(&s->lock);
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    return NULL;
}

/* A receive error latched before a send does not abort the send.
 *
 * dw1000_txrx_idle() keeps the pending events, by design, so the event
 * pass that follows a send can find an error the receiver raised just
 * before it, while the frame is on the air. Answering that error with
 * TRXOFF, as the error path does with the transmitter idle, cuts the
 * frame: the chip raises no TXFRS for a transmission it never finished,
 * and the host waits for a completion that cannot come. ruby-dw1000 met
 * it on a two-node bench as one send in a thousand timing out while the
 * peer was transmitting too.
 *
 * The bad frame comes from the stub: a frame sent without the automatic
 * CRC carries payload where its FCS should be, and the model rejects it
 * on receive with RXFCE. The stub holds the completion of the send under
 * test back for a while, so that the event pass runs with the frame
 * still on the air, which is the ordering the race produces.
 */
static const char *
step_tx_over_stale_rx_error(dw1000_t *dw, struct stub *s)
{
    uint32_t status;

    /* Leave the bad frame in the stub. */
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0)
	return "the uncrc'd frame was refused";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the uncrc'd frame did not complete";

    /* Get it back, and leave the error it raises unprocessed. */
    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_line(IRQ_TIMEOUT_MS))
	return "no interrupt for the bad frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the status (0x%08" PRIx32 ") after"
		      " the bad frame", status);

    /* Send over it, the way a host does: IDLE, keeping the events. */
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 100;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the send over the stale error was refused";

    /* The event pass a host runs next, with the frame on the air. The
     * re-arm its rx_error does is refused, nothing written: the model
     * would otherwise abort on a receiver enabled during a send. */
    rearm = true;
    dw1000_process_events(dw);
    rearm = false;
    if (!evt.rx_error)
	return "the stale receive error was not reported";
    if (evt.rx_start_rc != 0)
	return REASON("dw1000_rx_start() from rx_error over the send answered"
		      " %d, not 0: a start over a send is recorded, not"
		      " refused", evt.rx_start_rc);
    if (evt.tx_done)
	return "the completion was reported before the frame was out";

    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "no completion for the send over the stale error: the"
	       " error path cut the frame on the air";

    pthread_mutex_lock(&s->lock);
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    return NULL;
}

/* A receive start from a callback whose pass already carries the
 * completion is honoured. The send is over, TXFRS on the chip says so,
 * and a host that leaves the re-arm to rx_ok on seeing RXFCG beside its
 * completion (the SPANK firmwares do) would otherwise be left deaf, the
 * refusal above being keyed on tx_pending, which the TXFRS branch clears
 * only after the good-frame one has run.
 *
 * On the frozen clock nothing here is timed: the frames and the
 * completion are datagrams, waited for by their effect on the chip, and
 * no receive timeout can come due between them.
 */
static const char *
rx_start_beside_completion_frozen(dw1000_t *dw, struct stub *s)
{
    uint32_t status;
    int      i;

    /* A good frame, latched and left unprocessed: the stub holds the
     * good frame the previous step sent last. */
    pthread_mutex_lock(&s->lock);
    s->deliver          = true;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_line(IRQ_TIMEOUT_MS))
	return "no interrupt for the good frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("RXFCG not in the status (0x%08" PRIx32 ") after"
		      " the good frame", status);

    /* Send over it, and let the send complete before the pass. */
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the send over the pending frame was refused";
    for (i = 0; i < 200 && !dw1000_tx_is_status_done(dw); i++)
	usleep(10000);
    if (!dw1000_tx_is_status_done(dw))
	return "the send over the pending frame did not complete";

    /* One pass carrying both. rx_ok re-arms, as a single buffered
     * host's does, and the stub answers that start with a frame, which
     * is what says the receiver really is on. */
    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    rearm = true;
    dw1000_process_events(dw);
    rearm = false;
    if (!evt.rx_ok)
	return "the pending frame was not reported";
    if (!evt.tx_done)
	return "the completion was not reported in the same pass";
    if (evt.rx_start_rc != 0)
	return REASON("dw1000_rx_start() from rx_ok beside the completion"
		      " answered %d: refused, and a host trusting it is deaf",
		      evt.rx_start_rc);

    /* No edge to wait for: the line may not have dropped between the
     * completion and the new frame. Poll the flag instead. */
    evt.rx_ok = false;
    for (i = 0; i < 200; i++) {
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				    DW1000_OFF_NONE);
	if (status & DW1000_FLG_SYS_STATUS_RXFCG)
	    break;
	usleep(10000);
    }
    /* Delivery off before the last pass, the receiver off after it: a
     * frame arriving later would be left latched for the next step. */
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_process_events(dw);
    if (!evt.rx_ok)
	return "the receiver started from rx_ok beside the completion"
	       " received nothing";

    dw1000_txrx_off(dw);
    return NULL;
}

static const char *
step_rx_start_beside_completion(dw1000_t *dw, struct stub *s)
{
    return frozen(rx_start_beside_completion_frozen, dw, s);
}

/* The receiver reset owed from an error handled over a send is applied
 * before WAIT4RESP's automatic receive, which does not go through
 * dw1000_rx_start(); and the send's WAIT4RESP survives the pass.
 */
static const char *
step_owed_reset_before_auto_rx(dw1000_t *dw, struct stub *s)
{
    uint32_t status;
    int      i;

    /* A bad frame in the stub, then latched and left unprocessed. */
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0)
	return "the uncrc'd frame was refused";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the uncrc'd frame did not complete";

    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_line(IRQ_TIMEOUT_MS))
	return "no interrupt for the bad frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the status (0x%08" PRIx32 ")", status);

    /* A send expecting a response, the pass over it, the completion. */
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 100;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "the send expecting a response was refused";
    dw1000_process_events(dw);
    if (!evt.rx_error)
	return "the stale receive error was not reported";
    if (!dw->rx_reset_due)
	return "the receiver reset was not put off over the send";
    if (!dw1000_tx_is_expecting_response(dw))
	return "the pass over the send forgot its WAIT4RESP";

    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "no completion for the send expecting a response";
    if (dw->rx_reset_due)
	return "the owed receiver reset was not applied at the completion:"
	       " WAIT4RESP brought the receiver up unreset";
    if (!dw1000_tx_is_expecting_response(dw))
	return "the completion's re-enable dropped WAIT4RESP";

    (void)i;
    dw1000_txrx_off(dw);
    return NULL;
}

/* A good frame processed over a send expecting a response does not
 * take the send's WAIT4RESP with it: that frame predates the send.
 */
static const char *
step_wait4resp_survives_stale_frame(dw1000_t *dw, struct stub *s)
{
    uint32_t status;

    /* A good frame, latched and left unprocessed: the stub holds the
     * good frame the previous step sent last. */
    pthread_mutex_lock(&s->lock);
    s->deliver          = true;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_line(IRQ_TIMEOUT_MS))
	return "no interrupt for the good frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("RXFCG not in the status (0x%08" PRIx32 ")", status);

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 100;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "the send expecting a response was refused";
    dw1000_process_events(dw);
    if (!evt.rx_ok)
	return "the stale frame was not reported";
    if (!dw1000_tx_is_expecting_response(dw))
	return "the stale frame took the send's WAIT4RESP with it";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "no completion for the send expecting a response";

    pthread_mutex_lock(&s->lock);
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(dw);
    return NULL;
}

/* PMSC_STATE, SYS_STATE bits 16..20 (UM 7.2.35): 1 IDLE, 2 TX_WAIT,
 * 3 RX_WAIT, 4 TX, 5 RX.
 */
static unsigned
sys_state_pmsc(dw1000_t *dw)
{
    uint32_t v = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATE, DW1000_OFF_NONE);
    return (v >> 16) & 0x1F;
}

/* A delayed send clears the transmit flags at the transmitter's start,
 * not at the TXSTRT write nor at DX_TIME. UM 7.2.17 has TXFRB, TXPRS,
 * TXPHS and TXFRS "automatically cleared at the next transmitter
 * enable"; measured (DW1000.md, a delayed send clears its transmit
 * flags at the transmitter's start), TXPRS, TXPHS and TXFRS read clear
 * together from one preamble and SFD (Ton) ahead of the RMARKER, the
 * PMSC in TX, and TXFRB reads set from that edge on. The frame itself
 * reaches the medium at the RMARKER, the DX_TIME instant.
 *
 * The start is written to SYS_CTRL by hand: dw1000_tx_start() clears
 * the four itself before a delayed start, so through it the model's
 * own timing would never show. A send left unprocessed provides the
 * four set; TXFRB is then cleared by hand, so that the start moves
 * all four, TXFRB one way and the completion's three the other.
 *
 * On the frozen clock: read at the command, halfway to the start, and
 * one tick short of it, TXFRB clear and the three standing in TX_WAIT;
 * at the start, TXFRB set and the three clear in TX; at the RMARKER,
 * one send. The stub holds the delayed frame's completion until the
 * step releases it, so once sent the frame is on the air and nothing
 * else has moved.
 */
#define TX_FLAGS_LEAD_MS	20	/* the wait the flags are read in */
#define TX_FLAGS_HOLD_MS	100	/* the stub's hold of the completion */
#define TX_TON			(136ull * 508 * 128) /* radio's Ton, ticks */

/* The flags and the state, one read each, against what @p when wants. */
static const char *
flags_are(dw1000_t *dw, uint32_t want, unsigned want_pmsc, const char *when)
{
    const uint32_t tx_flags = DW1000_FLG_SYS_STATUS_TXFRB |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    uint32_t st   = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				       DW1000_OFF_NONE);
    unsigned pmsc = sys_state_pmsc(dw);

    if (pmsc != want_pmsc)
	return REASON("PMSC reads %u %s, not %u", pmsc, when, want_pmsc);
    if ((st & tx_flags) != want)
	return REASON("SYS_STATUS 0x%08" PRIx32 " %s: want the transmit"
		      " flags 0x%08" PRIx32, st, when, want);
    return NULL;
}

static const char *
flags_at_instant_frozen(dw1000_t *dw, struct stub *s)
{
    const uint32_t txfrb    = DW1000_FLG_SYS_STATUS_TXFRB;
    const uint32_t done     = DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const uint32_t tx_flags = txfrb | done;
    const char    *why      = NULL;
    uint32_t       st;
    unsigned       before, count;
    uint64_t       now, dx, wait;
    int64_t        ahead;

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the first send was refused";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the first send's completion";
	goto done;
    }
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((st & tx_flags) != tx_flags) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the first send: want"
		     " the four transmit flags set", st);
	goto done;
    }
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE, txfrb);

    pthread_mutex_lock(&s->lock);
    s->hold_for_step = true;
    before           = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(TX_FLAGS_LEAD_MS))
	  & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_TXDLYS);

    wait = (uint64_t)ahead - TX_TON;

    if ((why = flags_are(dw, done, 2, "at the command")) != NULL)
	goto done;
    if ((why = advance(wait / 2)) != NULL)
	goto done;
    if ((why = flags_are(dw, done, 2, "halfway to the start")) != NULL)
	goto done;
    if ((why = advance(wait - wait / 2 - 1)) != NULL)
	goto done;
    if ((why = flags_are(dw, done, 2, "a tick before the start")) != NULL)
	goto done;
    if ((why = advance(1)) != NULL)
	goto done;
    if ((why = flags_are(dw, txfrb, 4, "at the start")) != NULL)
	goto done;

    if ((why = advance(TX_TON)) != NULL)
	goto done;
    pthread_mutex_lock(&s->lock);
    count = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (count != before + 1) {
	why = REASON("the medium saw %u sends at the RMARKER, want 1",
		     count - before);
	goto done;
    }

    /* The completion, released, is a rising edge of its own. */
    if (!stub_wait_held(s, IRQ_TIMEOUT_MS)) {
	why = "the stub holds no completion for the delayed send";
	goto done;
    }
    stub_release_tx_done(s);
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS))
	why = "no completion for the delayed send";

done:
    /* A completion still held is let go: landing before the TRXOFF it
     * completes the send, after it the model drops it. */
    stub_release_tx_done(s);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_delayed_flags_at_instant(dw1000_t *dw, struct stub *s)
{
    return frozen(flags_at_instant_frozen, dw, s);
}

/* The medium's count of sends, compared with @p want at @p when. */
static const char *
sends_are(struct stub *s, unsigned before, unsigned want, const char *when)
{
    unsigned count;

    pthread_mutex_lock(&s->lock);
    count = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (count - before != want)
	return REASON("the medium saw %u sends %s, want %u",
		      count - before, when, want);
    return NULL;
}

/* A delayed send in two phases (DW1000.md, a delayed send clears its
 * transmit flags at the transmitter's start): at the transmitter's
 * start, Ton ahead of the RMARKER, the state goes to TX and TXPRS, TXPHS
 * and TXFRS clear, with nothing yet on the medium; the frame reaches the
 * medium at the RMARKER, once. A send left unprocessed provides the
 * four flags standing; the start is written by hand, as above.
 */
static const char *
two_phases_frozen(dw1000_t *dw, struct stub *s)
{
    const uint32_t txfrb    = DW1000_FLG_SYS_STATUS_TXFRB;
    const uint32_t tx_flags = txfrb |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why      = NULL;
    unsigned       before;
    uint64_t       now, dx, wait;

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the first send was refused";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the first send's completion";
	goto done;
    }

    pthread_mutex_lock(&s->lock);
    s->hold_for_step = true;
    before           = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    now  = dw1000_get_system_time(dw);
    dx   = (now + MSEC(TX_FLAGS_LEAD_MS))
	 & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    wait = (uint64_t)delta(now, dx & ~0x1FFull) - TX_TON;
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_TXDLYS);

    if ((why = advance(wait - 1)) != NULL)
	goto done;
    if ((why = flags_are(dw, tx_flags, 2, "a tick before the start")) != NULL)
	goto done;
    if ((why = advance(1)) != NULL)
	goto done;
    if ((why = flags_are(dw, txfrb, 4, "at the start")) != NULL)
	goto done;
    if ((why = sends_are(s, before, 0, "at the start")) != NULL)
	goto done;
    if ((why = advance(TX_TON - 1)) != NULL)
	goto done;
    if ((why = sends_are(s, before, 0, "a tick before the RMARKER")) != NULL)
	goto done;
    if ((why = advance(1)) != NULL)
	goto done;
    if ((why = sends_are(s, before, 1, "at the RMARKER")) != NULL)
	goto done;

    if (!stub_wait_held(s, IRQ_TIMEOUT_MS)) {
	why = "the stub holds no completion for the delayed send";
	goto done;
    }
    stub_release_tx_done(s);
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS))
	why = "no completion for the delayed send";

done:
    stub_release_tx_done(s);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_delayed_two_phases(dw1000_t *dw, struct stub *s)
{
    return frozen(two_phases_frozen, dw, s);
}

/* A TRXOFF between the two phases cancels the send: past the
 * transmitter's start the model is in TX with TXFRB alone, and the
 * TRXOFF there leaves nothing to go out at the RMARKER. It disarms the
 * slot the first phase re-armed for the RMARKER, and a second phase
 * already taken from that slot finds the state no longer TX. The TRXOFF is
 * written to SYS_CTRL by hand, so that no driver clear of the status
 * can be what keeps TXFRS down; the transmit flags are cleared first,
 * so that a TXFRS read after is this send's.
 */
static const char *
trxoff_between_phases_frozen(dw1000_t *dw, struct stub *s)
{
    const uint32_t txfrb    = DW1000_FLG_SYS_STATUS_TXFRB;
    const uint32_t tx_flags = txfrb |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why      = NULL;
    unsigned       before;
    uint64_t       now, dx, wait;
    uint32_t       st;

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    s->hold_for_step    = true;
    before              = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE, tx_flags);

    now  = dw1000_get_system_time(dw);
    dx   = (now + MSEC(TX_FLAGS_LEAD_MS))
	 & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    wait = (uint64_t)delta(now, dx & ~0x1FFull) - TX_TON;
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_TXDLYS);

    if ((why = advance(wait + 1)) != NULL)
	goto done;
    if ((why = flags_are(dw, txfrb, 4, "past the start")) != NULL)
	goto done;

    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TRXOFF);

    if ((why = advance(TX_TON)) != NULL)
	goto done;
    if ((why = sends_are(s, before, 0, "past the RMARKER")) != NULL)
	goto done;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_TXFRS) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " past the RMARKER: TXFRS"
		     " set for a cancelled send", st);
	goto done;
    }
    if (sys_state_pmsc(dw) != 1)
	why = REASON("PMSC reads %u past the RMARKER, not 1 (IDLE)",
		     sys_state_pmsc(dw));

done:
    stub_release_tx_done(s);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_delayed_trxoff_between_phases(dw1000_t *dw, struct stub *s)
{
    return frozen(trxoff_between_phases_frozen, dw, s);
}

/* TXFRB raises the line for a host that has unmasked it. UM 7.2.16 gives
 * TXFRB its own mask bit, MTXFRB, so a delayed send's frame beginning,
 * set at the transmitter's start, is an interrupt of its own. Only MTXFRB
 * is unmasked here, so nothing else can be what raised the line, and the
 * completion that follows (TXFRS, masked) cannot either.
 *
 * Before the send, the mask is cleared and the four transmit flags with
 * it, so the line is low and TXFRB starts clear. After, the driver's
 * mask comes back through a zero, which makes a standing TXFRS a rising
 * edge again for the completion to be processed on.
 *
 * The stub holds the completion for TX_FLAGS_HOLD_MS, so that at the
 * interrupt the frame is on the air with TXFRB set and TXFRS clear: a
 * model that raised TXFRB together with the completion shows TXFRS
 * there. A read that the clock puts at or past the end of the hold is a
 * window the host missed, not a reading of the model, and the attempt
 * is made once more.
 */
static const char *
tx_delayed_txfrb_interrupt_once(dw1000_t *dw, struct stub *s, bool *missed)
{
    const uint32_t tx_flags = DW1000_FLG_SYS_STATUS_TXFRB |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why      = NULL;
    uint32_t       sys_mask;
    uint32_t       st;
    uint64_t       dx, now, seen_at;
    unsigned       before;
    bool           sent;

    *missed = false;
    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = TX_FLAGS_HOLD_MS;
    before              = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    sys_mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			tx_flags);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
			DW1000_FLG_SYS_MASK_MTXFRB);
    evt_reset();

    dx = (dw1000_get_system_time(dw) + MSEC(5))
       & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) != 0) {
	why = "dw1000_tx_start refused a send programmed 5 ms ahead";
	goto done;
    }

    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for TXFRB with MTXFRB alone unmasked";
	goto done;
    }
    st  = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    now = dw1000_emulation_clock();
    pthread_mutex_lock(&s->lock);
    sent    = s->tx_count != before;
    seen_at = s->tx_seen_at;
    pthread_mutex_unlock(&s->lock);
    if (sent && (delta(seen_at, now) >= (int64_t)MSEC(TX_FLAGS_HOLD_MS))) {
	*missed = true;
	goto done;
    }
    if ((st & tx_flags) != DW1000_FLG_SYS_STATUS_TXFRB) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " at the interrupt:"
		     " want TXFRB set and TXPRS, TXPHS and TXFRS clear",
		     st);
	goto done;
    }

done:
    pthread_mutex_lock(&s->lock);
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, sys_mask);
    if (why == NULL && (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done))
	why = "no completion for the delayed send";
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_delayed_txfrb_interrupt(dw1000_t *dw, struct stub *s)
{
    bool        missed;
    const char *why = tx_delayed_txfrb_interrupt_once(dw, s, &missed);

    if ((why == NULL) && missed)
	why = tx_delayed_txfrb_interrupt_once(dw, s, &missed);
    if ((why == NULL) && missed)
	why = "the interrupt was read outside its window twice: the host"
	      " was held up too long for the step to tell anything";
    return why;
}

/* The frame wait timeout the steps arm: RX_FWTO counts units of 512 * 128
 * ticks, so 19500 of them is 1 277 952 000 ticks, about 20 ms. */
#define FWTO_UNITS      19500
#define FWTO_TICKS      ((uint64_t)FWTO_UNITS * 512 * 128)

/* rx_keep_on: the pass that reports a frame wait timeout re-enables the
 * receiver by itself, with no rx_start from the test or the callbacks.
 * On the frozen clock the timeout comes due at its tick, the receiver
 * the pass brings back cannot time out again before PMSC is read, and
 * nothing one tick short of the period has stopped the first one.
 */
static const char *
rx_keep_on_after_timeout_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    st;
    unsigned    pmsc;

    cfgp->rx_keep_on = 1;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);      /* RXPTO out of the way */
    dw1000_rx_set_timeout(dw, FWTO_UNITS);

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    if ((why = advance(FWTO_TICKS - 1)) != NULL)
	goto done;
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5) {
	why = REASON("PMSC reads %u a tick before the frame wait timeout,"
		     " not 5 (RX)", pmsc);
	goto done;
    }
    if (line_state(NULL)) {
	why = "the line rose a tick before the frame wait timeout";
	goto done;
    }

    if ((why = advance(1)) != NULL)
	goto done;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXRFTO)) {
	why = REASON("RXRFTO not set %" PRIu64 " ticks after the start"
		     " (SYS_STATUS 0x%08" PRIx32 ")", FWTO_TICKS, st);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 1) {
	why = REASON("PMSC reads %u at the frame wait timeout, before the"
		     " pass, not 1 (IDLE)", pmsc);
	goto done;
    }

    if (!wait_irq(dw, IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the frame wait timeout";
	goto done;
    }
    if (!evt.rx_timeout) {
	why = "the rx_timeout callback was not called";
	goto done;
    }

    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the timeout, not 5 (RX): the pass"
		     " did not re-enable the receiver under rx_keep_on",
		     pmsc);

done:
    dw1000_rx_set_timeout(dw, 0);
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_rx_keep_on_after_timeout(dw1000_t *dw, struct stub *s)
{
    return frozen(rx_keep_on_after_timeout_frozen, dw, s);
}

/* rx_keep_on: the pass that reports a receive error re-enables the
 * receiver by itself. On the previous driver PMSC is left at 1 (IDLE).
 */
static const char *
step_rx_keep_on_after_error(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    status;
    unsigned    pmsc;

    cfgp->rx_keep_on = 1;
    rearm = false;

    /* Leave a bad frame in the stub. */
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0) {
	why = "the uncrc'd frame was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "the uncrc'd frame did not complete";
	goto done;
    }

    /* Get it back, and leave the error it raises unprocessed. */
    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the bad frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCE)) {
	why = REASON("RXFCE not in the status (0x%08" PRIx32 ") after the"
		      " bad frame", status);
	goto done;
    }

    /* So the re-enable's RX_CONFIG delivers nothing. */
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    dw1000_process_events(dw);
    if (!evt.rx_error) {
	why = "the rx_error callback was not called";
	goto done;
    }

    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the error, not 5 (RX): the pass"
		      " did not re-enable the receiver under rx_keep_on",
		      pmsc);

done:
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on: the pass that reports a single buffered good frame
 * re-enables the receiver by itself. On the previous driver PMSC is
 * left at 1 (IDLE).
 */
static const char *
step_rx_keep_on_after_good_frame(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    status;
    unsigned    pmsc;

    cfgp->rx_keep_on = 1;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }

    /* Get it back, and leave it unprocessed. */
    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the good frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXFCG not in the status (0x%08" PRIx32 ") after the"
		      " good frame", status);
	goto done;
    }

    /* So the re-enable's RX_CONFIG delivers nothing. */
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    dw1000_process_events(dw);
    if (!evt.rx_ok) {
	why = "the rx_ok callback was not called";
	goto done;
    }

    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the single buffered frame, not 5"
		      " (RX): the pass did not re-enable the receiver under"
		      " rx_keep_on", pmsc);

done:
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on: a completion whose send did not ask for a response brings
 * the receiver back by itself, and so does one that did, WAIT4RESP
 * having already brought it up on the chip. The first half fails on the
 * previous driver.
 */
static const char *
step_rx_keep_on_after_completion(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    unsigned    pmsc;

    cfgp->rx_keep_on = 1;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    /* Nothing asked after the send. */
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_txrx_idle(dw);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the send";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5) {
	why = REASON("PMSC reads %u after the completion, not 5 (RX): the"
		      " pass did not re-enable the receiver under"
		      " rx_keep_on", pmsc);
	goto done;
    }

    /* A response asked for: WAIT4RESP already brings the receiver up on
     * the chip, and the policy must still find it there.
     */
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception (wait4resp)";
	goto done;
    }
    dw1000_txrx_idle(dw);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the send expecting a response was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the send expecting a response";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the wait4resp completion, not 5"
		      " (RX)", pmsc);

done:
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on: a dw1000_rx_start() issued over a send on the air is
 * recorded rather than refused, nothing written to the chip until the
 * send completes. On the previous driver the rx_start below answers
 * DW1000_RX_ERR_BUSY.
 */
static const char *
step_rx_keep_on_deferred_receive_start(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    unsigned    pmsc;
    int         rc;

    cfgp->rx_keep_on = 1;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 100;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }

    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("dw1000_rx_start() over a send on the air answered %d,"
		      " not 0: it should be recorded under rx_keep_on, not"
		      " refused", rc);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 4) {
	why = REASON("PMSC reads %u right after the deferred rx_start, not"
		      " 4 (TX): something was written to the chip", pmsc);
	goto done;
    }

    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the send";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the deferred rx_start's"
		      " completion, not 5 (RX)", pmsc);

done:
    pthread_mutex_lock(&s->lock);
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on stops asking once the host has: after dw1000_txrx_off() an
 * event pass with nothing pending must not bring the receiver back. On
 * the frozen clock no receive timeout can come due between the start
 * and the TRXOFF and leave the pass something to act on.
 */
static const char *
rx_keep_on_stops_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    unsigned    pmsc;

    (void)s;

    cfgp->rx_keep_on = 1;
    rearm = false;

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    dw1000_txrx_off(dw);
    dw1000_process_events(dw);

    pmsc = sys_state_pmsc(dw);
    if (pmsc != 1)
	why = REASON("PMSC reads %u after dw1000_txrx_off(), not 1 (IDLE):"
		      " rx_keep_on re-enabled the receiver", pmsc);

done:
    cfgp->rx_keep_on = 0;
    return why;
}

static const char *
step_rx_keep_on_stops_at_txrx_off(dw1000_t *dw, struct stub *s)
{
    return frozen(rx_keep_on_stops_frozen, dw, s);
}

/* A delayed send armed 5 ms ahead, which the chip drops, a plain one or,
 * with @p embed, one embedding its timestamp, whose arming is the read
 * that computed DX_TIME, made before it; @p age then
 * stands for the time gone by before the host sights it again, by
 * moving the record the dropped-send check compares with the clock:
 * the host deadline with a host clock, DX_TIME and the arming without.
 * Then two sends 3 ms apart: the first sighting only suspects the send
 * and must answer busy, which costs one send by design; the second must
 * find the send dropped and go out, and complete.
 *
 * One attempt; *missed says that this thread was held up past DX_TIME
 * before the plain send was armed, which the step cannot tell from an
 * arming dated wrongly, so the attempt judged nothing.
 */
static const char *
dropped_delayed_then_send_once(dw1000_t *dw, struct stub *s,
			       void (*age)(dw1000_t *dw, uint64_t dx),
			       bool embed, bool *missed)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const int   mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
		       DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
		       DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
		       DW1000_TX_DELAYED_DELAY;
    uint8_t     frame[PAYLOAD_LEN];
    const char *why = NULL;
    uint64_t    dx;
    int         rc1, rc2;
#if DW1000_HOST_CLOCK
    dw1000_time_t t0, t1;
#endif

    *missed = false;
    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    dw1000_emulation_drop_next_start(emup);
    if (embed) {
	dx = 0;
	memcpy(frame, payload, PAYLOAD_LEN);
#if DW1000_HOST_CLOCK
	t0 = dw1000_now();
#endif
	if (dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				    (size_t)0, (uint32_t)MSEC(5)) != 0) {
	    why = "the embedding send to be dropped was refused";
	    goto done;
	}
#if DW1000_HOST_CLOCK
	t1 = dw1000_now();
#endif
	for (unsigned i = 0; i < 5; i++)
	    dx |= (uint64_t)frame[i] << (8 * i);
	dx = (dx - dw->config->tx_antenna_delay) & mask;
#if DW1000_HOST_CLOCK
	/* The deadline is the host time of that read, taken within the
	 * call, plus the 5 ms asked for, rounded up to DX_TIME's 512 ticks
	 * and then to a microsecond: no less, and no more. */
	if ((dw->tx_due < t0 + 5000) || (dw->tx_due > t1 + 5001)) {
	    why = REASON("the host deadline %lld us after the send began,"
			 " %lld us after it returned: not the dating read"
			 " plus its 5 ms lead",
			 (long long)(dw->tx_due - t0),
			 (long long)(dw->tx_due - t1));
	    goto done;
	}
#else
	/* The lead from that read to DX_TIME is the 5 ms asked for, rounded
	 * up to DX_TIME's 512 ticks: no less, and no more. */
	if ((((dx - dw->tx_armed) & mask) < MSEC(5)) ||
	    (((dx - dw->tx_armed) & mask) >= MSEC(5) + 512)) {
	    why = REASON("the arming read %llu ticks before DX_TIME, not"
			 " the 5 ms lead rounded up: not the read DX_TIME"
			 " was computed from",
			 (unsigned long long)((dx - dw->tx_armed) & mask));
	    goto done;
	}
#endif
    } else {
#if DW1000_HOST_CLOCK
	t0 = dw1000_now();
#endif
	dx = (dw1000_get_system_time(dw) + MSEC(5)) & mask;
	dw1000_txrx_set_time(dw, dx);
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_DELAYED_START) != 0) {
	    why = "the delayed send to be dropped was refused";
	    goto done;
	}
#if DW1000_HOST_CLOCK
	t1 = dw1000_now();
	/* A plain delayed send dates its wait with a read after the
	 * command, and DX_TIME read back for its lead: the deadline is
	 * then 5 ms after this test's own read, the model's clock running
	 * at the host's, and the millisecond below it is slack for the
	 * two clocks' readings, not for the lead. */
	if ((dw->tx_due < t0 + 4000) || (dw->tx_due > t1 + 5001)) {
	    why = REASON("the host deadline %lld us after the test's read,"
			 " %lld us after the send returned: not 5 ms from"
			 " the test's read",
			 (long long)(dw->tx_due - t0),
			 (long long)(dw->tx_due - t1));
	    goto done;
	}
#else
	/* On the model's clock, DX_TIME already gone by when the send
	 * returned: this thread was held up past it between its read and
	 * the arming, and an arming dated past DX_TIME is then right. */
	if (delta(dx, dw1000_emulation_clock()) >= 0) {
	    *missed = true;
	    goto done;
	}
	/* A plain delayed send dates its wait with a read after the
	 * command: after this test's own read, and before DX_TIME. */
	if ((((dx - dw->tx_armed) & mask) == 0) ||
	    (((dx - dw->tx_armed) & mask) > MSEC(5))) {
	    why = REASON("the arming read %llu ticks before DX_TIME, not"
			 " inside the 5 ms the send was given",
			 (unsigned long long)((dx - dw->tx_armed) & mask));
	    goto done;
	}
	/* DX_TIME is stored at arming, not read again at each look. */
	if (dw->tx_due != dx) {
	    why = REASON("the stored DX_TIME %llu is not the one set, %llu",
			 (unsigned long long)dw->tx_due,
			 (unsigned long long)dx);
	    goto done;
	}
#endif
    }

    age(dw, dx);

    rc1 = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			 DW1000_TX_IMMEDIATE);
    if ((rc1 != DW1000_TX_ERR_BUSY) || evt.tx_dropped) {
	why = REASON("the first sighting answered %d (dropped: %d), not"
		     " DW1000_TX_ERR_BUSY: it should only suspect the send",
		     rc1, (int)evt.tx_dropped);
	goto done;
    }
    usleep(3000);
    rc2 = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			 DW1000_TX_IMMEDIATE);
    if (rc2 != 0 || !evt.tx_dropped) {
	why = REASON("the second sighting, 3 ms on, answered %d (dropped:"
		     " %d): it should have found the send dropped and gone"
		     " out", rc2, (int)evt.tx_dropped);
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	why = "no completion for the send after the dropped one";

done:
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    return why;
}

/* dropped_delayed_then_send_once(), made once more when this thread was
 * held up, as tx_delayed_txfrb_interrupt_once() is. */
static const char *
dropped_delayed_then_send(dw1000_t *dw, struct stub *s,
			  void (*age)(dw1000_t *dw, uint64_t dx), bool embed)
{
    bool        missed;
    const char *why = dropped_delayed_then_send_once(dw, s, age, embed,
						     &missed);

    if ((why == NULL) && missed)
	why = dropped_delayed_then_send_once(dw, s, age, embed, &missed);
    if ((why == NULL) && missed)
	why = "the send was armed past DX_TIME twice: the host was held"
	      " up too long for the step to tell anything";
    return why;
}

/* Ten seconds on: with a host clock, the deadline ten seconds behind
 * it; without, DX_TIME and the arming both ten seconds behind the chip's
 * clock. Either is what waiting ten seconds would give the check. */
static void
age_ten_seconds(dw1000_t *dw, uint64_t dx)
{
    (void)dx;
#if DW1000_HOST_CLOCK
    dw->tx_due = dw1000_now() - 10000000u;
#else
    const uint64_t back = (dw1000_get_system_time(dw) - MSEC(10000))
			  & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);

    dw->tx_due   = back;
    dw->tx_armed = (back - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
#endif
}

/* The arming dated a millisecond past DX_TIME, then ten milliseconds on.
 * With a host clock the arming has already judged such a send due at
 * once, its deadline the host time of that dating read: a millisecond
 * past the deadline DX_TIME gave. */
static void
age_armed_late(dw1000_t *dw, uint64_t dx)
{
#if DW1000_HOST_CLOCK
    (void)dx;
    dw->tx_due += 1000u;
#else
    dw->tx_armed = (dx + MSEC(1)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
#endif
    usleep(10000);
}

/* A dropped delayed send sighted again only ten seconds on, as a host
 * sending every ten seconds sights it. Ten seconds is past half a period
 * of the 40-bit clock, where how far ahead DX_TIME reads would call the
 * send still waiting.
 */
static const char *
step_dropped_delayed_found_out_late(dw1000_t *dw, struct stub *s)
{
    return dropped_delayed_then_send(dw, s, age_ten_seconds, false);
}

/* The same, the send embedding its timestamp: the read that computed
 * DX_TIME dates its arming, and the dropped send is found out as well.
 */
static const char *
step_dropped_embed_found_out_late(dw1000_t *dw, struct stub *s)
{
    return dropped_delayed_then_send(dw, s, age_ten_seconds, true);
}

/* A dropped delayed send armed past its own time: the host was held up
 * between the command and the read that dates the arming, past DX_TIME.
 * The send came due at once and is not waiting; a lead taken from the
 * arming to DX_TIME, the wrong way round, would be almost a whole period
 * of the clock, 17 s of busy sends.
 */
static const char *
step_dropped_delayed_armed_late(dw1000_t *dw, struct stub *s)
{
    return dropped_delayed_then_send(dw, s, age_armed_late, false);
}

#if DW1000_HOST_CLOCK
/* A delayed send dated by a read a millisecond past the DX_TIME it
 * gives, armed through _dw1000_tx_start() with that dating: the lead
 * from the read to DX_TIME is then almost a whole period of the 40-bit
 * clock, over half of it, and the arming takes the send as due at once,
 * its host deadline the host time of the read. Taken as it reads, the
 * lead would put the deadline 17 s on, 17 s of busy sends. The chip
 * drops the send, and two sends 3 ms apart then find it out: the first
 * only suspects it, the second sends and completes.
 */
static const char *
step_arm_due_at_once(dw1000_t *dw, struct stub *s)
{
    const uint64_t    mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const char       *why  = NULL;
    dw1000_tx_dated_t dated;
    int               rc;

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    dw1000_emulation_drop_next_start(emup);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, PAYLOAD_LEN + DW1000_CRC_LENGTH, 0,
		    DW1000_TX_DELAYED_START);
    dated.dx   = (dw1000_get_system_time(dw) + MSEC(5)) & mask;
    dated.time = (dated.dx + MSEC(1)) & mask;
    dated.host = dw1000_now();
    dw1000_txrx_set_time(dw, dated.dx);
    if (_dw1000_tx_start(dw, DW1000_TX_DELAYED_START, &dated) != 0) {
	why = "the delayed send to be dropped was refused";
	goto done;
    }
    if (dw->tx_due != dated.host) {
	why = REASON("the host deadline is %lld us after the dating read,"
		     " not at it: a lead over half the period was taken"
		     " as a wait", (long long)(dw->tx_due - dated.host));
	goto done;
    }

    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if ((rc != DW1000_TX_ERR_BUSY) || evt.tx_dropped) {
	why = REASON("the first sighting answered %d (dropped: %d), not"
		     " DW1000_TX_ERR_BUSY: it should only suspect the send",
		     rc, (int)evt.tx_dropped);
	goto done;
    }
    usleep(3000);
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0 || !evt.tx_dropped) {
	why = REASON("the second sighting, 3 ms on, answered %d (dropped:"
		     " %d): it should have found the send dropped and gone"
		     " out", rc, (int)evt.tx_dropped);
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	why = "no completion for the send after the dropped one";

done:
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    return why;
}
#endif

/* The temperature read reports whether it read: with a delayed send
 * pending it answers false, leaves both outputs as they were and writes
 * none of the registers the read writes; idle, true, both set.
 */
static const char *
step_temp_read_reports(dw1000_t *dw, struct stub *s)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    int16_t  temp = INT16_MIN;
    uint16_t vbat = 0;
    unsigned before;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_idle(dw);
    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(20)) & mask);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_DELAYED_START) != 0)
	return "the delayed send to read beside was refused";
    if (! dw1000_tx_is_pending(dw))
	return "the delayed send is not pending";
    before = dw1000_emulation_rf_writes_in_send(emup);
    if (dw1000_read_temp_vbat(dw, &temp, &vbat))
	return "a read with a send pending answered true";
    if (dw1000_emulation_rf_writes_in_send(emup) != before)
	return REASON("a refused read wrote RF_CONF or TC_SARC %u times"
		      " during the send",
		      dw1000_emulation_rf_writes_in_send(emup) - before);
    if ((temp != INT16_MIN) || (vbat != 0))
	return REASON("a refused read wrote its outputs: temp %d vbat %u",
		      (int)temp, (unsigned)vbat);

    dw1000_txrx_idle(dw);
    if (dw1000_tx_is_pending(dw))
	return "a send is still pending after dw1000_txrx_idle()";
    if (! dw1000_read_temp_vbat(dw, &temp, &vbat))
	return "an idle read answered false";
    if ((temp == INT16_MIN) || (vbat == 0))
	return REASON("an idle read left its outputs: temp %d vbat %u",
		      (int)temp, (unsigned)vbat);
    return NULL;
}

#if DW1000_WITH_TEMP_COMPENSATION
/* Both pulse generator calibrations leave the chip as they found it:
 * TC_PGDELAY and TC_PG_CTRL, which every trial writes, read the same
 * after each call as before it. A delay left at the last trial is a
 * transmit bandwidth nobody configured, and a CALSTART left set starts
 * a measurement on the next write to the register.
 */
static const char *
step_pg_calibration_restores(dw1000_t *dw, struct stub *s)
{
    static const char *const name[] = { "dw1000_tx_get_pg_count()",
					"dw1000_tx_calibrate_pg_delay()" };
    (void)s;

    dw1000_txrx_idle(dw);
    for (int i = 0 ; i < 2 ; i++) {
	const uint8_t delay = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL,
						DW1000_OFF_TC_PGDELAY);
	const uint8_t ctrl  = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL,
						DW1000_OFF_TC_PG_CTRL);

	if (i == 0)
	    (void)dw1000_tx_get_pg_count(dw, 0x80);
	else
	    (void)dw1000_tx_calibrate_pg_delay(dw, 1000);

	const uint8_t delay_after = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL,
						      DW1000_OFF_TC_PGDELAY);
	const uint8_t ctrl_after  = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL,
						      DW1000_OFF_TC_PG_CTRL);
	if ((delay_after != delay) || (ctrl_after != ctrl))
	    return REASON("%s left TC_PGDELAY 0x%02x (was 0x%02x) and"
			  " TC_PG_CTRL 0x%02x (was 0x%02x)", name[i],
			  (unsigned)delay_after, (unsigned)delay,
			  (unsigned)ctrl_after, (unsigned)ctrl);
    }
    return NULL;
}
#endif

/* The transmit power octets at the two ends of the coarse field. A
 * coarse field of 000 is the 15 dB setting and 0x00 a level like any
 * other; a coarse field of 111 is the output turned off (UM §7.2.31.1),
 * which a temperature correction must leave off rather than read as a
 * gain and turn on.
 */
static const char *
step_tx_power_octets(dw1000_t *dw, struct stub *s)
{
    (void)s;

    if (dw1000_tx_power_to_05db(0x00000000) != 30)
	return REASON("0x00 decodes to %u half-dB, want 30 (15 dB)",
		      (unsigned)dw1000_tx_power_to_05db(0x00000000));

#if DW1000_WITH_TEMP_COMPENSATION
    /* Channel 5, 20 °C warmer: 13 x 2000 / 10000 rounds to +3 half-dB. */
    static const struct { uint32_t in, want; } c[] = {
	{ 0xE0E0E0E0, 0xE0E0E0E0 },  /* off stays off                */
	{ 0x00000000, 0x03030303 },  /* 15 dB + 1.5 dB, coarse first  */
	{ 0xE000E000, 0xE003E003 },  /* each octet on its own         */
    };
    for (size_t i = 0 ; i < sizeof(c) / sizeof(c[0]) ; i++) {
	uint32_t got = dw1000_tx_power_temp_correction(dw, c[i].in, 2000);
	if (got != c[i].want)
	    return REASON("a +20 C correction of 0x%08" PRIx32 " gave 0x%08"
			  PRIx32 ", want 0x%08" PRIx32,
			  c[i].in, got, c[i].want);
    }
#else
    (void)dw;
#endif
    return NULL;
}

/* A send the chip drops (Errata TX-1, or a start written into an active
 * receiver): the model does it on request, no transmit flag is ever
 * raised, and the chip stays exactly as it was. The driver has to find
 * that out for itself, past the send's airtime, and free the transmitter
 * again.
 */
static const char *
dropped_send_found_out_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    status;
    unsigned    pmsc;
    int         rc;

    cfgp->rx_keep_on = 0;                       /* manual policy */

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The model drops the next start, as the chip does under TX-1. */
    dw1000_emulation_drop_next_start(emup);
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the dropped send answered %d, not 0: the chip drops"
		      " such a send silently, it does not refuse it", rc);
	goto done;
    }

    pmsc   = sys_state_pmsc(dw);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (pmsc == 4) {
	why = "PMSC reads 4 (TX) right after the dropped send: it was not"
	      " dropped";
	goto done;
    }
    if (status & (DW1000_FLG_SYS_STATUS_TXFRB | DW1000_FLG_SYS_STATUS_TXPRS |
		  DW1000_FLG_SYS_STATUS_TXPHS | DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("the dropped send's status (0x%08" PRIx32 ") carries a"
		      " transmit flag: it was not really dropped", status);
	goto done;
    }

    /* First sighting: suspected, not yet dropped. */
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0 || evt.tx_dropped) {
	why = REASON("the first rx_start over the suspected send answered"
		      " %d (dropped: %d): a first sighting records the start"
		      " and drops nothing", rc, (int)evt.tx_dropped);
	goto done;
    }

    /* Second sighting, 3 ms on, past the airtime and the one millisecond
     * margin: dropped, reported, and the receiver enabled.
     */
    if ((why = sightings_advance(3000)) != NULL)
	goto done;
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the second rx_start past the dropped send's bound"
		      " answered %d, not 0", rc);
	goto done;
    }
    if (!evt.tx_dropped) {
	why = "the tx_dropped callback was not called";
	goto done;
    }

    /* And the transmitter really is free again. */
    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after the dropped one was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the send after the dropped one";
	goto done;
    }

    /* A start recorded and already honoured (the two rx_start() calls
     * above, over the dropped send) must not fire again at a later
     * completion under the manual policy: one more idle/send/wait, and
     * the receiver must not have come back up on its own.
     */
    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the closing send was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the closing send";
	goto done;
    }
    if (sys_state_pmsc(dw) != 1)
	why = REASON("PMSC reads %u after the closing completion, not 1"
		      " (IDLE): a start recorded and already honoured fired"
		      " again", sys_state_pmsc(dw));

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_dropped_send_found_out(dw1000_t *dw, struct stub *s)
{
    return frozen_sighted(dropped_send_found_out_frozen, dw, s);
}

/* A second look at a dropped send within the same microsecond of the
 * host clock: no time has passed since the first look suspected it, so
 * the send is still busy, not dropped. The frozen reading is even, the
 * case a stamp that sets its low bit would read as an elapsed time
 * below zero. Without a host clock the dropped-send check dates on the
 * chip's clock and the freeze has no effect; the two looks still come
 * well within the bound, unless this thread is held up between them.
 * That is judged on the model's clock: a millisecond or more from the
 * dropped send to the second look's return, a span the bound of the
 * airtime and its millisecond's margin can be reached in, and the
 * attempt judged nothing and is made once more, as
 * tx_delayed_txfrb_interrupt_once() does.
 */
#define SIGHTING_SPAN_MAX       MSEC(1)

/* Whether a look that has just returned came too long after @p from to
 * be judged. Never with a host clock: the frozen reading is what the
 * driver dates the looks by there, however long this thread took. */
static bool
sighting_late(uint64_t from)
{
#if DW1000_HOST_CLOCK
    (void)from;
    return false;
#else
    return delta(from, dw1000_emulation_clock())
	>= (int64_t)SIGHTING_SPAN_MAX;
#endif
}

static const char *
second_sighting_once(dw1000_t *dw, struct stub *s, bool *missed)
{
    const char *why = NULL;
    uint64_t    from;
    int         rc;

    *missed = false;
    cfgp->rx_keep_on = 0;                       /* manual policy */
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    dw1000_emulation_drop_next_start(emup);
    from = dw1000_emulation_clock();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the send to be dropped answered %d, not 0", rc);
	goto done;
    }

    now_frozen = (__real_dw1000_now() & ~(dw1000_time_t)1) + 2;
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if ((*missed = sighting_late(from)))
	goto done;
    if ((rc != DW1000_TX_ERR_BUSY) || evt.tx_dropped) {
	why = REASON("the first look answered %d (dropped: %d), not"
		     " DW1000_TX_ERR_BUSY: it should only suspect the send",
		     rc, (int)evt.tx_dropped);
	goto done;
    }
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if ((*missed = sighting_late(from)))
	goto done;
    if ((rc != DW1000_TX_ERR_BUSY) || evt.tx_dropped)
	why = REASON("the second look, in the same microsecond, answered"
		     " %d (dropped: %d), not DW1000_TX_ERR_BUSY: no time has"
		     " passed since the suspicion", rc, (int)evt.tx_dropped);

done:
    now_frozen = 0;
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    return why;
}

static const char *
step_second_sighting_same_usec(dw1000_t *dw, struct stub *s)
{
    bool        missed;
    const char *why = second_sighting_once(dw, s, &missed);

    if ((why == NULL) && missed)
	why = second_sighting_once(dw, s, &missed);
    if ((why == NULL) && missed)
	why = "the two looks were a millisecond or more apart twice: the"
	      " host was held up too long for the step to tell anything";
    return why;
}

/* A real send held on the air by the medium must not be mistaken for a
 * dropped one, however long the diagnosis is given to keep looking. On
 * the frozen clocks the stub holds the completion until the step
 * releases it, and the second look is 3 ms after the first, to the tick.
 */
static const char *
real_send_not_dropped_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    unsigned    pmsc;
    int         rc;

    cfgp->rx_keep_on = 0;                       /* manual policy */

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    s->hold_for_step    = true;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }

    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("rx_start over a real send in flight answered %d, not"
		      " 0: it is recorded, not refused", rc);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 4) {
	why = REASON("PMSC reads %u while the real send is in flight, not"
		      " 4 (TX): no suspicion should have been raised", pmsc);
	goto done;
    }

    if ((why = sightings_advance(3000)) != NULL)
	goto done;
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0 || evt.tx_dropped) {
	why = REASON("rx_start 3 ms into a real send answered %d (dropped:"
		      " %d): a real send must not be called dropped", rc,
		      (int)evt.tx_dropped);
	goto done;
    }

    if (!stub_wait_held(s, IRQ_TIMEOUT_MS)) {
	why = "the stub holds no completion for the real send";
	goto done;
    }
    stub_release_tx_done(s);
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the real send";
	goto done;
    }
    /* Recorded twice, executed once: the receiver is up at the
     * completion, under the manual policy too. */
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u after the completion, not 5 (RX): the"
		      " starts recorded over the send were not honoured",
		      sys_state_pmsc(dw));
	goto done;
    }

done:
    /* A completion still held is let go, and a hold not yet taken is
     * cleared: the next step's send must not be held. */
    stub_release_tx_done(s);
    return why;
}

static const char *
step_real_send_not_dropped(dw1000_t *dw, struct stub *s)
{
    return frozen_sighted(real_send_not_dropped_frozen, dw, s);
}

/* The transmit flags of a completion that is consumed rather than
 * reported are cleared where the send stops being this send's, so that
 * a start the chip drops inherits nothing from it. UM 7.2.17 has the
 * four "automatically cleared at the next transmitter enable", and a
 * start the chip drops is never one.
 *
 * Half A: a completion left standing is consumed by the next send,
 * whose start the model drops. The pass that follows must not book the
 * stale TXFRS as that send's completion: a tx_done for a frame that
 * never left.
 *
 * Half B: a polling host acknowledges with dw1000_tx_clear_status_done(),
 * which must leave none of TXFRB, TXPRS and TXPHS standing either.
 * _dw1000_tx_dropped() takes any of the four as proof the send is on
 * the air, so with one of them there the drop is never found out and
 * every later send is refused DW1000_TX_ERR_BUSY for ever.
 *
 * On the frozen clocks the dropped start of half B is looked at twice,
 * 3 ms apart to the tick: suspected at the first look, found out at the
 * second.
 */
static const char *
dropped_start_after_consumed_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    unsigned    tx_before, tx_after;
    uint32_t    status;
    int         i, rc;

    cfgp->rx_keep_on = 0;                       /* manual policy */

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    /*-- Half A: the completion consumed by the next send -------------*/
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "A: the first send was refused";
	goto done;
    }
    for (i = 0; i < 200 && !dw1000_tx_is_status_done(dw); i++)
	usleep(10000);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "A: the first send did not complete";
	goto done;
    }
    /* Deliberately not processed: the completion stands on the chip. */

    dw1000_emulation_drop_next_start(emup);
    pthread_mutex_lock(&s->lock);
    tx_before = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("A: the send over the standing completion answered %d,"
		      " not 0", rc);
	goto done;
    }
    if ((why = settle()) != NULL)
	goto done;
    pthread_mutex_lock(&s->lock);
    tx_after = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (tx_after != tx_before) {
	why = "A: the send meant to be dropped reached the medium";
	goto done;
    }

    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    dw1000_process_events(dw);
    if (evt.tx_done) {
	why = REASON("A: tx_done for a start the chip dropped (status"
		      " 0x%08" PRIx32 "): the consumed completion's flags"
		      " were still there", status);
	goto done;
    }

    /*-- Half B: the polling host's acknowledgement -------------------*/
    dw1000_txrx_off(dw);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "B: the first send was refused";
	goto done;
    }
    for (i = 0; i < 200 && !dw1000_tx_is_status_done(dw); i++)
	usleep(10000);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "B: the first send did not complete";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */

    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (status & (DW1000_FLG_SYS_STATUS_TXFRB | DW1000_FLG_SYS_STATUS_TXPRS |
		  DW1000_FLG_SYS_STATUS_TXPHS | DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("B: dw1000_tx_clear_status_done() left 0x%08" PRIx32
		      ": a transmit flag of the acknowledged send stands",
		      status);
	goto done;
    }

    dw1000_emulation_drop_next_start(emup);
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("B: the send meant to be dropped answered %d, not 0",
		      rc);
	goto done;
    }

    /* The two sightings _dw1000_tx_dropped() asks for, the second past
     * the frame's airtime and the detector's millisecond. */
    dw1000_process_events(dw);
    if (evt.tx_dropped) {
	why = "B: the dropped start was called dropped at its first sighting";
	goto done;
    }
    if ((why = sightings_advance(3000)) != NULL)
	goto done;
    dw1000_process_events(dw);
    if (!evt.tx_dropped) {
	why = "B: the dropped start was not found out at its second"
	      " sighting, 3 ms on";
	goto done;
    }

    /* And the transmitter really is free again, not refused for ever. */
    dw1000_txrx_idle(dw);
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("B: the send after the dropped one answered %d"
		      " (DW1000_TX_ERR_BUSY is %d)", rc, DW1000_TX_ERR_BUSY);
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	why = "B: no completion for the send after the dropped one";

done:
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_dropped_start_after_a_consumed_completion(dw1000_t *dw, struct stub *s)
{
    return frozen_sighted(dropped_start_after_consumed_frozen, dw, s);
}

/* A send needs no idle from the host: the receiver is listening, and
 * dw1000_tx_send() takes the transceiver to IDLE itself, keeping the
 * receiver's events. Before, the start went into the active receiver
 * and the chip dropped it.
 */
static const char *
step_send_needs_no_idle(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = "the receiver is not listening before the send";
	goto done;
    }
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send from a listening receiver was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the send from a listening receiver: the"
	      " start went into the receiver and was dropped";
	goto done;
    }
 done:
    dw1000_txrx_off(dw);
    return why;
}

/* A completion left standing is consumed by the next send: the host
 * that sends again rather than process it has said what it wants, and
 * the transmitter is free. Before, the second send was refused busy.
 */
static const char *
step_standing_completion_is_consumed(dw1000_t *dw, struct stub *s)
{
    const char *why      = NULL;
    uint32_t    consumed = dw1000_tx_get_consumed(dw);
    int         rc;

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send A was refused";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for send A's completion";
	goto done;
    }
    /* A's completion stands, unprocessed. */
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("send B over A's standing completion answered %d,"
		      " not 0", rc);
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for send B";
	goto done;
    }
    if (_dw1000_tx_pending(dw)) {
	why = "the transmitter is still held after send B's completion";
	goto done;
    }
    /* A's completion is counted as taken over; B's, reported, is not. */
    if (dw1000_tx_get_consumed(dw) - consumed != 1) {
	why = REASON("%" PRIu32 " completions counted as taken over, not 1:"
		     " A's only", dw1000_tx_get_consumed(dw) - consumed);
	goto done;
    }
 done:
    dw1000_txrx_off(dw);
    return why;
}


/* State follows a re-arm from rx_ok: single buffered only. The pass
 * that reports a good frame sets dw->state to IDLE before the callback
 * runs (see dw1000_process_events()), so that a dw1000_rx_start() the
 * callback makes is what stands afterwards. On the old driver that
 * state was overwritten to IDLE again after the callback had already
 * put the receiver back up, so a send right after found IDLE, went
 * into the listening receiver, and never completed.
 *
 * Double buffered's rx_ok must not re-enable the receiver itself (the
 * swinging buffer rule), so there is nothing for a re-arm to pin down
 * there.
 */
static const char *
step_state_follows_rearm(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to echo back was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "the frame to echo back did not complete";
	goto done;
    }

    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    rearm = true;
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the good frame";
	goto done;
    }

    /* Delivery off before the pass runs: the callback's own re-arm
     * below must not have the stub echo the very same frame straight
     * back. RXAUTR is off, so a second good frame arriving that fast
     * would idle the chip again on the model's own side (UM 5.3.2)
     * before this step gets to look, racing the very state being
     * pinned down here rather than exercising it.
     */
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_process_events(dw);

    if (!evt.rx_ok) {
	why = "the rx_ok callback was not called";
	goto done;
    }
    if (evt.rx_start_rc != 0) {
	why = REASON("dw1000_rx_start() from rx_ok answered %d, not 0",
		      evt.rx_start_rc);
	goto done;
    }
    if (dw->state != DW1000_STATE_RX) {
	why = REASON("dw->state is %u after the re-arm, not"
		      " DW1000_STATE_RX (%d)", dw->state, DW1000_STATE_RX);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u after the re-arm, not 5 (RX)",
		      sys_state_pmsc(dw));
	goto done;
    }

    rearm = false;
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after the re-arm was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	why = "no completion for the send after the re-arm: dw->state read"
	      " IDLE and the start went into the listening receiver";

done:
    rearm = false;
    dw1000_txrx_off(dw);
    return why;
}

/* A frame beside the send's own completion, in one status word, leaves
 * the state up: double buffered only. On the old driver the pass ended
 * at IDLE with the receiver still up on the chip, and a response
 * expected send lost its RX_W4R.
 *
 * On the frozen clock nothing here is timed: the frames and the
 * completions are datagrams, waited for by their effect on the chip.
 */
static const char *
state_beside_completion_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    status;
    int         i;

    if (!TIMING_DBLBUFF)
	return NULL;                 /* double buffered only */

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    /* First half: a send with no response expected. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to hold was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "the frame to hold did not complete";
	goto done;
    }

    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the held frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXFCG not in the status (0x%08" PRIx32 ")", status);
	goto done;
    }

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send beside the held frame was refused";
	goto done;
    }
    for (i = 0; i < 200 && !dw1000_tx_is_status_done(dw); i++)
	usleep(10000);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the send beside the held frame did not complete";
	goto done;
    }
    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass beside the"
		      " completion", (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }
    if (dw->state != DW1000_STATE_RX) {
	why = REASON("dw->state is %u, not DW1000_STATE_RX (%d)",
		      dw->state, DW1000_STATE_RX);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u, not 5 (RX)", sys_state_pmsc(dw));
	goto done;
    }

    /* Second half: repeat, this time expecting a response. */
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the second frame to hold was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "the second frame to hold did not complete";
	goto done;
    }

    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the second reception";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the second held frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXFCG not in the status (0x%08" PRIx32 ") the second"
		      " time", status);
	goto done;
    }

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send beside the held frame was refused";
	goto done;
    }
    for (i = 0; i < 200 && !dw1000_tx_is_status_done(dw); i++)
	usleep(10000);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the response-expected send did not complete";
	goto done;
    }
    dw1000_process_events(dw);
    /* The frame beside the completion is taken for the response the
     * send expected, the two being indistinguishable here: RX, and no
     * response expected any more. */
    if (dw->state != DW1000_STATE_RX) {
	why = REASON("dw->state is %u, not DW1000_STATE_RX (%d): a frame"
		      " beside the completion stands for the response",
		      dw->state, DW1000_STATE_RX);
	goto done;
    }
    if (dw1000_tx_is_expecting_response(dw))
	why = "dw1000_tx_is_expecting_response is true after the"
	      " response-expected send beside the held frame";

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_state_beside_completion(dw1000_t *dw, struct stub *s)
{
    return frozen(state_beside_completion_frozen, dw, s);
}

/* The single buffered twin of the step above: a good frame beside a
 * response-expected send's own completion must not cost the send its
 * TX_W4R. Single buffered, the good-frame branch takes the transceiver
 * to IDLE once the transmitter is off the air, and it used to do so over
 * TX_W4R, leaving _dw1000_state_tx_done() nothing to turn into RX_W4R:
 * the state read IDLE with the chip's own WAIT4RESP receiver up, and the
 * send that followed went into it and was dropped.
 *
 * On the frozen clock nothing here is timed: the frames and the
 * completions are datagrams, waited for by their effect on the chip.
 */
static const char *
state_beside_completion_single_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    status;
    unsigned    tx_before, tx_after;
    int         i;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    cfgp->rx_keep_on = 0;

    /* A frame for the receiver to hold, sent now and looped back below. */
    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to hold was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "the frame to hold did not complete";
	goto done;
    }

    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the held frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXFCG not in the status (0x%08" PRIx32 ")", status);
	goto done;
    }

    /* The response-expected send, beside that standing frame. */
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send beside the held frame was refused";
	goto done;
    }
    for (i = 0; i < 200 && !dw1000_tx_is_status_done(dw); i++)
	usleep(10000);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the response-expected send did not complete";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_TXFRS))
	!= (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		      " (0x%08" PRIx32 "): the case under test never arose",
		      status);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass beside the"
		      " completion", (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }

    /* The chip put its own WAIT4RESP receiver up at the end of the
     * frame, and the state has to say so: RX_W4R, or RX if the frame
     * beside the completion stood for the response. Never IDLE. */
    if ((dw->state != DW1000_STATE_RX_W4R) &&
	(dw->state != DW1000_STATE_RX)) {
	why = REASON("dw->state is %u, neither DW1000_STATE_RX_W4R (%d) nor"
		      " DW1000_STATE_RX (%d): the WAIT4RESP send lost its"
		      " state to the good frame beside its completion",
		      dw->state, DW1000_STATE_RX_W4R, DW1000_STATE_RX);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u, not 5 (RX): the chip's own WAIT4RESP"
		      " receiver is not up", sys_state_pmsc(dw));
	goto done;
    }

    /* And the send that follows is taken to IDLE first, so it reaches
     * the medium instead of being dropped into a listening receiver. */
    pthread_mutex_lock(&s->lock);
    tx_before = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after the WAIT4RESP one was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the send after the WAIT4RESP one: its start"
	      " went into a listening receiver";
	goto done;
    }
    pthread_mutex_lock(&s->lock);
    tx_after = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (tx_after == tx_before)
	why = "the send after the WAIT4RESP one never reached the medium";

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_state_beside_completion_single(dw1000_t *dw, struct stub *s)
{
    return frozen(state_beside_completion_single_frozen, dw, s);
}

/* The delayed-receive fallback keeps the state: a receive turn-on time
 * already gone by, without DW1000_RX_IDLE_ON_DELAY_ERROR, falls back to
 * an immediate start (dw1000_rx_start() returning 1); dw->state must
 * say so too. On the old driver it read IDLE with the receiver
 * actually up.
 */
static const char *
step_delayed_rx_fallback_keeps_state(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint64_t    dx;
    int         rc;

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    dx = (dw1000_get_system_time(dw) - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);

    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START);
    if (rc != 1) {
	why = REASON("a late delayed receive without"
		      " DW1000_RX_IDLE_ON_DELAY_ERROR answered %d, not 1",
		      rc);
	goto done;
    }
    if (dw->state != DW1000_STATE_RX) {
	why = REASON("dw->state is %u, not DW1000_STATE_RX (%d)", dw->state,
		      DW1000_STATE_RX);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5)
	why = REASON("PMSC reads %u, not 5 (RX)", sys_state_pmsc(dw));

done:
    dw1000_txrx_off(dw);
    return why;
}

/* A refused delayed start is not wanted: rx_keep_on, and a delayed
 * receive programmed in the past, refused with DW1000_RX_ERR_TOO_LATE
 * under DW1000_RX_IDLE_ON_DELAY_ERROR. On the old driver PMSC read 5
 * (RX) after the next pass, dw->rx_want having been set by the
 * refused call.
 */
static const char *
step_refused_delayed_start_not_wanted(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint64_t    dx;
    int         rc;

    cfgp->rx_keep_on = 1;
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    dx = (dw1000_get_system_time(dw) - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);

    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			      DW1000_RX_IDLE_ON_DELAY_ERROR);
    if (rc != DW1000_RX_ERR_TOO_LATE) {
	why = REASON("a late delayed receive with"
		      " DW1000_RX_IDLE_ON_DELAY_ERROR answered %d, not"
		      " DW1000_RX_ERR_TOO_LATE (%d)", rc,
		      DW1000_RX_ERR_TOO_LATE);
	goto done;
    }
    if (sys_state_pmsc(dw) != 1) {
	why = REASON("PMSC reads %u right after the refusal, not 1 (IDLE)",
		      sys_state_pmsc(dw));
	goto done;
    }

    dw1000_process_events(dw);
    if (sys_state_pmsc(dw) != 1) {
	why = REASON("PMSC reads %u after a pass with nothing pending, not"
		      " 1 (IDLE): the refused start was still wanted",
		      sys_state_pmsc(dw));
	goto done;
    }
    if (dw->rx_want != DW1000_RX_WANT_NONE)
	why = "dw->rx_want is set after a start refused with"
	      " DW1000_RX_ERR_TOO_LATE";

done:
    dw1000_txrx_off(dw);
    cfgp->rx_keep_on = 0;
    return why;
}

/* dw1000_txrx_stop(dw, 0) stops the rx_keep_on policy along with the
 * receiver: a start it made must not come back at the next pass. On
 * the old driver PMSC read 5 (RX) there, dw->rx_want having survived
 * the stop.
 */
static const char *
step_stop_no_flags_stops_policy(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;

    cfgp->rx_keep_on = 1;
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    dw1000_txrx_stop(dw, 0);
    dw1000_process_events(dw);

    if (sys_state_pmsc(dw) != 1) {
	why = REASON("PMSC reads %u after dw1000_txrx_stop(dw, 0), not 1"
		      " (IDLE)", sys_state_pmsc(dw));
	goto done;
    }
    if (dw->rx_want != DW1000_RX_WANT_NONE)
	why = "dw->rx_want is set after dw1000_txrx_stop(dw, 0)";

done:
    cfgp->rx_keep_on = 0;
    return why;
}

/* A raw start into a listening receiver is dropped and found out: the
 * model's rule (a TXSTRT written while the receiver is up is dropped
 * silently) is never reached through dw1000_tx_send(), which idles
 * first, so it is exercised here through the raw path
 * (dw1000_tx_write_frame_data() / dw1000_tx_fctrl() / dw1000_tx_start())
 * with no idle in between.
 *
 * On the frozen clocks the start is looked at 3 ms after it was made and
 * again 3 ms after that, to the tick: suspected, then found out.
 */
static const char *
raw_start_into_listening_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    int         rc;

    cfgp->rx_keep_on = 0;
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = "the receiver is not listening before the raw start";
	goto done;
    }

    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    rc = dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the raw start into a listening receiver answered %d,"
		      " not 0", rc);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u right after the raw start, not 5 (RX):"
		      " the chip did not drop it", sys_state_pmsc(dw));
	goto done;
    }
    if (dw->state != DW1000_STATE_TX) {
	why = REASON("dw->state is %u, not DW1000_STATE_TX (%d): the"
		      " driver does not believe it sent", dw->state,
		      DW1000_STATE_TX);
	goto done;
    }

    if ((why = sightings_advance(3000)) != NULL)
	goto done;
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0 || evt.tx_dropped) {
	why = REASON("the first rx_start over the suspected raw start"
		      " answered %d (dropped: %d): a first sighting records"
		      " the start and drops nothing", rc,
		      (int)evt.tx_dropped);
	goto done;
    }

    if ((why = sightings_advance(3000)) != NULL)
	goto done;
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the second rx_start past the raw start's bound"
		      " answered %d, not 0", rc);
	goto done;
    }
    if (!evt.tx_dropped) {
	why = "the tx_dropped callback was not called for the raw start"
	      " into the listening receiver";
	goto done;
    }
    if (dw->state != DW1000_STATE_RX)
	why = REASON("dw->state is %u, not DW1000_STATE_RX (%d) after the"
		      " raw start was found dropped", dw->state,
		      DW1000_STATE_RX);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_raw_start_into_listening_dropped(dw1000_t *dw, struct stub *s)
{
    return frozen_sighted(raw_start_into_listening_frozen, dw, s);
}

/* A raw start whose TXBOFFS + TFLEN runs past the 1024 octets of
 * TX_BUFFER: the model does not read past the buffer to build a frame,
 * it drops the start, and nothing reaches the medium: on the frozen
 * clock, once the model has settled.
 */
static const char *
raw_start_past_tx_buffer_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    unsigned    before;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_txrx_off(dw);
    if (dw1000_tx_fctrl(dw, FRAME_LEN, 1010, DW1000_TX_IMMEDIATE) != 0) {
	why = "the driver refused a TXBOFFS the field can hold";
	goto done;
    }
    (void)dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
    if ((why = settle()) != NULL)
	goto done;

    pthread_mutex_lock(&s->lock);
    if (s->tx_count != before)
	why = REASON("%u frame(s) reached the medium from a send running"
		     " past TX_BUFFER", s->tx_count - before);
    pthread_mutex_unlock(&s->lock);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_raw_start_past_tx_buffer_dropped(dw1000_t *dw, struct stub *s)
{
    return frozen(raw_start_past_tx_buffer_frozen, dw, s);
}

/* CALSTART starts a pulse generator measurement and the chip clears it
 * when the measurement is done, which _dw1000_pg_measure() relies on:
 * it reads back clear after the start, TMEAS and DIR_CONV as written.
 */
static const char *
step_pg_calstart_self_clears(dw1000_t *dw, struct stub *s)
{
    const uint8_t ctrl = DW1000_FLG_TC_PG_CTRL_DIR_CONV |
			 DW1000_MSK_TC_PG_CTRL_TMEAS;
    uint8_t       got;

    (void)s;
    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL, ctrl);
    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL,
		       ctrl | DW1000_FLG_TC_PG_CTRL_CALSTART);
    got = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL);
    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL, 0);

    if (got != ctrl)
	return REASON("TC_PG_CTRL reads 0x%02x after the start, want 0x%02x"
		      " (CALSTART self-cleared)", got, ctrl);
    return NULL;
}

/* A host read that starts inside one access segment of a register and
 * runs on into the next, EXT_SYNC (EC_CTRL read-write, then EC_RXTC and
 * EC_GOLP read-only): the two EC_CTRL octets it covers, then EC_RXTC
 * (still zero), and nothing past the six octets asked for.
 */
static const char *
step_reg_read_crosses_segment(dw1000_t *dw, struct stub *s)
{
    static const uint8_t ctrl[4] = { 0xA1, 0xB2, 0xC3, 0xD4 };
    static const uint8_t want[6] = { 0xC3, 0xD4, 0, 0, 0, 0 };
    uint8_t              buf[10];
    uint8_t              guard[4];

    (void)s;
    memset(buf, 0xEE, sizeof buf);
    memset(guard, 0xEE, sizeof guard);
    _dw1000_reg_write(dw, DW1000_REG_EXT_SYNC, DW1000_OFF_EC_CTRL,
		      (uint8_t *)(uintptr_t)ctrl, sizeof ctrl);
    _dw1000_reg_read(dw, DW1000_REG_EXT_SYNC, 2, buf, sizeof want);
    _dw1000_reg_write(dw, DW1000_REG_EXT_SYNC, DW1000_OFF_EC_CTRL,
		      (uint8_t[4]){ 0 }, 4);

    if (memcmp(buf, want, sizeof want) != 0)
	return REASON("a read of EXT_SYNC at 2 for 6 gives %02x %02x %02x"
		      " %02x %02x %02x", buf[0], buf[1], buf[2], buf[3],
		      buf[4], buf[5]);
    if (memcmp(buf + sizeof want, guard, sizeof guard) != 0)
	return REASON("a read of EXT_SYNC at 2 for 6 wrote past the six"
		      " octets");
    return NULL;
}

/* An extended send the driver refuses on its tx_mode alone: answered
 * with want, the caller's frame left as it was, and nothing handed to
 * the chip to send. NULL when all three hold.
 */
static const char *
embed_refused(dw1000_t *dw, struct stub *s, int mode, int want,
	      const char *what)
{
    uint8_t  frame[PAYLOAD_LEN], untouched[PAYLOAD_LEN];
    unsigned before, after;
    int      rc;

    memcpy(frame,     payload, PAYLOAD_LEN);
    memcpy(untouched, payload, PAYLOAD_LEN);

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				 (size_t)4, (uint32_t)MSEC(5));
    if (rc != want) {
	/* An accepted send is let complete, so the next step starts
	 * with the transmitter free.
	 */
	if (rc == 0)
	    (void)wait_irq(dw, IRQ_TIMEOUT_MS);
	return REASON("%s answered %d, not %d", what, rc, want);
    }
    if (memcmp(frame, untouched, PAYLOAD_LEN) != 0)
	return REASON("%s was refused but wrote into the caller's frame",
		      what);

    /* A start issued under the refusal has not gone out yet, its time
     * being ahead, so the count below cannot see it: the driver's own
     * record of a send in flight can. It is cancelled before the step
     * reports, so the next step starts with the transmitter free.
     */
    if (dw1000_tx_is_pending(dw)) {
	dw1000_txrx_off(dw);
	dw1000_process_events(dw);
	return REASON("%s was refused but left a send pending", what);
    }

    pthread_mutex_lock(&s->lock);
    after = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (after != before)
	return REASON("%s was refused but %u frame(s) went out", what,
		      after - before);
    return NULL;
}

/* Embedding over DW1000_TX_NO_AUTO_CRC is refused.
 *
 * With NO_AUTO_CRC the caller supplies the FCS, computed over the frame
 * it wrote; the embedded timestamp then rewrites bytes that FCS covers,
 * and the frame goes out with an FCS no receiver accepts.
 */
static const char *
step_embed_no_auto_crc_refused(dw1000_t *dw, struct stub *s)
{
    const int mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP               |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT         |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
		     DW1000_TX_DELAYED_DELAY | DW1000_TX_NO_AUTO_CRC;

    return embed_refused(dw, s, mode, DW1000_TX_ERR_MODE,
			 "an embedded timestamp with NO_AUTO_CRC");
}

/* An embedded send with no byte order is refused, not asserted.
 *
 * The mode comes from the caller, so it is validated with a return:
 * on a port where DW1000_ASSERT is assert() an assertion on it aborts
 * the host instead of answering DW1000_TX_ERR_MODE.
 */
static const char *
step_embed_no_byte_order_refused(dw1000_t *dw, struct stub *s)
{
    const int mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP       |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
		     DW1000_TX_DELAYED_DELAY;

    return embed_refused(dw, s, mode, DW1000_TX_ERR_MODE,
			 "an embedded timestamp with no byte order");
}

/* A frame the chip cannot carry is refused, not truncated.
 *
 * Underneath the send functions the length comes from the caller's own
 * payload, and the automatic CRC is added to it before the ceiling
 * applies: a payload one byte past the limit less the CRC is a frame
 * one byte over the limit, and the send answers DW1000_TX_ERR_FRAME_SIZE with
 * nothing transmitted. dw1000_tx_fctrl() refuses such a length on its
 * own (step_tx_fctrl_refuses_too_long); the send checks the payload
 * before the CRC is added as well, so that an add that wraps cannot
 * hand it a short frame.
 */
static const char *
step_tx_frame_too_long(dw1000_t *dw, struct stub *s)
{
    const size_t max = dw1000_tx_get_frame_maxsize(dw);
    uint8_t      big[DW1000_FRAME_MAXSIZE];
    unsigned     before, after;

    memset(big, 0x5A, sizeof(big));

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    /* One byte of payload too many: with the CRC it is one over the
     * ceiling. This is the case that used to go out truncated.
     */
    int rc = dw1000_tx_send(dw, big, max - DW1000_CRC_LENGTH + 1,
			    DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("a %zu byte payload, one over the %zu byte ceiling"
		      " once the CRC is added, answered %d and not"
		      " DW1000_TX_ERR_FRAME_SIZE (%d)",
		      max - DW1000_CRC_LENGTH + 1, max, rc,
		      DW1000_TX_ERR_FRAME_SIZE);

    /* And refused means nothing was sent. */
    pthread_mutex_lock(&s->lock);
    after = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (after != before)
	return "the refused frame went out anyway";

    /* Exactly the ceiling, CRC included, is still accepted: the check
     * must not cost a byte of the usable frame.
     */
    evt_reset();
    if (dw1000_tx_send(dw, big, max - DW1000_CRC_LENGTH,
		       DW1000_TX_IMMEDIATE) != 0)
	return REASON("a %zu byte payload, exactly the ceiling once the"
		      " CRC is added, was refused",
		      max - DW1000_CRC_LENGTH);
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the largest legal frame did not complete";

    /* Without the automatic CRC the whole frame is the caller's, so the
     * same payload that was refused above is legal here.
     */
    evt_reset();
    if (dw1000_tx_send(dw, big, max,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0)
	return REASON("a %zu byte payload with DW1000_TX_NO_AUTO_CRC was"
		      " refused, though nothing is added to it", max);
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the largest legal uncrc'd frame did not complete";

    /* Leave a frame the medium can replay. The stub holds the last one
     * transmitted, and step_rx_frame_beats_timeout() turns delivery on
     * to get it back; the DW1000_TX_NO_AUTO_CRC frame just sent carries
     * filler where its FCS should be, so the model would reject it on
     * receive and that step would wait for a frame that never comes.
     * Send the ordinary payload last, as the other transmit steps
     * happen to leave behind.
     */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the closing frame was refused";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the closing frame did not complete";

    return NULL;
}

/* Payload lengths that wrap a size_t: one whose CRC would bring it to 0,
 * and two segments whose sum is a short frame. Both are refused, and
 * nothing reaches the medium. With double buffering the first may be
 * refused for Errata RX-1 instead, a frame standing unread: either is a
 * refusal. On the frozen clock nothing has reached the medium once the
 * model has settled. */
static const char *
tx_frame_length_wraps_frozen(dw1000_t *dw, struct stub *s)
{
    static uint8_t big[1024];   /* what the chip's buffer write reads */
    struct iovec   iov[2]  = {
	{ .iov_base = big, .iov_len = 200 },
	{ .iov_base = big, .iov_len = SIZE_MAX - 150 },
    };
    unsigned       before, after;
    int            rc;
    const char    *why;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    rc = dw1000_tx_send(dw, big, SIZE_MAX - 1, DW1000_TX_IMMEDIATE);
    if ((rc != DW1000_TX_ERR_FRAME_SIZE) && (rc != DW1000_TX_ERR_BUFFER_HELD))
	return REASON("a SIZE_MAX - 1 byte payload answered %d, not"
		      " DW1000_TX_ERR_FRAME_SIZE", rc);
    rc = dw1000_tx_sendv(dw, iov, 2, DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("segments of 200 and SIZE_MAX - 150 bytes answered"
		      " %d, not DW1000_TX_ERR_FRAME_SIZE", rc);

    if ((why = settle()) != NULL)
	return why;
    pthread_mutex_lock(&s->lock);
    after = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (after != before)
	return REASON("%u refused frame(s) went out anyway", after - before);
    return NULL;
}

static const char *
step_tx_frame_length_wraps(dw1000_t *dw, struct stub *s)
{
    return frozen(tx_frame_length_wraps_frozen, dw, s);
}

/* The driver's macros at the edges of their arguments: a field set over
 * one already there, a 32-bit time rounded up past 2^32, and spans, in
 * microseconds and in milliseconds, whose product with the clock passes
 * 2^64. */
static const char *
step_macro_edges(void)
{
    uint32_t       v = UINT32_MAX;
    const uint32_t t = 0xffffff01u;

    DW1000_SET_VAL(v, RX_FINFO_RXFLE_RXFLEN, 5u);
    if ((DW1000_GET_VAL(v, RX_FINFO_RXFLE_RXFLEN) != 5u) ||
	((v | DW1000_MSK_RX_FINFO_RXFLE_RXFLEN) != UINT32_MAX))
	return REASON("a field of all ones set to 5 reads %#" PRIx32, v);
    if (DW1000_CLOCK_ROUNDUP(t) != UINT64_C(0x100000000))
	return REASON("0xffffff01 rounds up to %#" PRIx64 ", not 0x100000000",
		      (uint64_t)DW1000_CLOCK_ROUNDUP(t));
    if ((DW1000_USEC_TO_CLOCK(UINT64_C(300000000)) !=
	 UINT64_C(19169280000000)) ||
	(DW1000_USEC_TO_CLOCK(UINT64_C(300000001)) !=
	 UINT64_C(19169280063898)) ||
	(DW1000_USEC_TO_CLOCK(1) != 63898u))
	return REASON("300 s, 300 s and 1 us, and 1 us are %" PRIu64 ", %"
		      PRIu64 " and %" PRIu64 " ticks, not 19169280000000,"
		      " 19169280063898 and 63898",
		      (uint64_t)DW1000_USEC_TO_CLOCK(UINT64_C(300000000)),
		      (uint64_t)DW1000_USEC_TO_CLOCK(UINT64_C(300000001)),
		      (uint64_t)DW1000_USEC_TO_CLOCK(1));
    if ((DW1000_MSEC_TO_CLOCK(UINT64_C(300000000)) !=
	 UINT64_C(19169280000000000)) ||
	(DW1000_MSEC_TO_CLOCK(UINT64_C(300000001)) !=
	 UINT64_C(19169280063897600)) ||
	(DW1000_MSEC_TO_CLOCK(1) != 63897600u))
	return REASON("3e8 ms, 3e8 ms and 1 ms, and 1 ms are %" PRIu64 ", %"
		      PRIu64 " and %" PRIu64 " ticks, not 19169280000000000,"
		      " 19169280063897600 and 63897600",
		      (uint64_t)DW1000_MSEC_TO_CLOCK(UINT64_C(300000000)),
		      (uint64_t)DW1000_MSEC_TO_CLOCK(UINT64_C(300000001)),
		      (uint64_t)DW1000_MSEC_TO_CLOCK(1));
    return NULL;
}

/* The embedded transmit timestamp, and the frame it has to fit in.
 *
 * DW1000_TX_DELAYED_EMBED_TIMESTAMP writes the programmed send time into
 * the frame at the caller's offset, into the chip's transmit buffer and
 * into the caller's own copy alike, so that the host knows when the
 * frame leaves without waiting for the completion. Two halves are
 * asserted here: the value really is the one TX_STAMP reports
 * afterwards, and an offset leaving no room for it is refused instead of
 * written past the end of the frame.
 *
 * The refusal is the half that was missing.
 * dw1000_tx_write_frame_data() clamps to the 1024 byte transmit buffer,
 * not to the frame length already in TX_FCTRL, so bytes past the end
 * were written where nothing transmits them; _dw1000_iovec_write()
 * dropped the very same bytes from the caller's copy, so a host checking
 * its copy against TX_STAMP agreed with the truncation; and the send
 * returned 0. A frame went out carrying a partial timestamp and nothing
 * anywhere said so.
 */
static const char *
step_tx_embed_timestamp(dw1000_t *dw, struct stub *s)
{
    const uint32_t lead = MSEC(5);
    const int      mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_DELAY;
    uint8_t   frame[PAYLOAD_LEN], untouched[PAYLOAD_LEN];
    unsigned  before, after;
    uint64_t  embedded = 0, stamp;
    int       rc;

    memcpy(frame,     payload, PAYLOAD_LEN);
    memcpy(untouched, payload, PAYLOAD_LEN);

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    /* Five bytes asked for two bytes from the end: three of them have
     * nowhere to go.
     */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				 (size_t)(PAYLOAD_LEN - 2), lead);
    if (rc != DW1000_TX_ERR_TIMESTAMP)
	return REASON("a 5 byte timestamp 2 bytes from the end of the"
		      " frame answered %d, not DW1000_TX_ERR_TIMESTAMP (%d)",
		      rc, DW1000_TX_ERR_TIMESTAMP);
    if (memcmp(frame, untouched, PAYLOAD_LEN) != 0)
	return "the refused send wrote into the caller's frame anyway";

    /* And one that starts past the end entirely. */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				 (size_t)(PAYLOAD_LEN + 4), lead);
    if (rc == 0)
	return "a timestamp offset past the end of the frame was accepted";
    if (memcmp(frame, untouched, PAYLOAD_LEN) != 0)
	return "the refused send wrote into the caller's frame anyway";

    /* Refused means refused: nothing was handed to the chip to send. */
    pthread_mutex_lock(&s->lock);
    after = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (after != before)
	return REASON("%u frame(s) went out for the two refused sends",
		      after - before);

    /* An offset that fits. DW1000_TX_DELAYED_START is deliberately not
     * passed: the extended send sets it itself for an embedded
     * timestamp, since the value embedded is a programmed time.
     */
    evt_reset();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				 (size_t)4, lead);
    if (rc != 0)
	return REASON("a 5 byte timestamp at offset 4 of a %d byte frame"
		      " was refused (%d)", PAYLOAD_LEN, rc);

    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the embedded-timestamp send";
    if (!evt.tx_done)
	return "the tx_done callback was not called";

    /* It landed in its five bytes and nowhere else... */
    if ((memcmp(frame, untouched, 4) != 0) ||
	(memcmp(frame + 9, untouched + 9, PAYLOAD_LEN - 9) != 0))
	return "the embedded timestamp landed outside its five bytes";

    for (int i = 4 ; i >= 0 ; i--)
	embedded = (embedded << 8) | frame[4 + i];

    /* ...and it is the time the frame actually left, antenna delay
     * included, which is what the caller is promised it can rely on
     * without waiting for the completion.
     */
    stamp = dw1000_tx_get_rmarker_time(dw);
    if (embedded != stamp)
	return REASON("the frame carries 0x%010" PRIx64 " but TX_STAMP"
		      " reports 0x%010" PRIx64, embedded, stamp);

    return NULL;
}

/* The lead statistics on samples chosen so that every figure is known:
 * 1..100 out of order, nearest-rank percentiles. Then the edges: one
 * sample, and none, which reports no trial and zeroes.
 */
static const char *
step_tx_lead_stats(dw1000_t *dw, struct stub *s)
{
    uint32_t         samples[256];
    dw1000_tx_lead_t lead;

    (void)dw;
    (void)s;

    /* 1..100, scattered: 37 is coprime with 100, so i * 37 mod 100
     * visits every residue once. */
    for (uint32_t i = 0 ; i < 100 ; i++)
	samples[i] = ((i * 37) % 100) + 1;

    memset(&lead, 0, sizeof(lead));
    lead.airtime = 4242;
    dw1000_tx_lead_stats(samples, 100, &lead);
    if ((lead.trials != 100) || (lead.host_min != 1) ||
	(lead.host_p50 != 50) || (lead.host_p99 != 99) ||
	(lead.host_max != 100))
	return REASON("1..100 gave n %zu min %" PRIu32 " p50 %" PRIu32
		      " p99 %" PRIu32 " max %" PRIu32 ", want 100 1 50 99"
		      " 100", lead.trials, lead.host_min, lead.host_p50,
		      lead.host_p99, lead.host_max);
    if (lead.airtime != 4242)
	return "the summary wrote the airtime, which is not its to write";
    for (size_t i = 1 ; i < 100 ; i++)
	if (samples[i - 1] > samples[i])
	    return REASON("samples not left sorted at index %zu", i);

    /* At 256 the 99th percentile is rank 254, not the maximum. */
    for (uint32_t i = 0 ; i < 256 ; i++)
	samples[i] = 256 - i;
    dw1000_tx_lead_stats(samples, 256, &lead);
    if ((lead.host_p50 != 128) || (lead.host_p99 != 254) ||
	(lead.host_max != 256))
	return REASON("1..256 gave p50 %" PRIu32 " p99 %" PRIu32 " max %"
		      PRIu32 ", want 128 254 256", lead.host_p50,
		      lead.host_p99, lead.host_max);

    samples[0] = 4242;
    dw1000_tx_lead_stats(samples, 1, &lead);
    if ((lead.trials != 1) || (lead.host_min != 4242) ||
	(lead.host_p50 != 4242) || (lead.host_p99 != 4242) ||
	(lead.host_max != 4242))
	return "one sample is not every figure";

    memset(&lead, 0x5a, sizeof(lead));
    dw1000_tx_lead_stats(samples, 0, &lead);
    if ((lead.trials != 0) || (lead.host_min != 0) ||
	(lead.host_p50 != 0) || (lead.host_p99 != 0) ||
	(lead.host_max != 0))
	return "no sample is not no trial and four zeroes";

    return NULL;
}

#if DW1000_WITH_PROFILING
/* The latency histogram against the late counters: one sample per
 * first attempt, the buckets and the overflow adding up to the samples,
 * the extremes in order and each in a bucket that holds a sample; with
 * no sample, min UINT32_MAX and max 0. NULL when all of that holds.
 */
static const char *
latency_agrees(dw1000_t *dw)
{
    dw1000_tx_late_counters_t c;
    dw1000_tx_latency_t       l;
    uint64_t                  sum;

    dw1000_tx_get_late_counters(dw, &c);
    dw1000_tx_get_latency(dw, &l);
    if (l.samples != c.sends)
	return REASON("latency: %" PRIu32 " samples for %" PRIu32 " sends",
		      l.samples, c.sends);
    sum = l.overflow;
    for (size_t i = 0 ; i < DW1000_TX_LATENCY_BUCKETS ; i++)
	sum += l.bucket[i];
    if (sum != l.samples)
	return REASON("latency: buckets and overflow hold %" PRIu64
		      ", %" PRIu32 " samples", sum, l.samples);
    if (l.samples == 0)
	return ((l.min == UINT32_MAX) && (l.max == 0)) ? NULL
	    : REASON("latency: no sample, yet min %" PRIu32 " max %" PRIu32,
		     l.min, l.max);
    if (l.min > l.max)
	return REASON("latency: min %" PRIu32 " above max %" PRIu32,
		      l.min, l.max);
    const uint32_t ends[2] = { l.min, l.max };
    for (size_t k = 0 ; k < 2 ; k++) {
	const uint32_t b = ends[k] >> DW1000_TX_LATENCY_SHIFT;
	if ((b < DW1000_TX_LATENCY_BUCKETS) ? (l.bucket[b] == 0)
					    : (l.overflow == 0))
	    return REASON("latency: %" PRIu32 " ticks falls in an empty"
			  " bucket", ends[k]);
    }

#if DW1000_WITH_PROFILING_TXSTRT
    /* The histogram to the read after the TXSTRT write: one sample for
     * each of the full one's, each no larger than its own. */
    dw1000_tx_latency_t t;

    dw1000_tx_get_latency_to_txstrt(dw, &t);
    if (t.samples != l.samples)
	return REASON("to TXSTRT: %" PRIu32 " samples for %" PRIu32,
		      t.samples, l.samples);
    if ((t.min > l.min) || (t.max > l.max))
	return REASON("to TXSTRT: min %" PRIu32 " max %" PRIu32 " above"
		      " the full sample's %" PRIu32 " %" PRIu32,
		      t.min, t.max, l.min, l.max);
    uint64_t cum_t = 0, cum_l = 0;
    for (size_t i = 0 ; i < DW1000_TX_LATENCY_BUCKETS ; i++) {
	cum_t += t.bucket[i];
	cum_l += l.bucket[i];
	if (cum_t < cum_l)
	    return REASON("to TXSTRT: %" PRIu64 " samples up to bucket %zu,"
			  " the full sample's %" PRIu64, cum_t, i, cum_l);
    }
    if (t.overflow > l.overflow)
	return "to TXSTRT: more samples past the last bucket than the full"
	       " sample's";
#endif
    return NULL;
}
#endif

/* After a measurement refused as too late: a trial held up past its
 * RMARKER may have reached the medium before its TRXOFF, so the run is
 * let settle past it, the transmit flags it may have left are cleared,
 * and *before, the medium's count the trials are judged against, is
 * taken again. */
static void
lead_run_settle(dw1000_t *dw, struct stub *s, unsigned *before)
{
    usleep((DW1000_TX_LEAD_TRIAL_GUARD_US + 20000) +
	   (unsigned)(DW1000_CLOCK_TO_USEC(dw1000_tx_get_preamble_airtime(dw))));
    dw1000_txrx_off(dw);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_FLG_SYS_STATUS_TXFRB |
			DW1000_FLG_SYS_STATUS_TXPRS |
			DW1000_FLG_SYS_STATUS_TXPHS |
			DW1000_FLG_SYS_STATUS_TXFRS);
    evt_reset();
    pthread_mutex_lock(&s->lock);
    *before = s->tx_count;
    pthread_mutex_unlock(&s->lock);
}

/* One measurement of 50 trials in @p mode, judged on its own outputs:
 * the samples and the summary are seeded with values no measurement
 * leaves, so a run that writes nothing cannot pass on an earlier one's.
 * Every sample inside the guard, sorted, and the summary theirs. A
 * measurement refused as too late is a host held up past a trial's
 * guard, not a reading of the driver, and is made once more. */
static const char *
lead_run_checked(dw1000_t *dw, struct stub *s, unsigned *before, int mode,
		 const char *what, dw1000_tx_lead_t *lead)
{
    const uint32_t guard = (uint32_t)USEC(DW1000_TX_LEAD_TRIAL_GUARD_US);
    uint32_t       samples[50];
    int            rc;

    for (int attempt = 0 ; ; attempt++) {
	for (size_t i = 0 ; i < 50 ; i++)
	    samples[i] = UINT32_MAX;
	memset(lead, 0xff, sizeof(*lead));
	rc = dw1000_tx_measure_lead(dw, samples, 50, mode, lead);
	if ((rc != DW1000_TX_ERR_TOO_LATE) || (attempt > 0))
	    break;
	lead_run_settle(dw, s, before);
    }
    if (rc != 0)
	return REASON("%s: 50 trials failed (%d)", what, rc);
    if (lead->trials != 50)
	return REASON("%s: %zu trials reported, not 50", what, lead->trials);
    for (size_t i = 0 ; i < 50 ; i++)
	if ((samples[i] == 0) || (samples[i] >= guard) ||
	    ((i > 0) && (samples[i - 1] > samples[i])))
	    return REASON("%s: sample %zu is %" PRIu32 ": not sorted, or not"
			  " inside the guard", what, i, samples[i]);
    if ((samples[0] != lead->host_min) || (samples[49] != lead->host_max))
	return REASON("%s: the summary is not that of the samples handed"
		      " back", what);
    return NULL;
}

/* The lead measurement: trials of the delayed embedded-timestamp send,
 * each stopped before its preamble. Nothing may reach the medium, not
 * even after the time the last trial was programmed for has gone by;
 * the chip must be back in IDLE with no send pending; the trials are
 * not counted as sends; and the samples are left in the caller's array,
 * sorted, each within the guard. Both timestamp encodings in turn, the
 * start of a sample being decoded from the stamp.
 */
static const char *
step_tx_lead_measure(dw1000_t *dw, struct stub *s)
{
    const int        mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
			    DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN;
    const uint32_t   guard = (uint32_t)USEC(DW1000_TX_LEAD_TRIAL_GUARD_US);
    uint32_t         samples[1];
    dw1000_tx_lead_t lead;
    dw1000_tx_late_counters_t before_late, after_late;
#if DW1000_WITH_PROFILING
    dw1000_tx_latency_t before_lat, after_lat;
#endif
    unsigned         before, after;
    int              rc;

    evt_reset();
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    dw1000_tx_get_late_counters(dw, &before_late);
#if DW1000_WITH_PROFILING
    dw1000_tx_get_latency(dw, &before_lat);
#endif

    /* No trial, or no room for one, is refused before the chip is
     * touched, rather than a lead of the airtime and the allowance
     * reported as measured. */
    if ((rc = dw1000_tx_measure_lead(dw, samples, 0, mode, &lead)) !=
	DW1000_TX_ERR_LEAD)
	return REASON("0 trials answered %d, not DW1000_TX_ERR_LEAD", rc);
    if ((rc = dw1000_tx_measure_lead(dw, NULL, 50, mode, &lead)) !=
	DW1000_TX_ERR_LEAD)
	return REASON("no sample buffer answered %d, not DW1000_TX_ERR_LEAD",
		      rc);

    /* The other encoding, 64 bits little endian, then the step's own;
     * each run judged on what it wrote itself. */
    {
	const char *why;

	if ((why = lead_run_checked(dw, s, &before,
			DW1000_TX_DELAYED_EMBED_TIMESTAMP_64BIT |
			DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN,
			"64 bit little endian", &lead)) != NULL)
	    return why;
	if ((why = lead_run_checked(dw, s, &before, mode,
				     "40 bit big endian", &lead)) != NULL)
	    return why;
    }

    /* The chip right after: idle, nothing armed, nothing pending. */
    if (sys_state_pmsc(dw) != 1)
	return REASON("PMSC_STATE %u after the trials, not 1 (IDLE)",
		      sys_state_pmsc(dw));
    if (_dw1000_tx_pending(dw))
	return "the driver still has a send pending after the trials";

    /* Past where the last trial's RMARKER would have been, with room. */
    usleep((DW1000_TX_LEAD_TRIAL_GUARD_US + 20000) +
	   (unsigned)(DW1000_CLOCK_TO_USEC(lead.airtime)));
    pthread_mutex_lock(&s->lock);
    after = s->tx_count;
    pthread_mutex_unlock(&s->lock);
    if (after != before)
	return REASON("%u frame(s) reached the medium during the trials",
		      after - before);
    if (line_state(NULL) || evt.tx_done)
	return "the trials raised an interrupt or a completion";

    if (lead.airtime != dw1000_tx_get_preamble_airtime(dw))
	return REASON("airtime %" PRIu32 ", the driver says %" PRIu32,
		      lead.airtime, dw1000_tx_get_preamble_airtime(dw));
    if (lead.trials != 50)
	return REASON("%zu trials reported, 50 run", lead.trials);
    if ((lead.host_min == 0) || (lead.host_min > lead.host_p50) ||
	(lead.host_p50 > lead.host_p99) || (lead.host_p99 > lead.host_max))
	return REASON("host term out of order: min %" PRIu32 " p50 %"
		      PRIu32 " p99 %" PRIu32 " max %" PRIu32,
		      lead.host_min, lead.host_p50, lead.host_p99,
		      lead.host_max);
    if (lead.host_max >= guard)
	return REASON("host term max %" PRIu32 " not inside the guard",
		      lead.host_max);

    /* And the lead they add up to. */
    const uint32_t allowance = (uint32_t)(((uint64_t)DW1000_TX_LEAD_ALLOWANCE_US
					   * DW1000_TIME_CLOCK_HZ) / 1000000);
    if ((lead.source != DW1000_TX_LEAD_MEASURED) ||
	(lead.allowance != allowance) ||
	(lead.lead != lead.airtime + lead.host_p99 + allowance) ||
	(lead.retry != dw1000_tx_retry_lead(lead.lead)))
	return REASON("source %d, allowance %" PRIu32 " lead %" PRIu32
		      " retry %" PRIu32 ": not measured, airtime plus p99"
		      " plus %" PRIu32 ", and one and a half times that",
		      (int)lead.source, lead.allowance, lead.lead, lead.retry,
		      allowance);
    if (dw1000_tx_lead_check(dw, &lead) != 0)
	return "the measured lead is refused by the check";

    dw1000_tx_get_late_counters(dw, &after_late);
    if (memcmp(&before_late, &after_late, sizeof(after_late)) != 0)
	return "the trials were counted as sends";
#if DW1000_WITH_PROFILING
    dw1000_tx_get_latency(dw, &after_lat);
    if (memcmp(&before_lat, &after_lat, sizeof(after_lat)) != 0)
	return "the trials were sampled for latency";
#endif

    return NULL;
}

/* A whole frame's airtime, at each bit rate, against figures worked out
 * by hand from the chip counts, the preamble included: 128 ticks a
 * chip; the preamble 128 symbols of 508 chips at 64 MHz PRF, and the
 * SFD 8 more (64 at 110 kbps); the header 21 bits of 512 chips (4096 at
 * 110 kbps), the data 64, 512 or 4096 chips a bit, and 48 parity bits
 * for each block of up to 330 data bits. A 10 octet frame is 80 bits,
 * one block, 128 coded; 42 octets are 336 bits, two blocks; 165 octets
 * are 1320 bits, exactly four, where a count that adds a block for a
 * full one would give five. A long frame at 110 kbps is past what 32
 * bits of ticks hold, and is reported whole: 1023 octets are 8184 bits,
 * 25 blocks, 9384 coded, more than 2^32 ticks of data alone. The radio
 * is configured at each bit rate, so the preamble airtime the driver
 * keeps from the configuration moves with it, and is put back after.
 */
#define AIR_PRE(sfd)    (((128 + (sfd)) * 508) * 128ull)

static const char *
step_tx_frame_airtime(dw1000_t *dw, struct stub *s)
{
    static const struct {
	uint8_t  bitrate;
	size_t   length;
	uint64_t ticks;         /* the whole frame, preamble and SFD too */
    } cases[] = {
	{ DW1000_BITRATE_6800KBPS,   10,
	  AIR_PRE(8)  + (21 *  512 +  128 *   64) * 128ull },
	{ DW1000_BITRATE_6800KBPS,   42,
	  AIR_PRE(8)  + (21 *  512 +  432 *   64) * 128ull },
	{ DW1000_BITRATE_6800KBPS,  165,
	  AIR_PRE(8)  + (21 *  512 + 1512 *   64) * 128ull },
	{ DW1000_BITRATE_850KBPS,    10,
	  AIR_PRE(8)  + (21 *  512 +  128 *  512) * 128ull },
	{ DW1000_BITRATE_110KBPS,    10,
	  AIR_PRE(64) + (21 * 4096 +  128 * 4096) * 128ull },
	{ DW1000_BITRATE_110KBPS, 1023,
	  AIR_PRE(64) + (21 * 4096 + 9384 * 4096) * 128ull },
    };
    struct dw1000_radio r   = radio;
    const char         *why = NULL;

    (void)s;
    for (size_t i = 0 ; i < sizeof(cases) / sizeof(cases[0]) ; i++) {
	r.bitrate = cases[i].bitrate;
	if (dw1000_configure(dw, &r) != 0) {
	    why = REASON("bit rate %u refused by dw1000_configure",
			 cases[i].bitrate);
	    goto out;
	}
	const uint64_t got = dw1000_tx_get_frame_airtime(dw, cases[i].length);
	if (got != cases[i].ticks) {
	    why = REASON("bit rate %u, %zu octets: %" PRIu64 " ticks, want %"
			 PRIu64, cases[i].bitrate, cases[i].length, got,
			 cases[i].ticks);
	    goto out;
	}
    }

out:
    if ((dw1000_configure(dw, &radio) != 0) && (why == NULL))
	why = "the step's radio refused by dw1000_configure on the way out";
    return why;
}

#define LEAD_US(us)  ((uint32_t)((DW1000_TIME_CLOCK_HZ * (us)) / 1000000))

/* A lead given by hand, and the two lines that report a lead, byte for
 * byte: the bytes every stack prints. The airtime is the step's to set,
 * 100 us, and is put back after; the ticks of a whole number of
 * microseconds are truncated, 63 897.6 to the microsecond. A fixed
 * lead's retry follows the driver's rule, is off, or is given, not
 * below the lead; a lead not above the airtime is refused, and so is a
 * value past what 32 bits of ticks hold. The check reads the radio as it
 * is when asked, and a refused lead leaves the default as it was.
 */
static const char *
step_tx_lead_fixed(dw1000_t *dw, struct stub *s)
{
    const uint32_t   ton = dw->tx_ton;
    const uint32_t   delay = dw->tx_delay, retry = dw->tx_retry_delay;
    dw1000_tx_lead_t l = { 0 };
    char             line[160], small[16];
    const char      *why = NULL;
    int              rc;

    (void)s;
    dw->tx_ton = LEAD_US(100);

    if ((rc = dw1000_tx_lead_fixed(dw, 400, DW1000_TX_LEAD_RETRY_DEFAULT,
				   &l)) != 0) {
	why = REASON("400 us, default retry: rc %d", rc);
	goto out;
    }
    if ((l.source != DW1000_TX_LEAD_FIXED) || (l.lead != LEAD_US(400)) ||
	(l.retry != LEAD_US(600)) || (l.airtime != LEAD_US(100)) ||
	(l.trials != 0) || (l.host_p99 != 0) || (l.allowance != 0)) {
	why = REASON("400 us, default retry: source %d lead %" PRIu32
		     " retry %" PRIu32 " airtime %" PRIu32, (int)l.source,
		     l.lead, l.retry, l.airtime);
	goto out;
    }
    dw1000_tx_lead_format_summary(line, sizeof(line), &l);
    if (strcmp(line, "Delayed send lead: fixed, initial 400 us"
	       " (25559040 ticks), retry 600 us (38338560 ticks)") != 0) {
	why = REASON("summary of a fixed lead: '%s'", line);
	goto out;
    }
    if ((rc = dw1000_tx_lead_format_terms(line, sizeof(line), &l)) != 0 ||
	(line[0] != '\0')) {
	why = REASON("terms of a fixed lead: %d, '%s', wanted nothing",
		     rc, line);
	goto out;
    }
    if ((rc = dw1000_tx_lead_set_default(dw, &l)) != 0 ||
	(dw->tx_delay != LEAD_US(400)) ||
	(dw->tx_retry_delay != LEAD_US(600))) {
	why = REASON("set_default: rc %d, default %" PRIu32 "/%" PRIu32,
		     rc, dw->tx_delay, dw->tx_retry_delay);
	goto out;
    }

    if ((rc = dw1000_tx_lead_fixed(dw, 400, DW1000_TX_LEAD_RETRY_OFF,
				   &l)) != 0 || (l.retry != 0)) {
	why = REASON("400 us, retry off: rc %d retry %" PRIu32, rc, l.retry);
	goto out;
    }
    dw1000_tx_lead_format_summary(line, sizeof(line), &l);
    if (strcmp(line, "Delayed send lead: fixed, initial 400 us"
	       " (25559040 ticks), retry off") != 0) {
	why = REASON("summary, retry off: '%s'", line);
	goto out;
    }

    /* A retry equal to the lead is one, below it is not; refused by the
     * check, the lead is still filled. */
    if ((rc = dw1000_tx_lead_fixed(dw, 400, 500, &l)) != 0 ||
	(l.retry != LEAD_US(500))) {
	why = REASON("400/500: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_fixed(dw, 400, 400, &l)) != 0) {
	why = REASON("400/400: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_fixed(dw, 400, 300, &l)) != DW1000_TX_ERR_LEAD ||
	(l.lead != LEAD_US(400)) || (l.retry != LEAD_US(300))) {
	why = REASON("400/300: rc %d, lead %" PRIu32 " retry %" PRIu32
		     ", wanted refused and filled", rc, l.lead, l.retry);
	goto out;
    }

    /* The airtime: a lead must be above it. */
    if ((rc = dw1000_tx_lead_fixed(dw, 100, DW1000_TX_LEAD_RETRY_OFF,
				   &l)) != DW1000_TX_ERR_LEAD) {
	why = REASON("a lead equal to the airtime: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_fixed(dw, 101, DW1000_TX_LEAD_RETRY_OFF,
				   &l)) != 0) {
	why = REASON("a lead just above the airtime: rc %d", rc);
	goto out;
    }

    /* Out of range, and the largest that is not. */
    if ((rc = dw1000_tx_lead_fixed(dw, DW1000_TX_LEAD_MAX_US + 1,
			DW1000_TX_LEAD_RETRY_OFF, &l)) != DW1000_TX_ERR_LEAD ||
	(rc = dw1000_tx_lead_fixed(dw, 400, -2, &l)) != DW1000_TX_ERR_LEAD ||
	(rc = dw1000_tx_lead_fixed(dw, 400,
			(int32_t)DW1000_TX_LEAD_MAX_US + 1, &l))
	!= DW1000_TX_ERR_LEAD) {
	why = REASON("a value out of range accepted: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_fixed(dw, DW1000_TX_LEAD_MAX_US,
				   DW1000_TX_LEAD_RETRY_DEFAULT, &l)) != 0 ||
	(l.lead <= LEAD_US(67000)) || (l.retry != UINT32_MAX)) {
	why = REASON("the longest lead: rc %d lead %" PRIu32 " retry %"
		     PRIu32 ", wanted the retry saturated", rc, l.lead,
		     l.retry);
	goto out;
    }

    /* The radio as it is now: a longer preamble refuses the lead, and
     * the default stays as it was. */
    dw1000_tx_lead_fixed(dw, 400, DW1000_TX_LEAD_RETRY_DEFAULT, &l);
    dw->tx_ton = LEAD_US(500);
    if (dw1000_tx_lead_check(dw, &l) != DW1000_TX_ERR_LEAD) {
	why = "a lead below a longer preamble passed the check";
	goto out;
    }
    dw->tx_delay = dw->tx_retry_delay = 0;
    if ((rc = dw1000_tx_lead_set_default(dw, &l)) != DW1000_TX_ERR_LEAD ||
	(dw->tx_delay != 0)) {
	why = REASON("set_default of a refused lead: rc %d, default %" PRIu32,
		     rc, dw->tx_delay);
	goto out;
    }
    dw->tx_ton = LEAD_US(100);

    /* A measured lead, as dw1000_tx_measure_lead() fills one. */
    l = (dw1000_tx_lead_t){
	.source    = DW1000_TX_LEAD_MEASURED,
	.airtime   = LEAD_US(100),
	.host_min  = LEAD_US(40),
	.host_p50  = LEAD_US(50),
	.host_p99  = LEAD_US(120),
	.host_max  = LEAD_US(200),
	.allowance = LEAD_US(50),
	.lead      = LEAD_US(100) + LEAD_US(120) + LEAD_US(50),
	.retry     = dw1000_tx_retry_lead(LEAD_US(100) + LEAD_US(120) +
					  LEAD_US(50)),
	.trials    = 100,
    };
    if (dw1000_tx_lead_check(dw, &l) != 0) {
	why = "a measured lead refused by the check";
	goto out;
    }
    dw1000_tx_lead_format_terms(line, sizeof(line), &l);
    if (strcmp(line, "Delayed send lead: airtime 100 us, host p50/p99/max"
	       " 50/120/200 us, allowance 50 us, lead 270 us (N=100)") != 0) {
	why = REASON("terms of a measured lead: '%s'", line);
	goto out;
    }
    dw1000_tx_lead_format_summary(line, sizeof(line), &l);
    if (strcmp(line, "Delayed send lead: measured, initial 270 us"
	       " (17252352 ticks), retry 405 us (25878528 ticks)") != 0) {
	why = REASON("summary of a measured lead: '%s'", line);
	goto out;
    }

    /* Truncated as snprintf() truncates, and says how long it was. */
    rc = dw1000_tx_lead_format_summary(small, sizeof(small), &l);
    if ((rc <= (int)sizeof(small)) || (strlen(small) != sizeof(small) - 1))
	why = REASON("truncated: rc %d, %zu characters", rc, strlen(small));

out:
    dw->tx_ton         = ton;
    dw->tx_delay       = delay;
    dw->tx_retry_delay = retry;
    return why;
}

/* A measurement asked for while a send of the host's own is pending is
 * refused as DW1000_TX_ERR_BUSY, and the refusal leaves that send alone:
 * it goes out, completes, and the medium sees its bytes, the timestamp
 * the send embedded in the caller's frame included.
 */
#define BUSY_LEAD_MS    50      /* below the 67 ms 32 bits of ticks hold */

static const char *
step_tx_lead_measure_busy(dw1000_t *dw, struct stub *s)
{
    const int mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
		     DW1000_TX_DELAYED_DELAY;
    uint8_t          frame[PAYLOAD_LEN], seen[DW1000_FRAME_MAXSIZE];
    uint32_t         samples[4];
    dw1000_tx_lead_t lead;
    unsigned         before, after;
    size_t           seenlen;
    int              rc;

    memcpy(frame, payload, PAYLOAD_LEN);
    evt_reset();
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->tx_count;
    pthread_mutex_unlock(&s->lock);

    /* Far enough ahead to be still waiting when the measurement asks,
     * whatever the host's load between the two calls. */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 (uint32_t)MSEC(BUSY_LEAD_MS));
    if (rc != 0)
	return REASON("a %d ms lead was refused (%d)", BUSY_LEAD_MS, rc);

    rc = dw1000_tx_measure_lead(dw, samples, 4,
				DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
				DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN,
				&lead);
    if (rc != DW1000_TX_ERR_BUSY)
	return REASON("a measurement over a pending send answered %d, not"
		      " DW1000_TX_ERR_BUSY", rc);

    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the refused measurement cancelled the pending send";
    pthread_mutex_lock(&s->lock);
    after   = s->tx_count;
    seenlen = s->framelen;
    memcpy(seen, s->frame, seenlen);
    pthread_mutex_unlock(&s->lock);
    if (after != before + 1)
	return REASON("%u frame(s) reached the medium, 1 sent",
		      after - before);
    if ((seenlen != FRAME_LEN) || (memcmp(seen, frame, PAYLOAD_LEN) != 0))
	return REASON("the medium saw %zu bytes, not the %d of the pending"
		      " send's frame and its FCS", seenlen, FRAME_LEN);

    return NULL;
}

#if DW1000_HOST_CLOCK
/* A host held up a whole period of the chip's 40-bit clock during a
 * trial finds the chip's clock back where it was, the trial apparently
 * stopped inside its guard: only the host clock tells it was not. Here
 * every reading of the host clock is one period past the last, and the
 * measurement is refused as too late.
 */
static const char *
step_tx_lead_measure_whole_period(dw1000_t *dw, struct stub *s)
{
    const dw1000_time_t period =
	(((uint64_t)1 << DW1000_TIME_CLOCK_BITS) * 1000000u +
	 (DW1000_TIME_CLOCK_HZ - 1)) / DW1000_TIME_CLOCK_HZ;
    uint32_t            samples[4];
    dw1000_tx_lead_t    lead;
    unsigned            before;
    int                 rc;

    evt_reset();
    now_stride = period;
    rc = dw1000_tx_measure_lead(dw, samples, 4,
				DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
				DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN,
				&lead);
    now_stride = 0;
    now_offset = 0;
    lead_run_settle(dw, s, &before);
    if (rc != DW1000_TX_ERR_TOO_LATE)
	return REASON("trials each held up a whole %" PRIu64 " us period of"
		      " the chip's clock answered %d, not"
		      " DW1000_TX_ERR_TOO_LATE", (uint64_t)period, rc);
    return NULL;
}
#endif

/* The late counters after a send: sends, late first attempts and late
 * retries as the step expects them, and with profiling the latency
 * histogram agreeing. NULL when they do; @p after names the send. */
static const char *
late_counts_are(dw1000_t *dw, const char *after, uint32_t sends,
		uint32_t first, uint32_t retry)
{
    dw1000_tx_late_counters_t c;

    dw1000_tx_get_late_counters(dw, &c);
    if ((c.sends != sends) || (c.late_first != first) ||
	(c.late_retry != retry))
	return REASON("after %s: sends %" PRIu32 " late first %" PRIu32
		      " late retry %" PRIu32 ", want %" PRIu32 " %" PRIu32
		      " %" PRIu32, after, c.sends, c.late_first, c.late_retry,
		      sends, first, retry);
#if DW1000_WITH_PROFILING
    return latency_agrees(dw);
#else
    return NULL;
#endif
}

/* The too-late counters, read after every send. A lead of one tick past
 * the airtime is too late whatever the host, and so is its retry at the
 * same lead; a lead equal to the airtime is refused before the chip and
 * is no send; then a send with room to spare, and one on the default
 * lead. Then a late send with its lead alone, whose retry is derived
 * from that lead and not taken from the default: the airtime the driver
 * checks a lead against is set to one tick for it, so that a 40 us lead
 * and its 60 us retry both pass the check and both fall short of the
 * model's own preamble, too late whatever the host, where the default's
 * retry would have gone out. The reset zeroes the counters. The default
 * and the airtime are put back.
 *
 * The two sends with room to spare have 5 ms of it, and a send call that
 * took that long on the model's clock was held up past its own lead: it
 * may be counted late, rightly. *missed says so, and the attempt is made
 * once more, as tx_delayed_txfrb_interrupt_once() does.
 */

/* Whether a send that began at @p from on the model's clock has taken
 * @p lead or more by now. */
static bool
send_held_up(uint64_t from, uint32_t lead)
{
    return delta(from, dw1000_emulation_clock()) >= (int64_t)lead;
}

static const char *
tx_late_counters_once(dw1000_t *dw, struct stub *s, bool *missed)
{
    const uint32_t short_lead = dw1000_tx_get_preamble_airtime(dw) + 1;
    const uint32_t ton        = dw->tx_ton;
    const uint32_t delay      = dw->tx_delay, retry = dw->tx_retry_delay;
    const uint32_t lead_5ms   = (uint32_t)MSEC(5);
    const int      mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_DELAY;
    uint8_t     frame[PAYLOAD_LEN];
    const char *why = NULL;
    uint64_t    from;
    int         rc;

    *missed = false;
    memcpy(frame, payload, PAYLOAD_LEN);
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    dw1000_tx_reset_late_counters(dw);
    if ((why = late_counts_are(dw, "the reset", 0, 0, 0)) != NULL)
	goto out;

    /* Sampled, and its retry not. */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN,
				 mode | DW1000_TX_DELAYED_RETRY_DELAY,
				 (size_t)4, short_lead, short_lead);
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("a lead one tick past the airtime answered %d, not"
		     " DW1000_TX_ERR_TOO_LATE", rc);
	goto out;
    }
    if ((why = late_counts_are(dw, "a late send and its late retry",
			       1, 1, 1)) != NULL)
	goto out;

    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 dw1000_tx_get_preamble_airtime(dw));
    if (rc != DW1000_TX_ERR_LEAD) {
	why = REASON("a lead equal to the airtime answered %d, not"
		     " DW1000_TX_ERR_LEAD", rc);
	goto out;
    }
    if ((why = late_counts_are(dw, "a lead refused before the chip",
			       1, 1, 1)) != NULL)
	goto out;

    evt_reset();
    from = dw1000_emulation_clock();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 lead_5ms);
    if ((*missed = send_held_up(from, lead_5ms))) {
	if (rc == 0)
	    (void)wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS);
	goto out;
    }
    if (rc != 0) {
	why = REASON("a 5 ms lead was refused (%d)", rc);
	goto out;
    }
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS)) {
	why = "no completion for the 5 ms send";
	goto out;
    }
    if ((why = late_counts_are(dw, "the 5 ms send", 2, 1, 1)) != NULL)
	goto out;

    if (dw1000_tx_set_default_delay(dw, lead_5ms,
				    dw1000_tx_retry_lead(lead_5ms)) != 0) {
	why = "a default of 5 ms and its retry was refused";
	goto out;
    }
    evt_reset();
    from = dw1000_emulation_clock();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN,
				 mode & ~DW1000_TX_DELAYED_DELAY, (size_t)4);
    if ((*missed = send_held_up(from, lead_5ms))) {
	if (rc == 0)
	    (void)wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS);
	goto out;
    }
    if (rc != 0) {
	why = REASON("a send on the 5 ms default lead was refused (%d)", rc);
	goto out;
    }
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS)) {
	why = "no completion for the send on the default lead";
	goto out;
    }
    if ((why = late_counts_are(dw, "the send on the default lead",
			       3, 1, 1)) != NULL)
	goto out;

    evt_reset();
    dw->tx_ton = 1;
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 (uint32_t)USEC(40));
    dw->tx_ton = ton;
    if (rc == 0) {
	wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS);
	why = "a 40 us lead, short of the preamble, went out: its retry"
	      " was not one derived from it";
	goto out;
    }
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("a 40 us lead with its retry derived answered %d, not"
		     " DW1000_TX_ERR_TOO_LATE", rc);
	goto out;
    }
    if ((why = late_counts_are(dw, "a late send and its derived retry",
			       4, 2, 2)) != NULL)
	goto out;

    dw1000_tx_reset_late_counters(dw);
    why = late_counts_are(dw, "the second reset", 0, 0, 0);

out:
    dw->tx_ton         = ton;
    dw->tx_delay       = delay;
    dw->tx_retry_delay = retry;
    return why;
}

static const char *
step_tx_late_counters(dw1000_t *dw, struct stub *s)
{
    bool        missed;
    const char *why = tx_late_counters_once(dw, s, &missed);

    if ((why == NULL) && missed)
	why = tx_late_counters_once(dw, s, &missed);
    if ((why == NULL) && missed)
	why = "a 5 ms send took its whole lead twice: the host was held"
	      " up too long for the step to tell anything";
    return why;
}

#if DW1000_WITH_PROFILING
/* The latency line, byte for byte: every stack prints it and the logs
 * are compared across them. No sample; one sample, whose percentiles
 * are clamped to the exact max; one rank in the overflow, which reads
 * the max; and a hundred samples over three buckets and the overflow,
 * ranks 95 and 99 in different buckets, so that a p95 printed in the
 * place of p99, or the other way, shows. A bucket is 2^18 ticks,
 * 4.103 us, and an edge is rounded up.
 */
static const char *
step_tx_latency_format(void)
{
    static const char *const want[4] = {
	"Delayed send latency: host p50/p95/p99/max -/-/-/- us"
	" (N=0, over 1050 us: 0), sends 0, late first 0, late retry 0",
	"Delayed send latency: host p50/p95/p99/max 1/1/1/1 us"
	" (N=1, over 1050 us: 0), sends 1, late first 0, late retry 0",
	"Delayed send latency: host p50/p95/p99/max 5/2101/2101/2101 us"
	" (N=2, over 1050 us: 1), sends 2, late first 1, late retry 0",
	"Delayed send latency: host p50/p95/p99/max 5/13/21/2101 us"
	" (N=100, over 1050 us: 1), sends 100, late first 3, late retry 1",
    };
    dw1000_tx_latency_t       l[4];
    dw1000_tx_late_counters_t c[4] = {
	{ 0, 0, 0 }, { 1, 0, 0 }, { 2, 1, 0 }, { 100, 3, 1 },
    };
    char line[160];

    memset(l, 0, sizeof(l));
    l[0].min = UINT32_MAX;
    l[1] = (dw1000_tx_latency_t){ .samples = 1, .min = 1000, .max = 1000 };
    l[1].bucket[0] = 1;
    l[2] = (dw1000_tx_latency_t){ .samples = 2, .min = 1000,
				  .max = 1u << 27, .overflow = 1 };
    l[2].bucket[0] = 1;
    l[3] = (dw1000_tx_latency_t){ .samples = 100, .min = 1000,
				  .max = 1u << 27, .overflow = 1 };
    l[3].bucket[0] = 90;
    l[3].bucket[2] = 5;
    l[3].bucket[4] = 4;

    for (size_t i = 0 ; i < 4 ; i++) {
	int n = dw1000_tx_latency_format(line, sizeof(line), &l[i], &c[i]);
	if ((n < 0) || ((size_t)n != strlen(want[i])) ||
	    (strcmp(line, want[i]) != 0))
	    return REASON("case %zu: \"%s\" (%d)", i, line, n);
    }
    /* snprintf semantics: truncated, terminated, the full length told. */
    if ((dw1000_tx_latency_format(line, 10, &l[3], &c[3])
	 != (int)strlen(want[3])) || (strlen(line) != 9))
	return "a short buffer was not truncated the snprintf way";
    return NULL;
}

#if DW1000_WITH_PROFILING_TXSTRT
/* The line to TXSTRT: the first part of the latency line, with "to
 * TXSTRT" for "host" and no late counters, from the same histograms.
 */
static const char *
step_tx_latency_to_txstrt_format(void)
{
    static const char *const want[4] = {
	"Delayed send latency: to TXSTRT p50/p95/p99/max -/-/-/- us"
	" (N=0, over 1050 us: 0)",
	"Delayed send latency: to TXSTRT p50/p95/p99/max 1/1/1/1 us"
	" (N=1, over 1050 us: 0)",
	"Delayed send latency: to TXSTRT p50/p95/p99/max 5/2101/2101/2101 us"
	" (N=2, over 1050 us: 1)",
	"Delayed send latency: to TXSTRT p50/p95/p99/max 5/13/21/2101 us"
	" (N=100, over 1050 us: 1)",
    };
    dw1000_tx_latency_t l[4];
    char                line[160];

    memset(l, 0, sizeof(l));
    l[0].min = UINT32_MAX;
    l[1] = (dw1000_tx_latency_t){ .samples = 1, .min = 1000, .max = 1000 };
    l[1].bucket[0] = 1;
    l[2] = (dw1000_tx_latency_t){ .samples = 2, .min = 1000,
				  .max = 1u << 27, .overflow = 1 };
    l[2].bucket[0] = 1;
    l[3] = (dw1000_tx_latency_t){ .samples = 100, .min = 1000,
				  .max = 1u << 27, .overflow = 1 };
    l[3].bucket[0] = 90;
    l[3].bucket[2] = 5;
    l[3].bucket[4] = 4;

    for (size_t i = 0 ; i < 4 ; i++) {
	int n = dw1000_tx_latency_to_txstrt_format(line, sizeof(line), &l[i]);
	if ((n < 0) || ((size_t)n != strlen(want[i])) ||
	    (strcmp(line, want[i]) != 0))
	    return REASON("case %zu: \"%s\" (%d)", i, line, n);
    }
    if ((dw1000_tx_latency_to_txstrt_format(line, 10, &l[3])
	 != (int)strlen(want[3])) || (strlen(line) != 9))
	return "a short buffer was not truncated the snprintf way";
    return NULL;
}
#endif
#endif

/* A retry of 0 disables the retry: a first attempt the chip found too
 * late is then reported as that, DW1000_TX_ERR_TOO_LATE, and counted as
 * one late first attempt with no retry behind it. DW1000_TX_ERR_LEAD
 * would tell the host to fix a lead that is not what failed. First the
 * default's 0, then the caller's own, under a default whose retry is
 * not 0: there the caller's zero has to win over the retry the lead
 * would otherwise derive, which a disabled default could not show. The
 * counters are read after each send, and the default is put back.
 */
static const char *
step_tx_late_no_retry(dw1000_t *dw, struct stub *s)
{
    const uint32_t short_lead = dw1000_tx_get_preamble_airtime(dw) + 1;
    const uint32_t delay      = dw->tx_delay, retry = dw->tx_retry_delay;
    const uint32_t lead_5ms   = (uint32_t)MSEC(5);
    const int      mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_DELAY;
    uint8_t     frame[PAYLOAD_LEN];
    const char *why = NULL;
    int         rc;

    memcpy(frame, payload, PAYLOAD_LEN);
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    if (dw1000_tx_set_default_delay(dw, 0, 0) != 0) {
	why = "a default with no lead and no retry was refused";
	goto out;
    }
    dw1000_tx_reset_late_counters(dw);

    /* The caller's own lead, no retry of its own: the disabled default
     * retry stands. */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 short_lead);
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("a late first attempt with the retry disabled"
		     " answered %d, not DW1000_TX_ERR_TOO_LATE", rc);
	goto out;
    }
#if DW1000_WITH_PROFILING
    /* Its one sample ends at the read made right after the TRXOFF that
     * cancels it: not after the TX clock release, nor at a read of the
     * sampler's own. It starts at the dating read, which the embedded
     * timestamp gives back to within DX_TIME's rounding: DX_TIME is
     * that read plus the lead, rounded up to 512 ticks. */
    {
	const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
	uint64_t dx = 0;
	dw1000_tx_latency_t l;

	for (unsigned i = 0; i < 5; i++)
	    dx |= (uint64_t)frame[4 + i] << (8 * i);
	dx = (dx - dw->config->tx_antenna_delay) & mask;
	const uint64_t low = (dw->tx_latency_end - dx + short_lead) & mask;

	dw1000_tx_get_latency(dw, &l);
	if ((l.samples != 1) || (l.min != l.max) ||
	    (l.min < low) || (l.min > low + 511)) {
	    why = REASON("a refused attempt sampled n %" PRIu32 " min %"
			 PRIu32 " max %" PRIu32 ", want 1 sample of %"
			 PRIu64 " to %" PRIu64 " ticks, ending after the"
			 " TRXOFF", l.samples, l.min, l.max, low, low + 511);
	    goto out;
	}
    }
#endif
    if ((why = late_counts_are(dw, "a late send, the default's retry off",
			       1, 1, 0)) != NULL)
	goto out;

    /* The same with the retry disabled by the caller, explicitly, over a
     * default that has one. */
    if (dw1000_tx_set_default_delay(dw, lead_5ms,
				    dw1000_tx_retry_lead(lead_5ms)) != 0) {
	why = "a default of 5 ms and its retry was refused";
	goto out;
    }
    evt_reset();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN,
				 mode | DW1000_TX_DELAYED_RETRY_DELAY,
				 (size_t)4, short_lead, (uint32_t)0);
    if (rc == 0) {
	wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS);
	why = "a late first attempt with a retry delay of 0 went out: it"
	      " was retried";
	goto out;
    }
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("a late first attempt with a retry delay of 0"
		     " answered %d, not DW1000_TX_ERR_TOO_LATE", rc);
	goto out;
    }
    if ((why = late_counts_are(dw, "a late send, the caller's retry off",
			       2, 2, 0)) != NULL)
	goto out;

    dw1000_tx_reset_late_counters(dw);

out:
    dw->tx_delay       = delay;
    dw->tx_retry_delay = retry;
    return why;
}

#if DW1000_WITH_PROFILING
/* The histogram saturates as a unit: with the count seeded one short
 * of UINT32_MAX, one more refused first attempt is sampled, into a
 * bucket or the overflow, and the count reaches UINT32_MAX; the next
 * is dropped whole, every field left as it was, rather than the count
 * wrapping to zero under buckets that keep their history. The reset
 * then starts the histogram again.
 */
static const char *
step_tx_latency_saturates(dw1000_t *dw, struct stub *s)
{
    const uint32_t short_lead = dw1000_tx_get_preamble_airtime(dw) + 1;
    const int      mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_DELAY                       |
			  DW1000_TX_DELAYED_RETRY_DELAY;
    uint8_t             frame[PAYLOAD_LEN];
    dw1000_tx_latency_t before, last, after;
    uint64_t            sum_before, sum_last;
    int                 rc;

    memcpy(frame, payload, PAYLOAD_LEN);
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    dw1000_tx_reset_late_counters(dw);
    dw->tx_latency.samples = UINT32_MAX - 1;
    dw1000_tx_get_latency(dw, &before);

    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 short_lead, (uint32_t)0);
    if (rc != DW1000_TX_ERR_TOO_LATE)
	return REASON("the last sampled attempt answered %d, not"
		      " DW1000_TX_ERR_TOO_LATE", rc);
    dw1000_tx_get_latency(dw, &last);
    sum_before = before.overflow;
    sum_last   = last.overflow;
    for (size_t i = 0 ; i < DW1000_TX_LATENCY_BUCKETS ; i++) {
	sum_before += before.bucket[i];
	sum_last   += last.bucket[i];
    }
    if ((last.samples != UINT32_MAX) || (sum_last != sum_before + 1) ||
	(last.min > last.max))
	return REASON("the last sample left %" PRIu32 " samples and %"
		      PRIu64 " in the buckets, want UINT32_MAX and %"
		      PRIu64, last.samples, sum_last, sum_before + 1);

    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 short_lead, (uint32_t)0);
    if (rc != DW1000_TX_ERR_TOO_LATE)
	return REASON("the attempt past saturation answered %d, not"
		      " DW1000_TX_ERR_TOO_LATE", rc);
    dw1000_tx_get_latency(dw, &after);
    if (memcmp(&last, &after, sizeof(after)) != 0)
	return "a sample past UINT32_MAX changed the histogram";

    dw1000_tx_reset_late_counters(dw);
    dw1000_tx_get_latency(dw, &after);
    if ((after.samples != 0) || (after.min != UINT32_MAX))
	return "the reset did not start the histogram again";
#if DW1000_WITH_PROFILING_TXSTRT
    dw1000_tx_get_latency_to_txstrt(dw, &after);
    if ((after.samples != 0) || (after.min != UINT32_MAX) ||
	(after.max != 0) || (after.overflow != 0))
	return "the reset did not empty the histogram to TXSTRT";
#endif

    return NULL;
}
#endif

/* The frame wait timeout: receiver on, nothing delivered, RXRFTO. */
static const char *
step_rx_frame_wait_timeout(dw1000_t *dw, struct stub *s)
{
    uint64_t started, rose;
    int64_t  elapsed;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);      /* RXPTO out of the way */
    dw1000_rx_set_timeout(dw, 19500);           /* ~20 ms, 1.026 us units */

    /* Timed, not just awaited. Checking only that the flag turns up
     * inside two seconds would pass a model that raised the timeout the
     * instant the receiver was enabled, which is the failure most worth
     * catching here: the arithmetic of the period is the thing being
     * tested, and 19500 units of 65536 ticks is 20 ms. Timed to the edge
     * the model raised, on its own clock, and not to when this thread
     * woke: a late wake must not stand in for a timeout raised early.
     */
    started = dw1000_get_system_time(dw);

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";

    if (!wait_line(IRQ_TIMEOUT_MS))
	return "no interrupt for the frame wait timeout";
    line_state(&rose);
    dw1000_process_events(dw);

    if (!evt.rx_timeout)
	return "the rx_timeout callback was not called";
    if (!(evt.rx_timeout_status & DW1000_FLG_SYS_STATUS_RXRFTO))
	return REASON("RXRFTO not in the status (0x%08" PRIx32 ")",
		      evt.rx_timeout_status);
    if (evt.rx_ok || evt.rx_error)
	return "a frame was reported as well as the timeout";
    elapsed = delta(started, rose);
    if (elapsed < (int64_t)MSEC(18))
	return REASON("RXRFTO raised the line after %" PRId64 " ticks, and"
		      " 19500 units of 65536 ticks is %" PRIu64, elapsed,
		      (uint64_t)19500 * 65536);

    dw1000_rx_set_timeout(dw, 0);
    return NULL;
}

/* The preamble detection timeout. DRX_PRETOC counts PACs: PAC8 at 64 MHz
 * PRF is 8 * 508 * 128 ticks, about 8.14 us, and the counter adds one to
 * what is programmed (UM 7.2.40.9).
 *
 * (2456 + 1) PACs of 8 symbols at 508*128 ticks is 20.0 ms, and the
 * point of timing it is the +1 and the PAC size: a model that used the
 * programmed value raw, or took the PAC as 16 symbols, would still raise
 * RXPTO and would still pass an untimed check. On the frozen clock it is
 * timed to the tick: nothing one tick short of the period, RXPTO and the
 * line at it.
 */
#define RXPTO_PRETOC    2456
#define RXPTO_TICKS     ((uint64_t)(RXPTO_PRETOC + 1) * 8 * 508 * 128)

static const char *
rx_preamble_timeout_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why;
    uint64_t    started, rose;
    uint32_t    st;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);               /* RXRFTO out of the way */
    dw1000_rx_set_timeout_preamble(dw, RXPTO_PRETOC);

    started = dw1000_get_system_time(dw);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";

    if ((why = advance(RXPTO_TICKS - 1)) != NULL)
	return why;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_RXPTO)
	return REASON("RXPTO set a tick before (2456+1) PACs of 8 symbols,"
		      " %" PRIu64 " ticks", RXPTO_TICKS);
    if (line_state(NULL))
	return "the line rose a tick before the preamble detection timeout";

    if ((why = advance(1)) != NULL)
	return why;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXPTO))
	return REASON("RXPTO not set after (2456+1) PACs of 8 symbols,"
		      " %" PRIu64 " ticks (SYS_STATUS 0x%08" PRIx32 ")",
		      RXPTO_TICKS, st);
    if (!line_state(&rose))
	return "no interrupt for the preamble detection timeout";
    if (delta(started, rose) != (int64_t)RXPTO_TICKS)
	return REASON("RXPTO raised the line after %" PRId64 " ticks, want"
		      " %" PRIu64, delta(started, rose), RXPTO_TICKS);

    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the preamble detection timeout";
    if (!evt.rx_timeout)
	return "the rx_timeout callback was not called";
    if (!(evt.rx_timeout_status & DW1000_FLG_SYS_STATUS_RXPTO))
	return REASON("RXPTO not in the status (0x%08" PRIx32 ")",
		      evt.rx_timeout_status);

    dw1000_rx_set_timeout_preamble(dw, 0);
    return NULL;
}

static const char *
step_rx_preamble_timeout(dw1000_t *dw, struct stub *s)
{
    return frozen(rx_preamble_timeout_frozen, dw, s);
}

/* UM 7.2.14(b): a frame arriving stops the counter, so no RXRFTO. On the
 * frozen clock the timeout cannot race the frame: the frame lands at the
 * start's own tick, the clock is then moved to the timeout's, and
 * nothing may have been raised. The frame is processed only after, so
 * that a receiver the good-frame branch re-enables counts its own
 * timeout from there, not from the start.
 */
static const char *
rx_frame_beats_timeout_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    st;

    pthread_mutex_lock(&s->lock);
    s->deliver = true;                  /* the frame held from step_tx */
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);
    dw1000_rx_set_timeout(dw, FWTO_UNITS);      /* ~20 ms */

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The frame is a datagram the medium sent after its reply: its edge
     * is the only one there can be, the clock standing still. Nothing
     * else is delivered from here, so a re-enabled receiver hears
     * nothing. */
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the frame";
	goto done;
    }
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    if ((why = advance(FWTO_TICKS)) != NULL)
	goto done;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_RXRFTO) {
	why = "the timeout fired even though a frame arrived";
	goto done;
    }
    if (line_state(NULL)) {
	why = "the line rose again by the timeout's tick";
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok)
	why = "the rx_ok callback was not called";
    else if (evt.rx_timeout)
	why = "the timeout was reported even though a frame arrived";

done:
    dw1000_rx_set_timeout(dw, 0);
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_rx_frame_beats_timeout(dw1000_t *dw, struct stub *s)
{
    return frozen(rx_frame_beats_timeout_frozen, dw, s);
}

/* How long the stub holds back the frame of step_late_frame_round_trip:
 * long enough that the step, even on a loaded machine, has turned the
 * receiver off before the frame arrives. */
#define LATE_FRAME_MS   300

/* One pass of step_late_frame_round_trip: a reception whose frame comes
 * only after the start's reply, then the receiver turned off, with or
 * without the round trip first, then the next reception as the next
 * step would start it. *heard says whether that one was handed a frame,
 * waited for until it is reported or the wait is over, whatever else
 * raises the line meanwhile. The stub's knobs are put back on every
 * way out.
 */
static const char *
late_frame_pass(dw1000_t *dw, struct stub *s, bool round_trip, bool *heard)
{
    const char *why = NULL;

    *heard = false;
    pthread_mutex_lock(&s->lock);
    if (!s->have_frame) {
	pthread_mutex_unlock(&s->lock);
	return "the stub holds no frame from an earlier send";
    }
    s->deliver           = true;
    s->rx_frame_delay_ms = LATE_FRAME_MS;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The start has its reply and the frame is still in the medium. */
    pthread_mutex_lock(&s->lock);
    s->deliver           = false;
    s->rx_frame_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    if (round_trip && (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)) {
	why = "the round trip's dw1000_rx_start was refused";
	goto done;
    }
    dw1000_txrx_off(dw);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the next reception";
	goto done;
    }
    *heard = wait_for(dw, &evt.rx_ok, 3 * LATE_FRAME_MS);

done:
    pthread_mutex_lock(&s->lock);
    s->deliver           = false;
    s->rx_frame_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(dw);
    return why;
}

/* A round trip before a TRXOFF, for a frame that may still be in the
 * medium. Here the stub holds one back past the start's reply, so it
 * is late on every run. Without the round trip, the next reception must
 * be handed that frame: this is what shows it was late. With it, the
 * start returns only once the frame has landed, the medium's datagrams
 * being handled in order, the TRXOFF drops it, and the next reception
 * must hear nothing.
 */
static const char *
step_late_frame_round_trip(dw1000_t *dw, struct stub *s)
{
    const char *why;
    bool        heard;

    if ((why = late_frame_pass(dw, s, false, &heard)) != NULL)
	return why;
    if (!heard)
	return "without the round trip, the frame held past the start's"
	       " reply did not reach the next reception: it was not late";

    if ((why = late_frame_pass(dw, s, true, &heard)) != NULL)
	return why;
    if (heard)
	return "with the round trip, the late frame still reached the next"
	       " reception";

    return NULL;
}

/* A delayed receive whose turn-on time has gone by: HPDWARN, and the
 * driver falls back to an immediate start (returning 1) unless told to
 * stay idle. On the frozen clock the turn-on time is 5 ms behind the
 * clock to the tick, and told to stay idle the receiver never asks the
 * medium for anything.
 */
static const char *
rx_delayed_late_frozen(dw1000_t *dw, struct stub *s)
{
    uint64_t dx;
    unsigned before, after;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    before     = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    dx = (dw1000_get_system_time(dw) - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);

    if (dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			    DW1000_RX_IDLE_ON_DELAY_ERROR) != -1) {
	dw1000_txrx_off(dw);
	return "a delayed receive programmed in the past was accepted";
    }
    dw1000_txrx_off(dw);

    pthread_mutex_lock(&s->lock);
    after = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);
    if (after != before)
	return "the refused delayed receive asked the medium to receive";

    return NULL;
}

static const char *
step_rx_delayed_late(dw1000_t *dw, struct stub *s)
{
    return frozen(rx_delayed_late_frozen, dw, s);
}

/* A delayed receive that is in time: the receiver must not turn on
 * before the programmed moment. On the frozen clock it turns on at the
 * programmed time with its low nine bits cleared, to the tick: one tick
 * short of it the medium has been asked for nothing, at it for one
 * reception.
 */
static const char *
rx_delayed_frozen(dw1000_t *dw, struct stub *s)
{
    uint64_t    now, dx;
    int64_t     ahead;
    unsigned    before, count;
    int         rc;
    const char *why;

    pthread_mutex_lock(&s->lock);
    s->deliver  = false;
    before      = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_txrx_set_time(dw, dx);

    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			     DW1000_RX_IDLE_ON_DELAY_ERROR);
    if (rc != 0) {
	why = REASON("dw1000_rx_start returned %d for a receive programmed"
		     " 5 ms ahead", rc);
	goto done;
    }

    if ((why = advance((uint64_t)ahead - 1)) != NULL)
	goto done;
    pthread_mutex_lock(&s->lock);
    count = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);
    if (count != before) {
	why = "the receiver turned on a tick before its programmed time";
	goto done;
    }

    if ((why = advance(1)) != NULL)
	goto done;
    pthread_mutex_lock(&s->lock);
    count = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);
    if (count != before + 1)
	why = REASON("the medium was asked for %u receptions at the"
		     " programmed time, want 1", count - before);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_rx_delayed(dw1000_t *dw, struct stub *s)
{
    return frozen(rx_delayed_frozen, dw, s);
}

/* A delayed receive's preamble timeout counts from DX_TIME, the instant
 * the receiver turns on (UM 7.2.40.9), not from when the model got round
 * to turning it on. On the frozen clock one advance from the command
 * straight to a tick short of DX_TIME plus the period leaves RXPTO clear,
 * and one more tick sets it: a model counting from its own processing
 * would set it a whole period after that.
 */
static const char *
rx_delayed_timeout_frozen(dw1000_t *dw, struct stub *s)
{
    uint64_t    now, dx;
    int64_t     ahead;
    uint32_t    st;
    const char *why;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);               /* RXRFTO out of the way */
    dw1000_rx_set_timeout_preamble(dw, RXPTO_PRETOC);

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_txrx_set_time(dw, dx);

    if (dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			    DW1000_RX_IDLE_ON_DELAY_ERROR) != 0) {
	why = "dw1000_rx_start refused a receive programmed 5 ms ahead";
	goto done;
    }

    if ((why = advance((uint64_t)ahead + RXPTO_TICKS - 1)) != NULL)
	goto done;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_RXPTO) {
	why = "RXPTO set a tick before DX_TIME plus its period";
	goto done;
    }

    if ((why = advance(1)) != NULL)
	goto done;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXPTO))
	why = REASON("RXPTO not set at DX_TIME plus %" PRIu64 " ticks"
		     " (SYS_STATUS 0x%08" PRIx32 "): the timeout did not"
		     " count from DX_TIME", RXPTO_TICKS, st);
    else if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	why = "no interrupt for the delayed receive's preamble timeout";

done:
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout_preamble(dw, 0);
    return why;
}

static const char *
step_rx_delayed_timeout(dw1000_t *dw, struct stub *s)
{
    return frozen(rx_delayed_timeout_frozen, dw, s);
}


/* WAIT4RESP: the chip turns its own receiver on at the end of a
 * transmission, and the receive timeout counts from that moment.
 *
 * This is the path a two-way ranging exchange rests on, and the reason
 * it matters is latency: with WAIT4RESP the receiver is listening at the
 * end of the sender's own frame, with no software in between. A
 * responder that answers in under a millisecond will be missed by a host
 * that re-arms the receiver from its transmit-complete callback, and
 * heard by one that set WAIT4RESP, so a model that quietly required
 * the software path would let an exchange pass in emulation that fails
 * on a fast link, or fail one that works.
 *
 * Two claims: the receiver comes on without dw1000_rx_start() being
 * called, and the frame wait timeout starts at that turn-on (UM 7.2.14,
 * "each time the receiver is enabled").
 *
 * On the frozen clock the completion, and so the turn-on, lands at the
 * send's own tick: nothing one tick short of the timeout's period,
 * RXRFTO and the line at it.
 */
static const char *
wait4resp_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why;
    unsigned    rxcfg_before;
    uint64_t    started, rose;
    uint32_t    st;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;                 /* nobody answers */
    rxcfg_before = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);
    dw1000_rx_set_timeout(dw, FWTO_UNITS);      /* ~20 ms */

    started = dw1000_get_system_time(dw);

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "dw1000_tx_send refused a send with a response expected";

    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the transmission";
    if (!evt.tx_done)
	return "the tx_done callback was not called";

    /* The receiver is on now, and nothing asked it to be: no RX_CONFIG
     * was sent, because this turn-on happens inside the model on the
     * reader thread and there is no request it could make there.
     */
    pthread_mutex_lock(&s->lock);
    if (s->rxcfg_count != rxcfg_before) {
	pthread_mutex_unlock(&s->lock);
	return "the model asked the medium to start receiving; a WAIT4RESP"
	       " turn-on must not send RX_CONFIG";
    }
    pthread_mutex_unlock(&s->lock);

    /* Nobody answers, so the frame wait timeout must end it, which it
     * can only do if the turn-on armed it: otherwise the host waits for
     * ever here.
     */
    evt_reset();
    if ((why = advance(FWTO_TICKS - 1)) != NULL)
	return why;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_RXRFTO)
	return REASON("RXRFTO set a tick before %d units of 65536 ticks"
		      " from the turn-on, %" PRIu64 " ticks", FWTO_UNITS,
		      FWTO_TICKS);
    if (line_state(NULL))
	return "the line rose a tick before the frame wait timeout";

    if ((why = advance(1)) != NULL)
	return why;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXRFTO))
	return REASON("RXRFTO not set %" PRIu64 " ticks after the turn-on"
		      " (SYS_STATUS 0x%08" PRIx32 "): the turn-on did not"
		      " start the timeout", FWTO_TICKS, st);
    if (!line_state(&rose))
	return "no interrupt for the frame wait timeout after WAIT4RESP";
    if (delta(started, rose) != (int64_t)FWTO_TICKS)
	return REASON("RXRFTO raised the line %" PRId64 " ticks after the"
		      " send, want %" PRIu64, delta(started, rose),
		      FWTO_TICKS);

    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the frame wait timeout after WAIT4RESP";
    if (!evt.rx_timeout)
	return "the rx_timeout callback was not called";
    if (!(evt.rx_timeout_status & DW1000_FLG_SYS_STATUS_RXRFTO))
	return REASON("RXRFTO not in the status (0x%08" PRIx32 ")",
		      evt.rx_timeout_status);

    dw1000_rx_set_timeout(dw, 0);
    return NULL;
}

static const char *
step_wait4resp(dw1000_t *dw, struct stub *s)
{
    return frozen(wait4resp_frozen, dw, s);
}

/* A polling host acknowledges a delayed send with
 * dw1000_tx_clear_status_done(), and dw1000_process_events() never
 * runs. The TX clock the send forced on (Errata 1.4 3.1, TX-1) must be
 * released by that acknowledgement, as the TXFRS branch of the pass
 * releases it: PMSC_CTRL0's TXCLKS back to 0, automatic sequencing.
 * Left forced, the transmitter's clock runs on after every polled
 * delayed send.
 *
 * On the frozen clock the send is programmed 5 ms ahead and goes out
 * when the clock is moved to it; its completion is a datagram, polled
 * for as the polling host polls.
 */
static const char *
polled_delayed_ack_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint64_t    now, dx;
    int64_t     ahead;
    uint8_t     ctrl0;
    int         i, rc;

    cfgp->rx_keep_on = 0;                       /* manual policy */

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_off(dw);
    evt_reset();

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    rc = dw1000_tx_start(dw, DW1000_TX_DELAYED_START);
    if (rc != 0) {
	why = "dw1000_tx_start refused a send programmed 5 ms ahead";
	goto done;
    }
    if (!dw->tx_clk_forced) {
	why = "the delayed send did not force the TX clock on";
	goto done;
    }

    if ((why = advance((uint64_t)ahead)) != NULL)
	goto done;
    for (i = 0; i < 200 && !dw1000_tx_is_status_done(dw); i++)
	usleep(10000);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the delayed send did not complete";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */

    ctrl0 = _dw1000_reg_read8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);
    if ((ctrl0 & DW1000_MSK_PMSC_CTRL0_TXCLKS) != 0 || dw->tx_clk_forced) {
	why = REASON("PMSC_CTRL0 is 0x%02x and tx_clk_forced %u after the"
		      " polled acknowledgement: the TX clock stays forced on",
		      (unsigned)ctrl0, (unsigned)dw->tx_clk_forced);
	goto done;
    }

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_polled_delayed_ack_releases_tx_clock(dw1000_t *dw, struct stub *s)
{
    return frozen(polled_delayed_ack_frozen, dw, s);
}

/* A polling host acknowledges an RX timeout with
 * dw1000_rx_clear_status_done(), and dw1000_process_events() never
 * runs. The receiver reset UM 4.1.6 asks for after an error or a
 * timeout must be applied there, as the timeout branch of the pass
 * applies it, or the next frame received can carry a wrong timestamp.
 *
 * The model keeps PMSC's SOFTRESET byte as written and does nothing
 * with it, so the reset is seen there: the byte is set to 0xE0, the
 * receiver held in reset, before the acknowledgement, and the 0xF0 of
 * the reset's release must be read back after it.
 */
static const char *
step_polled_rx_timeout_ack_resets_receiver(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    status;
    uint8_t     softreset;

    cfgp->rx_keep_on = 0;                       /* manual policy */

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_off(dw);
    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);      /* RXPTO out of the way */
    dw1000_rx_set_timeout(dw, 19500);           /* ~20 ms, 1.026 us units */

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the frame wait timeout";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXRFTO)) {
	why = REASON("RXRFTO not in the status (0x%08" PRIx32 ")", status);
	goto done;
    }

    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */

    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if (softreset != 0xF0 && !dw->rx_reset_due) {
	why = REASON("SOFTRESET is 0x%02x after the polled acknowledgement"
		      " and no reset is owed: the receiver was not reset",
		      (unsigned)softreset);
	goto done;
    }

done:
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_txrx_off(dw);
    return why;
}

/* Create and tear down a model over and over.
 *
 * Every other step here creates one model and destroys it at exit, so
 * the shutdown path runs once per process and never in the state a
 * caller that loops through configurations puts it in. That caller
 * exists (a transmit power sweep builds a model per setting), and a
 * thread left behind each time would surface as a failure to create the
 * nth one, a long way from the call that leaked the first.
 *
 * So: full cycles, each with a deadline armed and a frame on its way, so
 * that the join has something to race rather than a thread already
 * parked on its condition variable.
 *
 * The assertion is on growth, not on equality. A joined thread's entry
 * lingers briefly on FreeBSD, so the count after a cycle is not reliably
 * the count before it; what cannot happen is the count rising with the
 * iteration count, which is what a leak looks like.
 */
#define LIFECYCLE_ROUNDS        30

static const char *
step_lifecycle(dw1000_t *dw, struct stub *s)
{
    int before, after;

    (void)dw;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    before = thread_count();

    for (int i = 0 ; i < LIFECYCLE_ROUNDS ; i++) {
	struct dw1000_emulation *em;
	rsvc_t                  *rs;
	dw1000_t                 d;
	struct dw1000_ioline     irq   = { .line = DW1000_IOLINE_IRQ   };
	struct dw1000_ioline     reset = { .line = DW1000_IOLINE_RESET };
	dw1000_spi_driver_t      sp;
	dw1000_config_t          cfg;

	if ((rs = rsvc_open(s->path, (char *)"lifecycle", NULL)) == NULL)
	    return REASON("rsvc_open failed on round %d", i);

	/* No line callback: these models are not being watched, and the
	 * one the rest of the file uses belongs to the other model.
	 */
	em = dw1000_emulation_create(rs, NULL, NULL);

	memset(&sp, 0, sizeof(sp));
	memset(&cfg, 0, sizeof(cfg));
	cfg.spi              = &sp;
	cfg.irq              = &irq;
	cfg.reset            = &reset;
	cfg.lde_loading      = 1;
	cfg.tx_antenna_delay = 16436;
	cfg.rx_antenna_delay = 16436;
	irq.emulation   = em;
	reset.emulation = em;
	sp.emulation    = em;

	dw1000_init(&d, &cfg);
	dw1000_hardreset(&d);
	if (dw1000_initialise(&d) != 0)
	    return REASON("dw1000_initialise failed on round %d", i);
	if (dw1000_configure(&d, &radio) != 0)
	    return REASON("dw1000_configure failed on round %d", i);

	/* Something for the teardown to race: a receive timeout counting
	 * down, and a delayed send whose deadline is close enough that
	 * it may well fire while we are tearing down.
	 */
	dw1000_rx_set_timeout(&d, 19500);
	dw1000_rx_start(&d, DW1000_RX_IMMEDIATE);

	dw1000_tx_write_frame_data(&d, (uint8_t *)payload, PAYLOAD_LEN, 0);
	dw1000_tx_fctrl(&d, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
	dw1000_txrx_set_time(&d,
	    (dw1000_get_system_time(&d) + USEC(800)) &
	    ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
	dw1000_txrx_off(&d);
	dw1000_tx_start(&d, DW1000_TX_DELAYED_START);

	dw1000_emulation_stop(em);
	rsvc_close(rs);
	dw1000_emulation_destroy(em);
	free(rs);
    }

    after = thread_count();

    if (before < 0 || after < 0)
	return NULL;            /* no counter on this platform */

    /* Slack for the entries of just-joined threads, which is a constant;
     * a leak would be LIFECYCLE_ROUNDS of them.
     */
    if (after > before + 4)
	return REASON("thread count went from %d to %d over %d create and"
		      " destroy cycles", before, after, LIFECYCLE_ROUNDS);

    return NULL;
}


/* A server that does not answer is an error, not a hang.
 *
 * Every call a node makes is a request with a reply, and a server that
 * has stopped, or that does not recognise a service type, which is
 * what an older server does with a newer node, leaves nothing to wake
 * the caller. That used to block the node for ever, and because a node's
 * work happens on these calls, for ever meant the run was over with no
 * indication why. The wait is bounded now.
 *
 * Two things are checked, and the second matters as much as the first: 
 * that the call comes back at all, and that it comes back no sooner than
 * the bound. A call that failed instantly would also "not hang", and
 * would be a far worse bug: it would abandon replies that were merely
 * in flight.
 */
static const char *
step_unanswered_call(dw1000_t *dw, struct stub *s)
{
    struct timespec t0, t1;
    double          waited_ms;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    s->swallow = true;
    pthread_mutex_unlock(&s->lock);

    /* 200 ms rather than the 5 s default: the bound is what is under
     * test, not its size, and a test should not take five seconds to
     * prove a timeout works.
     */
    rsvc_set_reply_timeout(g_rsvc, 200);

    clock_gettime(CLOCK_REALTIME, &t0);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    clock_gettime(CLOCK_REALTIME, &t1);

    waited_ms = (double)(t1.tv_sec - t0.tv_sec) * 1000.0
	      + (double)(t1.tv_nsec - t0.tv_nsec) / 1000000.0;

    pthread_mutex_lock(&s->lock);
    s->swallow = false;
    pthread_mutex_unlock(&s->lock);
    rsvc_set_reply_timeout(g_rsvc, 5000);

    if (waited_ms < 150.0)
	return REASON("the call came back after %.0f ms, before its 200 ms"
		      " bound: a reply still in flight would have been"
		      " abandoned", waited_ms);
    if (waited_ms > 3000.0)
	return REASON("the call took %.0f ms against a 200 ms bound",
		      waited_ms);

    /* And the model is usable again: the unanswered call left it idle,
     * and the unreachable latch cleared when the server answered the
     * next one. Without that, one stall would silence the node for the
     * rest of the run.
     */
    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "the receiver could not be restarted after a timed-out call";
    const bool got = wait_irq(dw, IRQ_TIMEOUT_MS) && evt.rx_ok;

    /* Delivery and the receiver off whether or not the frame came: left
     * on, frames keep arriving into the next steps, and a double
     * buffered receiver overruns. */
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(dw);
    if (!got)
	return "no frame after the server started answering again";
    return NULL;
}


/* A reply that arrives after its call gave up is dropped, not fatal.
 *
 * A server that stalls once and recovers answers a request its caller
 * has already abandoned. The reply matches no waiter: the node must
 * discard it, and carry on, since an assertion there takes the whole
 * node down for a delay the model itself expects.
 */
static const char *
step_late_reply(dw1000_t *dw, struct stub *s)
{
    const unsigned bound_ms = 150, late_ms = 400;

    pthread_mutex_lock(&s->lock);
    s->deliver       = false;
    s->reply_late_ms = late_ms;
    pthread_mutex_unlock(&s->lock);

    rsvc_set_reply_timeout(g_rsvc, bound_ms);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    rsvc_set_reply_timeout(g_rsvc, 5000);

    /* Long enough for the late reply to reach the node and be read. */
    usleep((late_ms + 300) * 1000);

    pthread_mutex_lock(&s->lock);
    s->reply_late_ms = 0;
    pthread_mutex_unlock(&s->lock);

    /* Still alive, and the connection still serves calls. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "the receiver could not be restarted after a late reply";
    dw1000_txrx_off(dw);
    return NULL;
}


/* Defined with the rest of the harness below; this step needs to build a
 * medium of its own, which is the only reason they are used up here.
 */
static bool stub_start(struct stub *s, const char *path, pthread_t *thread);

/* The medium server disappears while the node is still running.
 *
 * This is not a corner case; it is how every simulation ends. The
 * simulator takes its socket away and its nodes carry on for a moment,
 * transmitting into a path that is no longer there. The model used to
 * abort on that (an assert on a failed writev inside rsvc, and an
 * EMU_FATAL on a failed RX_CONFIG), so an orderly shutdown produced
 * what looked like a crash, after the run's work was already done and
 * with nothing useful in it. Observed in spank's simulation, where it
 * fired for two nodes out of ten in one run and none in the next.
 *
 * What should happen instead is what a radio does when there is nothing
 * on the other end: nothing. The send fails, it is reported once, and
 * the model goes back to idle rather than sitting in TX waiting for a
 * completion that cannot arrive.
 *
 * The assertion this step makes is simply that it finishes. An abort
 * takes the whole process with it, so a model that still aborted would
 * not reach the end of this function, let alone the steps after it.
 */
static const char *
step_medium_vanishes(dw1000_t *dw, struct stub *s)
{
    char   dir2[128];
    char   path2[sizeof(((struct sockaddr_un *)0)->sun_path)];
    struct stub s2;
    pthread_t   th2;
    rsvc_t     *rs;
    struct dw1000_emulation *em;
    dw1000_t    d;
    struct dw1000_ioline irq   = { .line = DW1000_IOLINE_IRQ   };
    struct dw1000_ioline reset = { .line = DW1000_IOLINE_RESET };
    dw1000_spi_driver_t  sp;
    dw1000_config_t      cfg;

    (void)dw; (void)s;

    /* A medium of its own, so that taking it away does not take the
     * one every other step is using with it.
     */
    if (!make_socket_dir("timing", dir2, sizeof(dir2), path2, sizeof(path2)))
	return "cannot make a second socket directory";
    if (!stub_start(&s2, path2, &th2))
	return REASON("cannot start the second medium: %s", strerror(errno));

    if ((rs = rsvc_open(path2, (char *)"vanish", NULL)) == NULL)
	return "rsvc_open failed against the second medium";

    em = dw1000_emulation_create(rs, NULL, NULL);
    memset(&sp, 0, sizeof(sp));
    memset(&cfg, 0, sizeof(cfg));
    cfg.spi = &sp; cfg.irq = &irq; cfg.reset = &reset;
    cfg.lde_loading = 1;
    cfg.tx_antenna_delay = 16436;
    cfg.rx_antenna_delay = 16436;
    irq.emulation = em; reset.emulation = em; sp.emulation = em;

    dw1000_init(&d, &cfg);
    dw1000_hardreset(&d);
    if (dw1000_initialise(&d) != 0)
	return "dw1000_initialise failed against the second medium";
    if (dw1000_configure(&d, &radio) != 0)
	return "dw1000_configure failed against the second medium";

    /* The server goes away, properly, which means the socket itself
     * and not merely its name. Unlinking the path is not enough: the
     * node's socket is *connected*, so the binding outlives the name and
     * sends keep succeeding. It is the endpoint's destruction, when the
     * server process exits, that makes a send fail, so that is what is
     * reproduced here.
     */
    shutdown(s2.fd, SHUT_RDWR);
    pthread_join(th2, NULL);
    close(s2.fd);
    unlink(path2);

    /* Each of these reached an abort before the fix: the transmit
     * through rsvc's assert on writev, the receive through the model's
     * EMU_FATAL on a failed RX_CONFIG.
     */
    dw1000_tx_send(&d, (uint8_t *)payload, PAYLOAD_LEN, DW1000_TX_IMMEDIATE);

    dw1000_txrx_off(&d);        /* a well-behaved host, as the driver is */
    dw1000_rx_start(&d, DW1000_RX_IMMEDIATE);

    /* And again, which is the part that says the model recovered rather
     * than merely survived: after a failed send or receive it must be
     * idle, not stuck in TX or RX refusing everything that follows. The
     * model asserts on a transmit started from anything but idle, so a
     * model that did not reset its state would abort right here.
     */
    dw1000_txrx_off(&d);
    dw1000_tx_send(&d, (uint8_t *)payload, PAYLOAD_LEN, DW1000_TX_IMMEDIATE);

    dw1000_emulation_stop(em);
    rsvc_close(rs);
    dw1000_emulation_destroy(em);
    free(rs);
    rmdir(dir2);

    return NULL;
}

/* rx_keep_on: dw1000_configure() turns the transceiver off (the SFD
 * hotfix's TRXOFF), and the next event pass must bring the receiver
 * back as it does after any other stop. A driver whose state still
 * reads RX after that TRXOFF sees a receiver already up, starts
 * nothing, and the next frame is lost.
 */
static const char *
step_reconfigure_while_listening(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;

    cfgp->rx_keep_on = 1;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    /* A frame for the medium to loop back later. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_configure(dw, &radio) != 0) {
	why = "dw1000_configure refused the radio";
	goto done;
    }

    /* Only a receiver the pass brings back up gets the frame. */
    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    dw1000_process_events(dw);
    if (!wait_for(dw, &evt.rx_ok, IRQ_TIMEOUT_MS))
	why = REASON("no frame after the reconfiguration (PMSC %u): the"
		     " pass did not restart the receiver under rx_keep_on",
		     sys_state_pmsc(dw));

done:
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* A dw1000_rx_start() over a standing, unprocessed completion takes the
 * transmitter over as a send does: no tx_done comes for that frame, so
 * dw1000_tx_get_consumed() must count it, or a host adding the two
 * counts up misses a frame that went out. A second send follows before
 * any pass, so that the first one's completion has no pass of its own
 * to be reported by.
 *
 * On the frozen clock nothing here is timed: the completions are
 * datagrams, waited for by their effect on the chip.
 */
static const char *
completion_overtaken_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why      = NULL;
    uint32_t    consumed = dw1000_tx_get_consumed(dw);
    uint32_t    taken;

    cfgp->rx_keep_on = 0;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the send's completion";
	goto done;
    }
    /* The completion stands, unprocessed. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the second send was refused";
	goto done;
    }
    (void)wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS);

    taken = dw1000_tx_get_consumed(dw) - consumed;
    if (taken + (evt.tx_done ? 1u : 0u) != 2)
	why = REASON("%" PRIu32 " completions counted as taken over and"
		     " %d tx_done for the two frames that went out",
		     taken, evt.tx_done ? 1 : 0);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_completion_overtaken_by_rx_start(dw1000_t *dw, struct stub *s)
{
    return frozen(completion_overtaken_frozen, dw, s);
}

/* Poll, without processing, until the status word carries both bits of
 * want, for up to timeout_ms. The status word last read. */
static uint32_t
wait_status(dw1000_t *dw, uint32_t want, unsigned timeout_ms)
{
    uint32_t status = 0;
    unsigned i;

    for (i = 0; i < timeout_ms / 10; i++) {
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				    DW1000_OFF_NONE);
	if ((status & want) == want)
	    break;
	usleep(10000);
    }
    return status;
}

/* rx_keep_on: a response-expected send whose response lands in the
 * same pass as its completion. The WAIT4RESP receiver is one-shot and
 * has finished with that frame, so the policy has to put the receiver
 * back as it does after any good frame; left in RX_W4R, the pass takes
 * the chip for listening, and every frame after the response is lost.
 */
static const char *
step_keep_on_response_beside_completion(dw1000_t *dw, struct stub *s)
{
    const uint32_t both = DW1000_FLG_SYS_STATUS_RXFCG |
			  DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why  = NULL;
    uint32_t       status;
    unsigned       pmsc;

    cfgp->rx_keep_on = 1;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The frame sent is looped back as the response, into the receiver
     * WAIT4RESP puts up at the end of the send. */
    pthread_mutex_lock(&s->lock);
    s->answer_tx = true;
    pthread_mutex_unlock(&s->lock);

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    status = wait_status(dw, both, IRQ_TIMEOUT_MS);

    pthread_mutex_lock(&s->lock);
    s->answer_tx = false;
    pthread_mutex_unlock(&s->lock);

    if ((status & both) != both) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		      " (0x%08" PRIx32 "): the case under test never arose",
		      status);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass carrying the"
		      " response and the completion",
		      (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u and dw->state %u after the response"
		      " beside its completion, not 5 (RX): rx_keep_on"
		      " stopped listening", pmsc, dw->state);

done:
    pthread_mutex_lock(&s->lock);
    s->answer_tx = false;
    pthread_mutex_unlock(&s->lock);
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static int send_from_rx_ok_rc;

/* An rx_ok that answers with a delayed send, 20 ms ahead. */
static void
cb_rx_ok_send_delayed(dw1000_t *dw, uint32_t status, size_t length, bool rng)
{
    (void)status; (void)length; (void)rng;
    evt.rx_ok = true;
    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(20)) &
			 ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
    send_from_rx_ok_rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
					DW1000_TX_DELAYED_START);
}

/* A delayed send made from rx_ok, in a pass that carries the previous
 * send's completion beside the frame, keeps the TX clock it forced on
 * (Errata 1.4 3.1, TX-1): the completion of the earlier send must not
 * release it, or the workaround is off for the send it was meant for.
 */
static const char *
step_send_from_rx_ok_keeps_tx_clock(dw1000_t *dw, struct stub *s)
{
    const uint32_t both = DW1000_FLG_SYS_STATUS_RXFCG |
			  DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why  = NULL;
    uint32_t       status;
    uint8_t        ctrl0;

    cfgp->rx_keep_on = 0;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->answer_tx        = true;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    send_from_rx_ok_rc = -1000;
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    status = wait_status(dw, both, IRQ_TIMEOUT_MS);

    pthread_mutex_lock(&s->lock);
    s->answer_tx = false;
    pthread_mutex_unlock(&s->lock);

    if ((status & both) != both) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		      " (0x%08" PRIx32 "): the case under test never arose",
		      status);
	goto done;
    }

    cfgp->cb.rx_ok = cb_rx_ok_send_delayed;
    dw1000_process_events(dw);
    cfgp->cb.rx_ok = cb_rx_ok;

    if (!evt.rx_ok || (send_from_rx_ok_rc != 0)) {
	why = REASON("rx_ok=%d, and the delayed send from it answered %d",
		      (int)evt.rx_ok, send_from_rx_ok_rc);
	goto done;
    }
    ctrl0 = _dw1000_reg_read8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);
    if (!dw1000_tx_is_pending(dw)) {
	why = "the delayed send from rx_ok is not pending after the pass";
	goto done;
    }
    if (!dw->tx_clk_forced || ((ctrl0 & DW1000_MSK_PMSC_CTRL0_TXCLKS) == 0)) {
	why = REASON("PMSC_CTRL0 is 0x%02x and tx_clk_forced %u with the"
		      " delayed send from rx_ok pending: the earlier send's"
		      " completion released its TX clock",
		      (unsigned)ctrl0, (unsigned)dw->tx_clk_forced);
	goto done;
    }

    evt.tx_done = false;
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS))
	why = "no completion for the delayed send from rx_ok";

done:
    pthread_mutex_lock(&s->lock);
    s->answer_tx = false;
    pthread_mutex_unlock(&s->lock);
    cfgp->cb.rx_ok = cb_rx_ok;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on with no tx_done callback: TXFRS is then masked by default,
 * and a send's completion raises no interrupt, so no pass runs to put
 * the receiver back after it. A restart owed at the completion, by the
 * policy's standing ask at the send or by a start recorded over it,
 * must have that completion raise the line. The mask a configuration
 * without tx_done gets is reproduced here by clearing MTXFRS.
 */
static const char *
step_keep_on_without_tx_done_wakes(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    unsigned    pmsc;

    cfgp->rx_keep_on = 1;
    cfgp->cb.tx_done = NULL;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    /* The standing ask, there when the send starts. */
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the send's completion under rx_keep_on"
	      " with no tx_done: nothing restarts the receiver";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5) {
	why = REASON("PMSC reads %u after the completion, not 5 (RX)", pmsc);
	goto done;
    }

    /* A start recorded over a send already on the air. */
    dw1000_txrx_off(dw);
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    pthread_mutex_lock(&s->lock);
    s->tx_done_delay_ms = 100;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send before the recorded start was refused";
	goto done;
    }
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the send was not recorded";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the completion of a send a start was"
	      " recorded over, with no tx_done: the start is never honoured";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the recorded start's completion,"
		      " not 5 (RX)", pmsc);

done:
    pthread_mutex_lock(&s->lock);
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* A delayed receive requested over an immediate send on the air keeps
 * its mode and its deadline: once the send completes the receiver waits
 * for DX_TIME (PMSC 3, RX_WAIT) instead of listening at once (PMSC 5),
 * and it comes up at that time. The stub holds the completion until the
 * step releases it, so that the request finds the send on the air.
 *
 * On the frozen clock the receiver comes up at DX_TIME to the tick (its
 * low nine bits cleared, as the chip's): one tick short of it the state
 * is still RX_WAIT and the medium has not been asked to receive; at it,
 * RX and one request.
 */
static const char *
delayed_rx_over_send_frozen(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint64_t    now, dx;
    int64_t     ahead;
    unsigned    pmsc, before, count;
    int         rc;

    cfgp->rx_keep_on = 0;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    s->hold_for_step    = true;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_idle(dw);
    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_txrx_set_time(dw, dx);
    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START);
    if (rc != 0) {
	why = REASON("a delayed rx_start over a send on the air answered"
		     " %d, not 0", rc);
	goto done;
    }

    if (!stub_wait_held(s, IRQ_TIMEOUT_MS)) {
	why = "the stub holds no completion for the send";
	goto done;
    }
    pthread_mutex_lock(&s->lock);
    before = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);
    stub_release_tx_done(s);
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "no completion for the send";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 3) {
	why = REASON("PMSC reads %u after the send's completion, not 3"
		     " (RX_WAIT): the receiver did not wait for DX_TIME",
		     pmsc);
	goto done;
    }

    if ((why = advance((uint64_t)ahead - 1)) != NULL)
	goto done;
    pmsc = sys_state_pmsc(dw);
    pthread_mutex_lock(&s->lock);
    count = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);
    if (pmsc != 3) {
	why = REASON("PMSC reads %u a tick before DX_TIME, not 3 (RX_WAIT)",
		     pmsc);
	goto done;
    }
    if (count != before) {
	why = "the receiver asked the medium to receive a tick before"
	      " DX_TIME";
	goto done;
    }

    if ((why = advance(1)) != NULL)
	goto done;
    pmsc = sys_state_pmsc(dw);
    pthread_mutex_lock(&s->lock);
    count = s->rxcfg_count;
    pthread_mutex_unlock(&s->lock);
    if (pmsc != 5) {
	why = REASON("PMSC reads %u at DX_TIME, not 5 (RX)", pmsc);
	goto done;
    }
    if (count != before + 1)
	why = REASON("the medium was asked to receive %u times at DX_TIME,"
		     " want 1", count - before);

done:
    /* A completion still held is let go: landing before the TRXOFF it
     * completes the send, after it the model drops it. */
    stub_release_tx_done(s);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_delayed_rx_over_send_keeps_deadline(dw1000_t *dw, struct stub *s)
{
    return frozen(delayed_rx_over_send_frozen, dw, s);
}

/* rx_keep_on, the receiver up: a delayed receive programmed in the
 * past and refused with DW1000_RX_ERR_TOO_LATE under
 * DW1000_RX_IDLE_ON_DELAY_ERROR leaves the receiver down, and the next
 * pass must not bring it back for a policy the refusal ended.
 */
static const char *
step_refused_delayed_start_ends_keep_on(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint64_t    dx;
    unsigned    pmsc;
    int         rc;

    cfgp->rx_keep_on = 1;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    dx = (dw1000_get_system_time(dw) - MSEC(5)) &
	 ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);
    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			     DW1000_RX_IDLE_ON_DELAY_ERROR);
    if (rc != DW1000_RX_ERR_TOO_LATE) {
	why = REASON("a late delayed receive with"
		     " DW1000_RX_IDLE_ON_DELAY_ERROR answered %d, not"
		     " DW1000_RX_ERR_TOO_LATE (%d)", rc,
		     DW1000_RX_ERR_TOO_LATE);
	goto done;
    }

    dw1000_process_events(dw);
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 1)
	why = REASON("PMSC reads %u after a pass with nothing pending, not"
		     " 1 (IDLE): the refused start was still wanted", pmsc);
    else if (dw->rx_want != DW1000_RX_WANT_NONE)
	why = "dw->rx_want is set after a start refused with"
	      " DW1000_RX_ERR_TOO_LATE";

done:
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}


/* dw1000_configure() over a delayed send still waiting for its DX_TIME.
 * The TRXOFF it ends on cancels the send, and the chip raises no TXFRS
 * for it, so nothing of the send may stand afterwards: still pending, it
 * refuses the next send until the dropped-send check gives up on it, and
 * the TX clock forced on for it (Errata 1.4 3.1, TX-1) stays forced.
 */
static const char *
step_reconfigure_over_pending_send(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint8_t     ctrl0;

    cfgp->rx_keep_on = 0;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(300)) &
			 ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_DELAYED_START) != 0) {
	why = "the delayed send was refused";
	goto done;
    }
    if (!dw1000_tx_is_pending(dw) || !dw->tx_clk_forced) {
	why = "the delayed send is not pending with its TX clock forced:"
	      " the case under test never arose";
	goto done;
    }

    if (dw1000_configure(dw, &radio) != 0) {
	why = "dw1000_configure refused the radio";
	goto done;
    }

    ctrl0 = _dw1000_reg_read8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);
    if (dw1000_tx_is_pending(dw))
	why = REASON("dw->state is %u after dw1000_configure() cancelled"
		     " the delayed send: the send still reads pending",
		     dw->state);
    else if (dw->tx_clk_forced ||
	     ((ctrl0 & DW1000_MSK_PMSC_CTRL0_TXCLKS) != 0))
	why = REASON("PMSC_CTRL0 is 0x%02x and tx_clk_forced %u after"
		     " dw1000_configure() cancelled the delayed send: its"
		     " TX clock is still forced on",
		     (unsigned)ctrl0, (unsigned)dw->tx_clk_forced);
    else if (dw->tx_suspect != 0)
	why = "tx_suspect still stamped after dw1000_configure()";

done:
    dw1000_txrx_off(dw);
    return why;
}

/* A dw1000_rx_start() made over a response-expected send on the air, its
 * response landing in the same pass as the completion. The start is
 * recorded (ONCE), to be honoured at the completion. Single buffered,
 * the WAIT4RESP receiver is one-shot and has finished with that frame,
 * so the recorded start has to bring the receiver back up; left in
 * RX_W4R, the pass takes the chip for listening, spends the start, and
 * the receiver the host asked for never comes up. Double buffered, the
 * good-frame branch already restarts it.
 *
 * On the frozen clock the stub holds the send's completion until the
 * start is recorded, so the send is on the air at the start whatever
 * the host's pace, and the release sends the completion and then the
 * send's own frame as its response.
 */
static const char *
once_start_response_beside_completion_frozen(dw1000_t *dw, struct stub *s)
{
    const uint32_t both = DW1000_FLG_SYS_STATUS_RXFCG |
			  DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why  = NULL;
    uint32_t       status;
    unsigned       pmsc;

    cfgp->rx_keep_on = 0;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->answer_tx        = true;
    s->tx_done_delay_ms = 0;
    s->hold_for_step    = true;
    pthread_mutex_unlock(&s->lock);

    dw1000_txrx_off(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (!stub_wait_held(s, IRQ_TIMEOUT_MS)) {
	why = "the stub holds no completion for the send";
	goto done;
    }
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the send was not recorded";
	goto done;
    }
    if (dw->rx_want != DW1000_RX_WANT_ONCE) {
	why = REASON("dw->rx_want is %u after a start over the send, not"
		     " ONCE", (unsigned)dw->rx_want);
	goto done;
    }

    stub_release_tx_done(s);
    status = wait_status(dw, both, IRQ_TIMEOUT_MS);
    if ((status & both) != both) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		     " (0x%08" PRIx32 ") after the completion and its"
		     " response", status);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass carrying the"
		     " response and the completion",
		     (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u and dw->state %u after the response"
		     " beside its completion, not 5 (RX): the start"
		     " recorded over the send was lost", pmsc, dw->state);

done:
    /* A completion still held is let go: landing before the TRXOFF it
     * completes the send, after it the model drops it. */
    stub_release_tx_done(s);
    pthread_mutex_lock(&s->lock);
    s->answer_tx = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_once_start_response_beside_completion(dw1000_t *dw, struct stub *s)
{
    return frozen(once_start_response_beside_completion_frozen, dw, s);
}

/* rx_keep_on with no tx_done callback: TXFRS is unmasked at a send that
 * owes the receiver a restart (step_keep_on_without_tx_done_wakes), and
 * masked again once that completion has been seen. Left unmasked, every
 * later completion raises the interrupt of a host that asked for none.
 * A mask the host set itself is not the driver's, and stays.
 */
static const char *
step_wake_masked_after_completion(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    mask;

    cfgp->rx_keep_on = 1;
    cfgp->cb.tx_done = NULL;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the send's completion: the case under test"
	      " never arose";
	goto done;
    }
    mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    if (mask & DW1000_FLG_SYS_MASK_MTXFRS) {
	why = REASON("SYS_MASK is 0x%08" PRIx32 " after the completion"
		     " the driver unmasked TXFRS for: MTXFRS is still set",
		     mask);
	goto done;
    }

    /* The host's own unmask is left as it is. */
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the second send was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the second send's completion";
	goto done;
    }
    mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    if (!(mask & DW1000_FLG_SYS_MASK_MTXFRS))
	why = REASON("SYS_MASK is 0x%08" PRIx32 " after a completion with"
		     " MTXFRS set by the host: the driver masked it",
		     mask);

done:
    cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* dw1000_tx_fctrl() handed a length past dw1000_tx_get_frame_maxsize()
 * refuses it with DW1000_TX_ERR_FRAME_SIZE and leaves TX_FCTRL as it
 * was: shifted into place, the length would reach the bitrate bits, and
 * held to the maximum, the frame would go out short. An offset past the
 * 10-bit TXBOFFS field is refused the same way. The maximum length
 * itself is written.
 */
static const char *
step_tx_fctrl_refuses_too_long(dw1000_t *dw, struct stub *s)
{
    const size_t max = dw1000_tx_get_frame_maxsize(dw);
    uint32_t     before, after;
    int          rc;

    (void)s;
    if ((rc = dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE)) != 0)
	return REASON("a %d byte frame answered %d, not 0", FRAME_LEN, rc);
    before = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);

    rc = dw1000_tx_fctrl(dw, max + 1, 0, DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("a %zu byte frame, one over the %zu byte maximum,"
		      " answered %d, not DW1000_TX_ERR_FRAME_SIZE (%d)",
		      max + 1, max, rc, DW1000_TX_ERR_FRAME_SIZE);
    after = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);
    if (after != before)
	return REASON("TX_FCTRL went from 0x%08" PRIx32 " to 0x%08" PRIx32
		      " for a refused length", before, after);

    /* An offset past the 10-bit TXBOFFS field, the same way. */
    rc = dw1000_tx_fctrl(dw, FRAME_LEN, 1024, DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("a buffer offset of 1024, one past TXBOFFS, answered"
		      " %d, not DW1000_TX_ERR_FRAME_SIZE (%d)",
		      rc, DW1000_TX_ERR_FRAME_SIZE);
    after = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);
    if (after != before)
	return REASON("TX_FCTRL went from 0x%08" PRIx32 " to 0x%08" PRIx32
		      " for a refused offset", before, after);

    if ((rc = dw1000_tx_fctrl(dw, max, 0, DW1000_TX_IMMEDIATE)) != 0)
	return REASON("a %zu byte frame, the maximum, answered %d, not 0",
		      max, rc);
    after = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);
    if ((after & DW1000_MSK_TX_FCTRL_TFLE_TFLEN) != max)
	return REASON("TX_FCTRL is 0x%08" PRIx32 " for a %zu byte frame",
		      after, max);

    /* Left as the other transmit steps expect it. */
    (void)dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    return NULL;
}

/* A delayed receive recorded over a send, whose DX_TIME has passed by the
 * time the send completes: the chip refuses the delay when the driver
 * enables the receiver for it, and the receiver listens at once. The
 * host, whose dw1000_rx_start() returned 0 long before, is told through
 * rx_error, its status HPDWARN with no receive error bit. A delay still
 * ahead at the completion reports nothing, and waits.
 */
static const char *
step_delayed_rx_over_send_late_reported(dw1000_t *dw, struct stub *s)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const char    *why  = NULL;
    unsigned       pmsc;
    int            pass;

    cfgp->rx_keep_on = 0;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 100;
    pthread_mutex_unlock(&s->lock);

    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    /* Pass 0: the delay passes while the completion is held. Pass 1, the
     * control: the delay is well past the completion. */
    for (pass = 0; pass < 2; pass++) {
	const uint64_t ahead = pass == 0 ? MSEC(10) : MSEC(400);
	int            rc;

	dw1000_txrx_off(dw);
	evt_reset();
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_IMMEDIATE) != 0) {
	    why = "the send was refused";
	    goto done;
	}
	dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + ahead) & mask);
	rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START);
	if (rc != 0) {
	    why = REASON("a delayed rx_start over a send on the air"
			 " answered %d, not 0", rc);
	    goto done;
	}
	if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS)) {
	    why = "no completion for the send";
	    goto done;
	}
	pmsc = sys_state_pmsc(dw);
	if (pass == 0) {
	    if (!evt.rx_error ||
		(evt.rx_error_status != DW1000_FLG_SYS_STATUS_HPDWARN)) {
		why = REASON("rx_error %s (status 0x%08" PRIx32 ", PMSC %u)"
			     " for the completion whose recorded delayed"
			     " receive found its DX_TIME passed, not called"
			     " with HPDWARN alone: the dropped delay went"
			     " unreported",
			     evt.rx_error ? "called" : "not called",
			     evt.rx_error_status, pmsc);
		goto done;
	    }
	    if (pmsc != 5) {
		why = REASON("PMSC reads %u after the late delayed receive,"
			     " not 5 (RX): no fallback to an immediate"
			     " start", pmsc);
		goto done;
	    }
	} else {
	    if (evt.rx_error) {
		why = REASON("rx_error called (status 0x%08" PRIx32 ") for a"
			     " delayed receive still ahead",
			     evt.rx_error_status);
		goto done;
	    }
	    if (pmsc != 3) {
		why = REASON("PMSC reads %u after the completion, not 3"
			     " (RX_WAIT): the receiver did not wait for"
			     " DX_TIME", pmsc);
		goto done;
	    }
	}
    }

done:
    pthread_mutex_lock(&s->lock);
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(dw);
    return why;
}

/*----------------------------------------------------------------------*/
/* Harness                                                              */
/*----------------------------------------------------------------------*/

static bool
stub_start(struct stub *s, const char *path, pthread_t *thread)
{
    struct sockaddr_un addr;

    memset(s, 0, sizeof(*s));
    s->fd = -1;
    pthread_mutex_init(&s->lock, NULL);

    if ((size_t)snprintf(s->path, sizeof(s->path), "%s", path) >=
	sizeof(s->path))
	return false;

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    memcpy(addr.sun_path, s->path, strlen(s->path));

    if ((s->fd = socket(AF_UNIX, SOCK_DGRAM, 0)) < 0)
	return false;
    if (bind(s->fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
	return false;

    return pthread_create(thread, NULL, stub_medium, s) == 0;
}

/* A word whose coarse field is 111 is the output turned off; decoding it
 * as a gain would report a 61 half-dB output from a silent transmitter.
 */
static const char *
step_tx_power_off_sentinel(void)
{
    static const uint32_t off[] = { 0x00E00000, 0xE0E0E0E0, 0x00FF0000 };

    for (size_t i = 0 ; i < sizeof(off) / sizeof(off[0]) ; i++) {
	unsigned got = dw1000_tx_power_to_05db(off[i]);
	if (got != UINT8_MAX)
	    return REASON("0x%08" PRIx32 " decodes to %u half-dB, want the"
			  " off sentinel %u", off[i], got, (unsigned)UINT8_MAX);
    }
    if (dw1000_tx_power_to_05db(0x00000000) != 30)
	return REASON("0x00 decodes to %u half-dB, want 30",
		      (unsigned)dw1000_tx_power_to_05db(0x00000000));
    return NULL;
}

/* With lde_loading off the driver clears LDERUNE, and the chip then
 * posts every good frame with RXFCG and the detect bits but never
 * LDEDONE. That word is also the mark of a frame whose LDE run a TRXOFF
 * cut, and a driver that tests for the cut without asking whether the
 * LDE runs at all reports every frame such a node receives through
 * rx_error, and none through rx_ok.
 */
static const char *
step_lde_off_good_frame(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    status;

    static const struct dw1000_emulation_rx_diagnostics knob = {
	.fp_index = 0x1103, .fp_ampl1 = 0x1104,
    };
    uint64_t    stamp = ~0ull;
    uint16_t    fp_index = 0xFFFF, fp_ampl1 = 0xFFFF;

    cfgp->rx_keep_on  = 0;
    cfgp->lde_loading = 0;
    rearm = false;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    pthread_mutex_unlock(&s->lock);

    dw1000_hardreset(dw);
    if (dw1000_initialise(dw) != 0) {
	why = "dw1000_initialise failed with LDE loading off";
	goto done;
    }
    if (dw1000_configure(dw, &radio) != 0) {
	why = "dw1000_configure failed with LDE loading off";
	goto done;
    }

    /* After the reset, which empties the plans. */
    dw1000_emulation_rx_default(emup,
	&(struct dw1000_emulation_rx_plan){ .diag = knob });

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }

    /* Get it back, and look at the word before the pass does. */
    pthread_mutex_lock(&s->lock);
    s->deliver = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the good frame";
	goto done;
    }
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);

    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	(status & DW1000_FLG_SYS_STATUS_LDEDONE)) {
	why = REASON("status 0x%08" PRIx32 " after the good frame, want"
		     " RXFCG set and LDEDONE clear with LDERUNE clear",
		     status);
	goto done;
    }

    /* No LDE run: RX_STAMP, FP_INDEX and FP_AMPL1 read 0 (DW1000.md),
     * whatever the plan's diagnostics hold.
     */
    _dw1000_reg_read(dw, DW1000_REG_RX_TIME, DW1000_OFF_RX_TIME_RX_STAMP,
		     (uint8_t *)&stamp, 5);
    stamp &= 0xFFFFFFFFFFull;
    fp_index = _dw1000_reg_read16(dw, DW1000_REG_RX_TIME,
				  DW1000_OFF_RX_TIME_FP_INDEX);
    fp_ampl1 = _dw1000_reg_read16(dw, DW1000_REG_RX_TIME,
				  DW1000_OFF_RX_TIME_FP_AMPL1);
    if (stamp != 0 || fp_index != 0 || fp_ampl1 != 0) {
	why = REASON("RX_STAMP 0x%" PRIx64 ", FP_INDEX %u, FP_AMPL1 %u with"
		     " LDERUNE clear, want 0 each", stamp,
		     (unsigned)fp_index, (unsigned)fp_ampl1);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || evt.rx_error)
	why = REASON("rx_ok %d and rx_error %d for a good frame received"
		     " with LDE loading off (status 0x%08" PRIx32 ")",
		     evt.rx_ok ? 1 : 0, evt.rx_error ? 1 : 0, status);

done:
    dw1000_emulation_rx_default(emup, NULL);
    pthread_mutex_lock(&s->lock);
    s->deliver = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(dw);

    /* Back to the configuration main() set up. */
    cfgp->lde_loading = 1;
    dw1000_hardreset(dw);
    if ((dw1000_initialise(dw) != 0 || dw1000_configure(dw, &radio) != 0)
	&& (why == NULL))
	why = "the node could not be set up again with LDE loading on";
    return why;
}

/* The late completion of an abandoned send does not complete the next.
 *
 * Send A is answered and its completion held by the stub; the host
 * turns the transceiver off and starts send B, and only once B has been
 * answered does the stub send A's completion, then B's. A TRXOFF aborts
 * a send, so A's completion is owed to nobody: TXFRS and TX_TIME must
 * come from B's alone, or B ends early with A's timestamp.
 */
static const char *
step_late_completion_not_the_next_send(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint64_t    a_time, b_time, reported;
    unsigned    released;

    pthread_mutex_lock(&s->lock);
    s->deliver          = false;
    s->tx_done_delay_ms = 0;
    s->hold_tx_done     = true;
    s->held_sent        = 0;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send A was refused";
	goto done;
    }
    dw1000_txrx_off(dw);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send B was refused after the TRXOFF";
	goto done;
    }
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS)) {
	why = "no completion for send B";
	goto done;
    }

    pthread_mutex_lock(&s->lock);
    a_time   = s->held_time;
    b_time   = s->tx_done_time;
    released = s->held_sent;
    pthread_mutex_unlock(&s->lock);

    if (released != 1) {
	why = REASON("the stub released %u held completions, want 1",
		     released);
	goto done;
    }
    reported = dw1000_tx_get_rmarker_time(dw);
    if (reported != b_time)
	why = REASON("TX_STAMP is 0x%010" PRIx64 " after send B, want B's"
		     " 0x%010" PRIx64 " (A's late completion carried"
		     " 0x%010" PRIx64 ")", reported, b_time, a_time);

done:
    pthread_mutex_lock(&s->lock);
    s->hold_tx_done = false;
    s->held         = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_txrx_off(dw);
    return why;
}

int
main(void)
{
    char dir[128];
    char sockpath[sizeof(((struct sockaddr_un *)0)->sun_path)];
    struct stub  stub;
    pthread_t    stub_thread;
    rsvc_t      *rsvc;
    struct dw1000_emulation *emulation;
    uint32_t     seed;
    size_t       seedlen = sizeof(seed);
    struct stat  st;
    dw1000_t     dw;

    static struct dw1000_ioline ioline_irq   = { .line = DW1000_IOLINE_IRQ   };
    static struct dw1000_ioline ioline_reset = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t spi;

    static dw1000_config_t config = {
	.spi              = &spi,
	.irq              = &ioline_irq,
	.reset            = &ioline_reset,
	.wakeup           = NULL,
	.leds             = 0,
	.lde_loading      = 1,
	.dblbuff          = TIMING_DBLBUFF,
	.rxauto           = 0,
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	.cb.tx_done       = cb_tx_done,
	.cb.rx_ok         = cb_rx_ok,
	.cb.rx_error      = cb_rx_error,
	.cb.rx_timeout    = cb_rx_timeout,
	.cb.tx_dropped    = cb_tx_dropped,
    };

    setvbuf(stdout, NULL, _IOLBF, 0);
    evt_init();
    signal(SIGALRM, on_alarm);
    alarm(60);

    if (!make_socket_dir("timing", dir, sizeof(dir), sockpath, sizeof(sockpath))) {
	fprintf(stderr, "timing: cannot make a socket directory\n");
	return 1;
    }

    if (!stub_start(&stub, sockpath, &stub_thread)) {
	fprintf(stderr, "timing: cannot start the stub medium: %s\n",
		strerror(errno));
	return 1;
    }

    if ((rsvc = rsvc_open(sockpath, (char *)"timing", NULL)) == NULL) {
	fprintf(stderr, "timing: rsvc_open failed\n");
	return 1;
    }

    /* Before any model exists, which is when a clock may be installed.
     * It runs as real time does until a step freezes it. */
    dw1000_emulation_clock_set(dw1000_emulation_clock_test());

    g_rsvc    = rsvc;
    emulation = dw1000_emulation_create(rsvc, line_cb, NULL);
    emup      = emulation;
    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    if (rsvc_o(rsvc, RSVC_SEED_GET, &seed, &seedlen) < 0) {
	fprintf(stderr, "timing: RSVC_SEED_GET failed\n");
	return 1;
    }

    cfgp = &config;

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0) {
	fprintf(stderr, "timing: dw1000_initialise failed\n");
	return 1;
    }
    if (dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "timing: dw1000_configure failed\n");
	return 1;
    }

    step("sys_time runs",        step_sys_time(&dw, &stub));
    step("tx delayed",           step_tx_delayed(&dw, &stub));
    step("tx antenna delay kept with the send", step_tx_antd_kept(&dw, &stub));
    step("tx delayed, late",     step_tx_delayed_late(&dw, &stub));
    step("tx delayed after late",step_tx_delayed_after_late(&dw, &stub));
    step("tx delayed, flags cleared at the instant",
	 step_tx_delayed_flags_at_instant(&dw, &stub));
    step("tx delayed, two phases",
	 step_tx_delayed_two_phases(&dw, &stub));
    step("tx delayed, TRXOFF between the phases",
	 step_tx_delayed_trxoff_between_phases(&dw, &stub));
    step("tx delayed, TXFRB interrupt",
	 step_tx_delayed_txfrb_interrupt(&dw, &stub));
    step("tx embed timestamp",   step_tx_embed_timestamp(&dw, &stub));
    step("tx lead statistics",   step_tx_lead_stats(&dw, &stub));
    step("tx lead measurement",  step_tx_lead_measure(&dw, &stub));
    step("tx lead measure, busy",step_tx_lead_measure_busy(&dw, &stub));
#if DW1000_HOST_CLOCK
    step("tx lead measure, a whole period held up",
	 step_tx_lead_measure_whole_period(&dw, &stub));
#endif
    step("tx lead, fixed and its lines", step_tx_lead_fixed(&dw, &stub));
    step("tx frame airtime",     step_tx_frame_airtime(&dw, &stub));
    step("tx too-late counters", step_tx_late_counters(&dw, &stub));
    step("tx late, retry disabled", step_tx_late_no_retry(&dw, &stub));
#if DW1000_WITH_PROFILING
    step("tx latency line",      step_tx_latency_format());
#if DW1000_WITH_PROFILING_TXSTRT
    step("tx latency line to TXSTRT", step_tx_latency_to_txstrt_format());
#endif
    step("tx latency saturates", step_tx_latency_saturates(&dw, &stub));
#endif
    step("tx frame length wraps", step_tx_frame_length_wraps(&dw, &stub));
    step("tx frame too long",    step_tx_frame_too_long(&dw, &stub));
    step("macros at their edges", step_macro_edges());
    step("rx frame wait timeout",step_rx_frame_wait_timeout(&dw, &stub));
    step("rx preamble timeout",  step_rx_preamble_timeout(&dw, &stub));
    step("rx frame beats timeout", step_rx_frame_beats_timeout(&dw, &stub));
    step("a late frame is dropped by the round trip",
	 step_late_frame_round_trip(&dw, &stub));
    step("unanswered call",      step_unanswered_call(&dw, &stub));
    step("late reply is dropped", step_late_reply(&dw, &stub));
    step("rx delayed",           step_rx_delayed(&dw, &stub));
    step("rx delayed, late",     step_rx_delayed_late(&dw, &stub));
    step("rx delayed, timeout counts from DX_TIME",
	 step_rx_delayed_timeout(&dw, &stub));
    step("wait4resp auto-rx",    step_wait4resp(&dw, &stub));
    step("tx while busy",        step_tx_while_busy(&dw, &stub));
    step("tx over a stale rx error", step_tx_over_stale_rx_error(&dw, &stub));
    step("rx start beside the completion", step_rx_start_beside_completion(&dw, &stub));
    step("owed reset before auto-rx", step_owed_reset_before_auto_rx(&dw, &stub));
    step("wait4resp survives a stale frame", step_wait4resp_survives_stale_frame(&dw, &stub));
    step("keep-on after a timeout", step_rx_keep_on_after_timeout(&dw, &stub));
    step("keep-on after an error", step_rx_keep_on_after_error(&dw, &stub));
    step("keep-on after a single buffered good frame",
	 step_rx_keep_on_after_good_frame(&dw, &stub));
    step("keep-on after a completion", step_rx_keep_on_after_completion(&dw, &stub));
    step("deferred receive start", step_rx_keep_on_deferred_receive_start(&dw, &stub));
    step("keep-on stops at txrx_off", step_rx_keep_on_stops_at_txrx_off(&dw, &stub));
    step("dropped send is found out", step_dropped_send_found_out(&dw, &stub));
    step("a real send is not called dropped", step_real_send_not_dropped(&dw, &stub));
    step("a second sighting in the same microsecond only suspects",
	 step_second_sighting_same_usec(&dw, &stub));
    step("a dropped start after a consumed completion",
	 step_dropped_start_after_a_consumed_completion(&dw, &stub));
    step("a dropped delayed send, sighted ten seconds on",
	 step_dropped_delayed_found_out_late(&dw, &stub));
    step("a dropped embedding send, sighted ten seconds on",
	 step_dropped_embed_found_out_late(&dw, &stub));
    step("a dropped delayed send, armed past its time",
	 step_dropped_delayed_armed_late(&dw, &stub));
#if DW1000_HOST_CLOCK
    step("a send dated past its DX_TIME is due at once",
	 step_arm_due_at_once(&dw, &stub));
#endif
    step("a temperature read reports that it read",
	 step_temp_read_reports(&dw, &stub));
    step("tx power octets at the ends of the coarse field",
	 step_tx_power_octets(&dw, &stub));
#if DW1000_WITH_TEMP_COMPENSATION
    step("a pulse generator calibration restores TC_PGDELAY and TC_PG_CTRL",
	 step_pg_calibration_restores(&dw, &stub));
#endif
    step("a send needs no idle",  step_send_needs_no_idle(&dw, &stub));
    step("a standing completion is consumed", step_standing_completion_is_consumed(&dw, &stub));
    step("state follows a re-arm from rx_ok", step_state_follows_rearm(&dw, &stub));
    step("a frame beside the completion leaves the state up", step_state_beside_completion(&dw, &stub));
    step("a frame beside the completion leaves a single buffered WAIT4RESP up",
	 step_state_beside_completion_single(&dw, &stub));
    step("the delayed-receive fallback keeps the state", step_delayed_rx_fallback_keeps_state(&dw, &stub));
    step("a refused delayed start is not wanted", step_refused_delayed_start_not_wanted(&dw, &stub));
    step("stop with no flags stops the policy", step_stop_no_flags_stops_policy(&dw, &stub));
    step("a raw start into a listening receiver is dropped and found out", step_raw_start_into_listening_dropped(&dw, &stub));
    {
	step("embedding over NO_AUTO_CRC is refused",
	     step_embed_no_auto_crc_refused(&dw, &stub));
    }
    {
	step("an embedded send with no byte order is refused, not asserted",
	     step_embed_no_byte_order_refused(&dw, &stub));
    }
    step("create/destroy cycles",step_lifecycle(&dw, &stub));
    step("medium vanishes",      step_medium_vanishes(&dw, &stub));
    {
	step("a reconfiguration while listening keeps listening",
	     step_reconfigure_while_listening(&dw, &stub));
    }
    {
	step("a completion overtaken by rx_start is counted",
	     step_completion_overtaken_by_rx_start(&dw, &stub));
    }
    {
	step("a polled delayed-send acknowledgement releases the TX clock",
	     step_polled_delayed_ack_releases_tx_clock(&dw, &stub));
    }
    {
	step("a polled RX timeout acknowledgement resets the receiver",
	     step_polled_rx_timeout_ack_resets_receiver(&dw, &stub));
    }
    {
	step("keep-on listens after a response beside its completion",
	     step_keep_on_response_beside_completion(&dw, &stub));
    }
    {
	step("a delayed send from rx_ok keeps its forced TX clock",
	     step_send_from_rx_ok_keeps_tx_clock(&dw, &stub));
    }
    {
	step("keep-on without tx_done is woken by the completion",
	     step_keep_on_without_tx_done_wakes(&dw, &stub));
    }
    {
	step("a delayed receive over a send keeps its deadline",
	     step_delayed_rx_over_send_keeps_deadline(&dw, &stub));
    }
    {
	step("a refused delayed start ends the keep-on policy",
	     step_refused_delayed_start_ends_keep_on(&dw, &stub));
    }

    {
	step("a reconfiguration over a pending send leaves no send behind",
	     step_reconfigure_over_pending_send(&dw, &stub));
    }
    {
	step("a start recorded over a send survives a response beside its"
	     " completion",
	     step_once_start_response_beside_completion(&dw, &stub));
    }
    {
	step("TXFRS unmasked for an owed restart is masked again",
	     step_wake_masked_after_completion(&dw, &stub));
    }
    {
	step("tx_fctrl refuses a frame too long",
	     step_tx_fctrl_refuses_too_long(&dw, &stub));
    }
    {
	step("a delayed receive over a send that found its time passed is"
	     " reported",
	     step_delayed_rx_over_send_late_reported(&dw, &stub));
    }
    {
	step("an output-off TX_POWER word decodes to the sentinel",
	     step_tx_power_off_sentinel());
    }
    {
	step("a send running past TX_BUFFER is dropped",
	     step_raw_start_past_tx_buffer_dropped(&dw, &stub));
	step("CALSTART clears when the measurement is done",
	     step_pg_calstart_self_clears(&dw, &stub));
	step("with LDE loading off a good frame reaches rx_ok",
	     step_lde_off_good_frame(&dw, &stub));
	step("a read crossing into the next register segment stays in bounds",
	     step_reg_read_crosses_segment(&dw, &stub));
	step("a late completion does not complete the next send",
	     step_late_completion_not_the_next_send(&dw, &stub));
    }

    dw1000_txrx_off(&dw);

    /* Shutdown order, see dw1000/emulation.h.
     * doing it before rsvc_close() is what keeps a deadline from firing
     * into a closed connection.
     */
    /* The three steps, in the order dw1000/emulation.h insists on:
     * stop the model's thread, close the connection (which joins the
     * reader), and only then free the model.
     */
    pthread_mutex_lock(&stub.lock);
    stub.shutdown = true;
    pthread_mutex_unlock(&stub.lock);

    dw1000_emulation_stop(emulation);
    rsvc_close(rsvc);
    dw1000_emulation_destroy(emulation);

    pthread_join(stub_thread, NULL);
    close(stub.fd);

    unlink(sockpath);
    step("cleanup", (rmdir(dir) == 0 && stat(dir, &st) < 0 && errno == ENOENT)
		    ? NULL
		    : REASON("the socket directory %s is still there", dir));

    return failures == 0 ? 0 : 1;
}

// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
