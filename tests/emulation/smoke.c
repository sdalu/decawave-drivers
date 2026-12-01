/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Smoke test for port/emulation: the driver, the register model, and a
 * medium, all three in one process, with no chip and no server to
 * start.
 *
 * The medium is a thread rather than a program because that is the whole
 * point of the exercise: the port has no hardware behind it, so what is
 * left to check is that a node and a medium speaking the protocol of
 * port/emulation/README.md carry a frame between them and agree on its
 * timestamps. The thread binds the server socket, answers every request,
 * and loops the node's own transmitted frame straight back at it, which
 * is enough to drive TX, RX, and a bad FCS through the driver's four
 * callbacks.
 *
 * The IRQ line callback runs on the model's own IRQ thread, once per
 * edge, with no lock held (port/emulation/README.md, Threads), so it may
 * call the driver. The last step does, as a real port's IRQ thread does;
 * the others only signal a condition variable from it and call
 * dw1000_process_events() from the main thread, which is what lets them
 * check the callbacks between two of their own actions.
 *
 * Built a second time with DW1000_WITH_ACCUMULATOR and the model's test
 * hooks (tests/tests-emulation.sh), it reads the accumulator as well:
 * the content a receive plan gives a frame, zeros while the
 * receiver is on, and the frame's content again once a receiver that
 * heard nothing is turned off.
 *
 * One rule the model imposes on any medium:
 *
 *  - the rsvc client blocks on a semaphore for a reply. The wait is
 *    bounded now (rsvc_set_reply_timeout(), five seconds by default), so
 *    a request left unanswered is an error rather than a hang. But
 *    five seconds is a diagnosis, not a schedule, and a node that spends
 *    them has already lost whatever timing it had. So the stub still
 *    answers every type it is sent, with status -1 for one it does not
 *    know, and never by staying silent.
 *
 * The whole run is under alarm(20) for the hangs that remain possible.
 */

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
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
#include "dw1000/emulation.h"
#include "dw1000/osal.h"
#include "rsvc.h"

#include "../common/check.h"
#include "stub.h"



/*----------------------------------------------------------------------*/
/* Frame check sequence                                                 */
/*----------------------------------------------------------------------*/


/*----------------------------------------------------------------------*/
/* The stub medium                                                      */
/*----------------------------------------------------------------------*/

/* One millisecond of the device clock, which is what the fake clock
 * advances by every time it stamps something. Nothing in the test
 * measures a duration; the step only has to be visible and to keep the
 * timestamps ordered.
 */
#define STUB_CLOCK_START        0x0000010000000ull
#define STUB_CLOCK_STEP         63897600ull
#define STUB_CLOCK_MASK         ((1ull << DW1000_TIME_CLOCK_BITS) - 1)

#define STUB_SEED               0x5EEDF00Du

struct stub {
    int      fd;                        /* the bound server socket */
    char     path[sizeof(((struct sockaddr_un *)0)->sun_path)];

    /* Everything below is written by the stub thread and read by the
     * main thread once a step has completed, under this mutex.
     */
    pthread_mutex_t lock;

    uint64_t clock;                     /* 40-bit fake clock */

    uint8_t  frame[DW1000_FRAME_MAXSIZE]; /* the last frame transmitted */
    size_t   framelen;
    bool     ranging;
    bool     have_frame;
    unsigned delivered;                 /* RX deliveries so far */
    bool     malformed;                 /* answer RX_CONFIG with datagrams
                                         * no medium should send, and no
                                         * frame */
    bool     silent;                    /* answer RX_CONFIG and deliver
                                         * nothing: a receiver that hears
                                         * no frame */

    struct sockaddr_un peer;            /* who sent RSVC_OPEN last */
    socklen_t          peerlen;         /* 0 until one has */

    uint64_t tx_done_time;              /* what the last TX_DONE carried */
    uint64_t rx_time;                   /* ... and the last RX */
};

/* Take the clock's current value and move it on. */
static uint64_t
stub_stamp(struct stub *s)
{
    uint64_t now = s->clock;
    s->clock = (s->clock + STUB_CLOCK_STEP) & STUB_CLOCK_MASK;
    return now;
}

/* Interrupt datagrams the protocol does not allow: too short to hold the
 * type, an RX that stops inside its header, an RX with a one-byte frame
 * (no room for the FCS), an RX whose frame is longer than the model's
 * packet carries, and a TX_DONE without its timestamp. The node has to
 * drop each and carry on.
 */
static void
stub_send_malformed(struct stub *s, const struct sockaddr_un *peer,
		    socklen_t peerlen)
{
    struct dw1000_driver_iopkt pkt;
    const size_t frame_off = offsetof(struct dw1000_driver_iopkt, rx.frame);
    size_t big = sizeof(pkt.rx.frame) + 1;

    memset(&pkt, 0, sizeof(pkt));
    pkt.type = DW1000_RSVC_RX;

    /* Nothing at all, then the id without the type */
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, NULL, 0);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, DW1000_DRIVER_PKT_HDRLEN - 1);

    /* The type and no body, then a body that stops before the frame */
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, DW1000_DRIVER_PKT_HDRLEN);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, frame_off);

    /* A frame shorter than its FCS */
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, frame_off + 1);

    /* A frame longer than the packet holds, when the medium can carry
     * one: its payload is capped by RSVC_DATA_MAXLEN.
     */
    if (frame_off + big <= RSVC_DATA_MAXLEN) {
	uint8_t buf[RSVC_DATA_MAXLEN];

	memset(buf, 0, sizeof(buf));
	memcpy(buf, &pkt, frame_off);
	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		  RSVC_HDR_FLG_INTERRUPT, buf, frame_off + big);
    }

    /* A completion that stops before its timestamp */
    pkt.type = DW1000_RSVC_TX_DONE;
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, DW1000_DRIVER_PKT_HDRLEN);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt,
	      offsetof(struct dw1000_driver_iopkt, tx_done.timestamp) + 4);

    /* A type nobody defined */
    pkt.type = 0xee;
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &pkt, DW1000_DRIVER_PKT_HDRLEN);
}

/* An RSVC_UWB_IO request: TX, which the stub completes and remembers,
 * or RX_CONFIG, which hands the remembered frame back.
 */
static void
stub_uwb_io(struct stub *s, const struct sockaddr_un *peer, socklen_t peerlen,
	    uint64_t id, const uint8_t *payload, size_t paylen)
{
    struct dw1000_driver_iopkt in, out;

    /* Copied out of the datagram rather than cast onto it: the payload
     * starts 11 bytes into the buffer, so a pointer into it would be a
     * misaligned pointer to a packed struct.
     */
    memset(&in, 0, sizeof(in));
    memcpy(&in, payload, paylen < sizeof(in) ? paylen : sizeof(in));

    switch (in.type) {
    case DW1000_RSVC_TX: {
	size_t framelen = paylen -
	    offsetof(struct dw1000_driver_iopkt, tx.frame);
	uint64_t stamp;

	pthread_mutex_lock(&s->lock);
	memcpy(s->frame, in.tx.frame, framelen);
	s->framelen   = framelen;
	s->ranging    = (in.tx.flags & DW1000_RSVC_FLG_RANGING) != 0;
	s->have_frame = true;

	/* The port asserts that TX_STAMP minus its own TX_ANTD lands on a
	 * 512-tick boundary, so the rounding happens before the antenna
	 * delay the node supplied is added back on.
	 */
	stamp = (DW1000_CLOCK_ROUNDUP(stub_stamp(s)) + in.tx.antenna_delay)
	        & STUB_CLOCK_MASK;
	s->tx_done_time = stamp;
	pthread_mutex_unlock(&s->lock);

	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

	memset(&out, 0, sizeof(out));
	out.drvid             = in.drvid;
	out.type              = DW1000_RSVC_TX_DONE;
	out.tx_done.timestamp = stamp;
	out.tx_done.seq       = in.tx.seq;
	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		  RSVC_HDR_FLG_INTERRUPT, &out,
		  offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
		  sizeof(out.tx_done.seq));
	break;
    }

    case DW1000_RSVC_RX_CONFIG: {
	bool     deliver;
	size_t   framelen = 0;
	uint64_t stamp    = 0;

	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

	pthread_mutex_lock(&s->lock);
	deliver = s->malformed;
	pthread_mutex_unlock(&s->lock);
	if (deliver) {
	    stub_send_malformed(s, peer, peerlen);
	    break;
	}

	memset(&out, 0, sizeof(out));
	pthread_mutex_lock(&s->lock);
	deliver = s->have_frame && !s->silent;
	if (deliver) {
	    s->delivered++;
	    /* The second frame this medium ever delivers is delivered
	     * damaged, so that the driver's rx_error path is walked as
	     * well as its rx_ok one.
	     */
	    if (s->delivered == 2)
		s->frame[s->framelen - 1] ^= 0xFF;

	    framelen = s->framelen;
	    stamp    = stub_stamp(s);
	    s->rx_time = stamp;

	    /* The RX interrupt carries no node-local pointer, and the
	     * ranging flag is the sender's, echoed back.
	     */
	    out.drvid        = 0;
	    out.type         = DW1000_RSVC_RX;
	    out.rx.flags     = s->ranging ? DW1000_RSVC_FLG_RANGING : 0;
	    out.rx.timestamp = stamp;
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
	if ((size_t)n < sizeof(hdr)) {
	    fprintf(stderr, "stub: short datagram (%zd bytes)\n", n);
	    continue;
	}

	memcpy(&hdr, buf, sizeof(hdr));
	payload = buf + sizeof(hdr);
	paylen  = (size_t)n - sizeof(hdr);

	/* The nickname sits between the header and the payload, and only
	 * RSVC_OPEN carries one. Nothing here looks a node up, so it is
	 * stepped over rather than read.
	 */
	if (hdr.flags & RSVC_HDR_FLG_INCLUDE_NICKNAME) {
	    size_t nicklen = strnlen((char *)payload, paylen);
	    if (nicklen < paylen)
		nicklen++;              /* the NUL */
	    payload += nicklen;
	    paylen  -= nicklen;
	}

	switch (hdr.type) {
	case RSVC_OPEN:
	    pthread_mutex_lock(&s->lock);
	    s->peer    = peer;
	    s->peerlen = peerlen;
	    pthread_mutex_unlock(&s->lock);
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

	case RSVC_CLOSE:
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    running = false;
	    break;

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

/* What the four callbacks saw. They are called by
 * dw1000_process_events() on the main thread, so only the interrupt flag
 * crosses a thread and only it needs the mutex; in the last step on the
 * IRQ thread, the main thread then waiting on direct.lock until it is
 * done.
 */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake;
    bool            irq;

    bool     tx_done;
    uint32_t tx_done_status;

    bool     rx_ok;
    uint32_t rx_ok_status;
    size_t   rx_ok_length;
    bool     rx_ok_ranging;

    bool     rx_error;
    uint32_t rx_error_status;

    /* rx_bad_frame: what it was handed and what it could read there,
     * and the order the two receive-error callbacks ran in.
     */
    bool     rx_bad;
    uint32_t rx_bad_status;
    size_t   rx_bad_length;
    uint8_t  rx_bad_data[DW1000_FRAME_MAXSIZE];
    uint64_t rx_bad_stamp;
    unsigned seq;
    unsigned rx_bad_seq;
    unsigned rx_error_seq;

    bool     rx_timeout;
    uint32_t rx_timeout_status;
} evt = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .wake = PTHREAD_COND_INITIALIZER,
};

static void
cb_tx_done(dw1000_t *dw, uint32_t status)
{
    (void)dw;
    evt.tx_done        = true;
    evt.tx_done_status = status;
}

/* The driver has no lock of its own, so a node that calls it from the
 * line callback and from its own thread serialises the two: held around
 * every driver call either thread makes while the line callback runs the
 * driver (step_rx_from_line_callback()). rx_ok's re-enable runs inside
 * the line callback's pass, which already holds it. Not direct.lock,
 * which rx_ok takes from inside that pass.
 */
static pthread_mutex_t driver_lock = PTHREAD_MUTEX_INITIALIZER;

/* The line callback's second mode, for step_rx_from_line_callback(): it
 * runs the driver itself, as a real port's IRQ thread does, and rx_ok
 * re-enables the receiver once from inside that pass. Guarded by
 * direct.lock: the step's thread arms it and the line callback runs it.
 */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t  done;
    dw1000_t       *dw;         /* non-null while the step runs */
    unsigned        passes;     /* dw1000_process_events() returned */
    unsigned        frames;     /* rx_ok calls in this mode */
    bool            rearmed;    /* the re-enable from rx_ok returned */
    int             rearm_rc;   /* ... with this */
} direct = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .done = PTHREAD_COND_INITIALIZER,
};

static bool
direct_on(void)
{
    pthread_mutex_lock(&direct.lock);
    bool on = direct.dw != NULL;
    pthread_mutex_unlock(&direct.lock);
    return on;
}

/* The first frame re-enables the receiver, the medium answering that
 * RX_CONFIG with the second frame; the second does nothing more, so the
 * exchange ends there.
 */
static void
direct_frame(dw1000_t *dw)
{
    pthread_mutex_lock(&direct.lock);
    unsigned n = ++direct.frames;
    pthread_mutex_unlock(&direct.lock);

    if (n == 1) {
	int rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);

	pthread_mutex_lock(&direct.lock);
	direct.rearmed  = true;
	direct.rearm_rc = rc;
	pthread_mutex_unlock(&direct.lock);
    }
    pthread_cond_broadcast(&direct.done);
}

static void
cb_rx_ok(dw1000_t *dw, uint32_t status, size_t length, bool ranging)
{
    evt.rx_ok         = true;
    evt.rx_ok_status  = status;
    evt.rx_ok_length  = length;
    evt.rx_ok_ranging = ranging;

    if (direct_on())
	direct_frame(dw);
}

static void
cb_rx_error(dw1000_t *dw, uint32_t status)
{
    (void)dw;
    evt.rx_error        = true;
    evt.rx_error_status = status;
    evt.rx_error_seq    = ++evt.seq;
}

static void
cb_rx_bad_frame(dw1000_t *dw, uint32_t status, size_t length)
{
    evt.rx_bad        = true;
    evt.rx_bad_status = status;
    evt.rx_bad_length = length;
    evt.rx_bad_seq    = ++evt.seq;
    if (length <= sizeof(evt.rx_bad_data))
	dw1000_rx_read_frame_data(dw, evt.rx_bad_data, length, 0);
    evt.rx_bad_stamp  = dw1000_rx_get_rmarker_time(dw);
}

static void
cb_rx_timeout(dw1000_t *dw, uint32_t status)
{
    (void)dw;
    evt.rx_timeout        = true;
    evt.rx_timeout_status = status;
}

/* The model calls this on its IRQ thread, once per edge. It says that
 * something happened, or in the last step runs the driver itself.
 */
static void
line_cb(int line, void *args)
{
    (void)args;

    if (line != DW1000_IOLINE_IRQ)
	return;

    pthread_mutex_lock(&direct.lock);
    dw1000_t *dw = direct.dw;
    pthread_mutex_unlock(&direct.lock);
    if (dw != NULL) {
	pthread_mutex_lock(&driver_lock);
	dw1000_process_events(dw);
	pthread_mutex_unlock(&driver_lock);

	pthread_mutex_lock(&direct.lock);
	direct.passes++;
	pthread_cond_broadcast(&direct.done);
	pthread_mutex_unlock(&direct.lock);
	return;
    }

    pthread_mutex_lock(&evt.lock);
    evt.irq = true;
    pthread_cond_signal(&evt.wake);
    pthread_mutex_unlock(&evt.lock);
}

static struct dw1000_emulation *emup;      /* for the drain below */

#define DRAIN_TIMEOUT_MS 2000

/* Forget what the callbacks recorded, before the step that will fill it
 * in again. The interrupt flag goes too: a step waits for the interrupt
 * its own action raises. The line callback runs after the call that
 * raised the edge has returned, so the edges already raised are
 * delivered first, or one the previous action raised would land after
 * the clear and pass for one of the next action's.
 */
static void
evt_reset(void)
{
    if ((emup != NULL) && !dw1000_emulation_irq_drain(emup, DRAIN_TIMEOUT_MS))
	fprintf(stderr, "smoke: the line callback did not drain in %d ms\n",
		DRAIN_TIMEOUT_MS);

    pthread_mutex_lock(&evt.lock);
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    evt.tx_done    = false;
    evt.rx_ok      = false;
    evt.rx_error   = false;
    evt.rx_bad     = false;
    evt.seq        = 0;
    evt.rx_timeout = false;
}

/* Wait for the line callback, then do what a real node would do from its
 * own thread: process the events, which is what calls the callbacks.
 */
static bool
wait_irq(dw1000_t *dw, unsigned timeout_ms)
{
    struct timespec deadline;
    bool got;

    clock_gettime(CLOCK_REALTIME, &deadline);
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

    if (got)
	dw1000_process_events(dw);

    return got;
}


/*----------------------------------------------------------------------*/
/* Steps                                                                */
/*----------------------------------------------------------------------*/

#define PAYLOAD_LEN     20
#define FRAME_LEN       (PAYLOAD_LEN + DW1000_CRC_LENGTH)
#define IRQ_TIMEOUT_MS  2000

static const uint8_t payload[PAYLOAD_LEN] = {
    0x41, 0x88, 0x00, 0xcf, 0xbc, 0x01, 0x00, 0x02, 0x00, 0x2a,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99,
};

static const char *
step_tx(dw1000_t *dw, struct stub *s)
{
    uint8_t  frame[DW1000_FRAME_MAXSIZE];
    size_t   framelen;
    uint64_t sent, reported;
    uint16_t fcs, want;

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "dw1000_tx_send did not start the transmission";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the transmission";
    if (!evt.tx_done)
	return "the tx_done callback was not called";
    if (!(evt.tx_done_status & DW1000_FLG_SYS_STATUS_TXFRS))
	return REASON("TXFRS not in the tx_done status (0x%08" PRIx32 ")",
		      evt.tx_done_status);

    pthread_mutex_lock(&s->lock);
    framelen = s->framelen;
    memcpy(frame, s->frame, framelen);
    sent = s->tx_done_time;
    pthread_mutex_unlock(&s->lock);

    reported = dw1000_tx_get_rmarker_time(dw);
    if (reported != sent)
	return REASON("TX_STAMP is 0x%010" PRIx64 ", the medium sent"
		      " 0x%010" PRIx64, reported, sent);

    if (framelen != FRAME_LEN)
	return REASON("the medium saw %zu frame bytes, want %d",
		      framelen, FRAME_LEN);
    if (memcmp(frame, payload, PAYLOAD_LEN) != 0)
	return "the frame the medium saw is not the payload";

    /* The chip appends the FCS, the driver never sees it: so it is the
     * model's work that is being checked here.
     */
    fcs  = (uint16_t)frame[PAYLOAD_LEN] |
	   ((uint16_t)frame[PAYLOAD_LEN + 1] << 8);
    want = crc16_ccitt(payload, PAYLOAD_LEN);
    if (fcs != want)
	return REASON("FCS is 0x%04" PRIx16 ", want 0x%04" PRIx16, fcs, want);

    return NULL;
}

static const char *
step_rx_good(dw1000_t *dw, struct stub *s)
{
    uint8_t  data[PAYLOAD_LEN];
    uint64_t sent, reported;

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the reception";
    if (!evt.rx_ok)
	return "the rx_ok callback was not called";
    if (evt.rx_ok_length != FRAME_LEN)
	return REASON("rx_ok reports %zu bytes, want %d",
		      evt.rx_ok_length, FRAME_LEN);
    if (evt.rx_ok_ranging)
	return "rx_ok reports a ranging frame";

    dw1000_rx_read_frame_data(dw, data, sizeof(data), 0);
    if (memcmp(data, payload, PAYLOAD_LEN) != 0)
	return "the frame read back is not the one that was sent";

    pthread_mutex_lock(&s->lock);
    sent = s->rx_time;
    pthread_mutex_unlock(&s->lock);

    reported = dw1000_rx_get_rmarker_time(dw);
    if (reported != sent)
	return REASON("RX_STAMP is 0x%010" PRIx64 ", the medium sent"
		      " 0x%010" PRIx64, reported, sent);

    return NULL;
}

/* The second frame the medium delivers is damaged in its stored copy
 * (stub_uwb_io), and stays so: the frame the medium holds is then the
 * payload, its FCS and the last FCS byte inverted, for this step and for
 * the next one, which delivers it again.
 */
static uint8_t bad_frame[FRAME_LEN];
static uint32_t bad_status;

static const char *
step_rx_bad_crc(dw1000_t *dw, struct stub *s)
{
    uint64_t sent;

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the damaged frame";
    if (evt.rx_ok)
	return "the rx_ok callback was called for a damaged frame";
    if (!evt.rx_error)
	return "the rx_error callback was not called";
    if (!(evt.rx_error_status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the rx_error status (0x%08" PRIx32 ")",
		      evt.rx_error_status);

    if (!evt.rx_bad)
	return "the rx_bad_frame callback was not called";
    if (evt.rx_bad_seq >= evt.rx_error_seq)
	return "rx_bad_frame did not run before rx_error";
    if (evt.rx_bad_status != evt.rx_error_status)
	return REASON("rx_bad_frame got status 0x%08" PRIx32 ", rx_error"
		      " got 0x%08" PRIx32,
		      evt.rx_bad_status, evt.rx_error_status);
    if (evt.rx_bad_length != FRAME_LEN)
	return REASON("rx_bad_frame reports %zu bytes, want %d",
		      evt.rx_bad_length, FRAME_LEN);

    pthread_mutex_lock(&s->lock);
    memcpy(bad_frame, s->frame, FRAME_LEN);
    sent = s->rx_time;
    pthread_mutex_unlock(&s->lock);

    if (memcmp(evt.rx_bad_data, bad_frame, FRAME_LEN) != 0)
	return "the frame read in rx_bad_frame is not the one the medium"
	       " sent, FCS included";
    if (memcmp(bad_frame, payload, PAYLOAD_LEN) != 0 ||
	bad_frame[FRAME_LEN - 1] ==
	    (uint8_t)(crc16_ccitt(payload, PAYLOAD_LEN) >> 8))
	return "the medium's frame is not the payload with a damaged FCS";
    if (evt.rx_bad_stamp != sent)
	return REASON("RX_STAMP read in rx_bad_frame is 0x%010" PRIx64
		      ", the medium sent 0x%010" PRIx64,
		      evt.rx_bad_stamp, sent);

    bad_status = evt.rx_error_status;
    return NULL;
}

/* With the callback NULL the same damaged frame reaches rx_error alone,
 * with the word it had before.
 */
static const char *
step_rx_bad_crc_no_callback(dw1000_t *dw, struct stub *s, dw1000_config_t *cfg)
{
    (void)s;

    cfg->cb.rx_bad_frame = NULL;
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the damaged frame";
    if (evt.rx_ok)
	return "the rx_ok callback was called for a damaged frame";
    if (evt.rx_bad)
	return "rx_bad_frame ran with the callback NULL";
    if (!evt.rx_error)
	return "the rx_error callback was not called";
    if (evt.seq != 1)
	return REASON("%u callbacks ran, want rx_error alone", evt.seq);
    if (evt.rx_error_status != bad_status)
	return REASON("rx_error got 0x%08" PRIx32 " with the callback NULL,"
		      " 0x%08" PRIx32 " with it", evt.rx_error_status,
		      bad_status);

    return NULL;
}

/* Datagrams a medium should never send, while the receiver is on: the
 * node must survive them, raise no reception, and still take the good
 * frame that follows.
 */
static const char *
step_rx_malformed(dw1000_t *dw, struct stub *s)
{
    uint32_t st;
    const uint32_t rxflags = DW1000_FLG_SYS_STATUS_RXDFR |
			     DW1000_FLG_SYS_STATUS_RXFCG |
			     DW1000_FLG_SYS_STATUS_RXFCE;

    pthread_mutex_lock(&s->lock);
    s->malformed = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";

    /* The datagrams are all delivered by the time the interrupt wait
     * gives up; none of them may have raised one.
     */
    if (wait_irq(dw, 300))
	return "a malformed datagram raised an interrupt";
    if (evt.rx_ok || evt.rx_error)
	return "a malformed datagram was reported as a reception";
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & rxflags)
	return REASON("a malformed datagram set reception flags"
		      " (SYS_STATUS 0x%08" PRIx32 ")", st);

    /* The damaged delivery of step_rx_bad_crc flipped a byte of the
     * stored frame for good; flipping it back makes the next one good.
     */
    pthread_mutex_lock(&s->lock);
    s->malformed = false;
    s->frame[s->framelen - 1] ^= 0xFF;
    pthread_mutex_unlock(&s->lock);

    /* Back to the good frame on the same node */
    dw1000_txrx_off(dw);
    return step_rx_good(dw, s);
}

static const char *
step_tx_ranging(dw1000_t *dw, struct stub *s)
{
    bool ranging;

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RANGING) != 0)
	return "dw1000_tx_send did not start the transmission";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the transmission";
    if (!evt.tx_done)
	return "the tx_done callback was not called";

    pthread_mutex_lock(&s->lock);
    ranging = s->ranging;
    pthread_mutex_unlock(&s->lock);
    if (!ranging)
	return "the medium was not told the frame was a ranging one";

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the reception";
    if (!evt.rx_ok)
	return "the rx_ok callback was not called";
    if (!evt.rx_ok_ranging)
	return "rx_ok does not report a ranging frame";

    return NULL;
}

/* Wait on direct.done, with direct.lock held, until *count reaches want
 * or the absolute CLOCK_REALTIME deadline passes. Whether it did.
 */
static bool
direct_wait(const unsigned *count, unsigned want,
	    const struct timespec *deadline)
{
    while (*count < want) {
	if (pthread_cond_timedwait(&direct.done, &direct.lock,
				   deadline) != 0)
	    break;
    }
    return *count >= want;
}

static void
deadline_in(struct timespec *ts, unsigned ms)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec  += ms / 1000;
    ts->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
	ts->tv_sec  += 1;
	ts->tv_nsec -= 1000000000L;
    }
}

/* The line callback runs the driver itself, and rx_ok re-enables the
 * receiver from inside that pass: a driver call that waits on the medium
 * (RX_CONFIG), made from the thread the line callback runs on. Both
 * frames must reach rx_ok within the bound. A callback on the rsvc
 * reader thread cannot do it, the reader being the only thread that
 * reads the reply; the bound then runs out, and the step waits for the
 * stuck pass to come back (rsvc's reply timeout) before it reports, so
 * that nothing runs the driver beside the steps that follow.
 */
#define DIRECT_TIMEOUT_MS       3000
#define DIRECT_SETTLE_MS        8000

static const char *
step_rx_from_line_callback(dw1000_t *dw, struct stub *s)
{
    struct timespec deadline;
    const char     *why = NULL;
    (void)s;

    evt_reset();
    pthread_mutex_lock(&direct.lock);
    direct.dw       = dw;
    direct.passes   = 0;
    direct.frames   = 0;
    direct.rearmed  = false;
    direct.rearm_rc = 0;
    pthread_mutex_unlock(&direct.lock);

    pthread_mutex_lock(&driver_lock);
    int rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    pthread_mutex_unlock(&driver_lock);
    if (rc != 0) {
	pthread_mutex_lock(&direct.lock);
	direct.dw = NULL;
	pthread_mutex_unlock(&direct.lock);
	return "dw1000_rx_start did not start the reception";
    }

    deadline_in(&deadline, DIRECT_TIMEOUT_MS);
    pthread_mutex_lock(&direct.lock);
    if (!direct_wait(&direct.frames, 2, &deadline) ||
	!direct_wait(&direct.passes, 2, &deadline)) {
	why = REASON("within %d ms of a driver call made from the line"
		     " callback: %u rx_ok, %u pass(es) returned, the"
		     " re-enable from rx_ok %s; want 2, 2, returned 0",
		     DIRECT_TIMEOUT_MS, direct.frames, direct.passes,
		     direct.rearmed ? "returned" : "still blocked");
	deadline_in(&deadline, DIRECT_SETTLE_MS);
	(void)direct_wait(&direct.passes, direct.frames, &deadline);
    } else if (direct.rearm_rc != 0) {
	why = REASON("dw1000_rx_start from rx_ok returned %d",
		     direct.rearm_rc);
    }
    direct.dw = NULL;
    pthread_mutex_unlock(&direct.lock);

    return why;
}

/* Whether the driver's eight values are @p want, field by field. */
static bool
rxdiag_is(const dw1000_rxdiag_t *got,
	  const struct dw1000_emulation_rx_diagnostics *want)
{
    return got->rxpacc       == want->rxpacc       &&
	   got->rxpacc_nosat == want->rxpacc_nosat &&
	   got->fp_index     == want->fp_index     &&
	   got->fp_ampl1     == want->fp_ampl1     &&
	   got->fp_ampl2     == want->fp_ampl2     &&
	   got->fp_ampl3     == want->fp_ampl3     &&
	   got->std_noise    == want->std_noise    &&
	   got->cir_pwr      == want->cir_pwr;
}

/* One reception of the frame the medium holds, which must reach rx_ok
 * with @p want as its diagnostics. */
static const char *
rx_plan_frame(dw1000_t *dw, const char *which,
	      const struct dw1000_emulation_rx_diagnostics *want)
{
    dw1000_rxdiag_t got;

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return REASON("dw1000_rx_start refused the %s frame", which);
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.rx_ok || evt.rx_error)
	return REASON("the %s frame did not reach rx_ok alone", which);
    dw1000_rx_get_diagnostics(dw, &got);
    if (!rxdiag_is(&got, want))
	return REASON("the %s frame reports rxpacc %u fp_index %u cir_pwr"
		      " %u, want %u %u %u", which, (unsigned)got.rxpacc,
		      (unsigned)got.fp_index, (unsigned)got.cir_pwr,
		      (unsigned)want->rxpacc, (unsigned)want->fp_index,
		      (unsigned)want->cir_pwr);
    return NULL;
}

/* Receive plans, one per frame: two queued, a PHY header failure then a
 * set of diagnostics, and a default with other diagnostics. Three
 * frames: the first fails in its PHY header, the second reports the
 * queued diagnostics, the third the default's. Every field differs
 * between the two sets, so a frame given the wrong plan cannot pass. */
#if defined(DW1000_EMULATION_TEST_HOOKS)
/* An edge held back: the frame completes, RXFCG stands in SYS_STATUS, and
 * no interrupt reaches the node until the hold is cleared; then exactly
 * the held edge arrives and rx_ok runs.
 */
static const char *
step_irq_hold(dw1000_t *dw, struct stub *s)
{
    const char *why = NULL;
    uint32_t    st  = 0;

    (void)s;
    evt_reset();
    dw1000_emulation_irq_hold(emup, true);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto out;
    }
    for (int i = 0; i < 2000; i++) {
	st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
	if (st & DW1000_FLG_SYS_STATUS_RXFCG)
	    break;
	usleep(1000);
    }
    if (!(st & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("the frame did not complete (SYS_STATUS 0x%08" PRIx32 ")",
		     st);
	goto out;
    }
    if (wait_irq(dw, 100)) {
	why = "an interrupt arrived while the line was held";
	goto out;
    }
    dw1000_emulation_irq_hold(emup, false);
    if (!wait_irq(dw, IRQ_TIMEOUT_MS)) {
	why = "no interrupt once the hold was cleared";
	goto out;
    }
    if (!evt.rx_ok)
	why = "the held edge did not lead to rx_ok";
 out:
    dw1000_emulation_irq_hold(emup, false);
    return why;
}
#endif

static const char *
step_rx_plans_per_frame(dw1000_t *dw, struct stub *s)
{
    static const struct dw1000_emulation_rx_diagnostics queued = {
	.rxpacc   = 0x301, .rxpacc_nosat = 0x302,
	.fp_index = 0x3303, .fp_ampl1 = 0x3304, .fp_ampl2 = 0x3305,
	.fp_ampl3 = 0x3306, .std_noise = 0x3307, .cir_pwr = 0x3308,
    };
    static const struct dw1000_emulation_rx_diagnostics standing = {
	.rxpacc   = 0x401, .rxpacc_nosat = 0x402,
	.fp_index = 0x4403, .fp_ampl1 = 0x4404, .fp_ampl2 = 0x4405,
	.fp_ampl3 = 0x4406, .std_noise = 0x4407, .cir_pwr = 0x4408,
    };
    const char *why = NULL;

    /* A good frame for the medium to deliver on every receive. */
    pthread_mutex_lock(&s->lock);
    s->silent = false;
    pthread_mutex_unlock(&s->lock);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "dw1000_tx_send did not start the transmission";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the frame to receive was not sent";

    dw1000_emulation_rx_default(emup,
	&(struct dw1000_emulation_rx_plan){ .diag = standing });
    dw1000_emulation_rx_next(emup,
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    dw1000_emulation_rx_next(emup,
	&(struct dw1000_emulation_rx_plan){ .diag = queued });

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start refused the first frame";
	goto done;
    }
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || evt.rx_ok || !evt.rx_error ||
	!(evt.rx_error_status & DW1000_FLG_SYS_STATUS_RXPHE)) {
	why = REASON("the first frame did not fail in its PHY header"
		     " (rx_ok %d, rx_error %d, status 0x%08" PRIx32 ")",
		     evt.rx_ok ? 1 : 0, evt.rx_error ? 1 : 0,
		     evt.rx_error_status);
	goto done;
    }
    if ((why = rx_plan_frame(dw, "second", &queued)) != NULL)
	goto done;
    why = rx_plan_frame(dw, "third", &standing);

done:
    dw1000_emulation_rx_default(emup, NULL);
    return why;
}


#if DW1000_WITH_ACCUMULATOR
/*----------------------------------------------------------------------*/
/* The accumulator                                                      */
/*----------------------------------------------------------------------*/

/* What the bench measured of the accumulator, and the model follows: it
 * reads as zeros while the receiver is on, as the last frame's CIR once
 * it is off, and a receiver enabled and turned off again with nothing
 * received leaves that CIR in place. The content is the default receive
 * plan's (dw1000_emulation_rx_default()), which only a frame copies in,
 * so a plan changed with no frame since does not show.
 *
 * Read through the driver, so that the dummy octet the chip puts at the
 * head of every accumulator read is the model's to add and the driver's
 * to drop: data[0] is the octet at the index asked for.
 */
static uint8_t acc_frame[DW1000_LEN_ACC_MEM];   /* the frame's CIR     */
static uint8_t acc_later[DW1000_LEN_ACC_MEM];   /* given with no frame */

/* Every octet different from its neighbours and the first ones not
 * zero, so that a read shifted by one, or one that returned zeros,
 * cannot pass. */
static void
acc_pattern(uint8_t *cir, unsigned salt)
{
    for (size_t i = 0; i < DW1000_LEN_ACC_MEM; i++)
	cir[i] = (uint8_t)(i * 7u + salt);
}

/* The whole accumulator, compared with @p want, or with zeros when
 * @p want is NULL. */
static const char *
acc_read_whole(dw1000_t *dw, const uint8_t *want)
{
    static uint8_t buf[DW1000_LEN_ACC_MEM + 1];
    size_t n;

    memset(buf, 0xee, sizeof(buf));
    n = dw1000_rx_read_accumulator(dw, 0, buf, sizeof(buf));
    if (n != DW1000_LEN_ACC_MEM)
	return REASON("read %zu octets, want %d", n, DW1000_LEN_ACC_MEM);
    for (size_t i = 0; i < DW1000_LEN_ACC_MEM; i++) {
	uint8_t w = want != NULL ? want[i] : 0;

	if (buf[i] != w)
	    return REASON("octet %zu is 0x%02x, want 0x%02x", i, buf[i], w);
    }
    return NULL;
}

/* A frame sent, so that the medium holds a good one, then received:
 * with the receiver off again (single buffered), the accumulator is the
 * plan's content, whole and through a window. */
static const char *
step_acc_after_frame(dw1000_t *dw, struct stub *s)
{
    uint8_t     win[9];
    const char *why;

    acc_pattern(acc_frame, 3);
    dw1000_emulation_rx_default(emup, &(struct dw1000_emulation_rx_plan){
	.accumulator = acc_frame, .accumulator_len = sizeof(acc_frame) });

    pthread_mutex_lock(&s->lock);
    s->silent = false;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "dw1000_tx_send did not start the transmission";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the frame to receive was not sent";

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(dw, IRQ_TIMEOUT_MS) || !evt.rx_ok)
	return "the frame was not received";

    if ((why = acc_read_whole(dw, acc_frame)) != NULL)
	return why;

    /* A window in the middle: the dummy octet dropped there too. */
    memset(win, 0xee, sizeof(win));
    if (dw1000_rx_read_accumulator(dw, 1000, win, sizeof(win)) != 8)
	return "a window of 8 octets did not read 8";
    if (memcmp(win, &acc_frame[1000], 8) != 0)
	return REASON("the window at 1000 reads 0x%02x..., want 0x%02x...",
		      win[0], acc_frame[1000]);
    return NULL;
}

/* The receiver on, nothing heard: the accumulator reads as zeros. */
static const char *
step_acc_receiver_on(dw1000_t *dw, struct stub *s)
{
    pthread_mutex_lock(&s->lock);
    s->silent = true;
    pthread_mutex_unlock(&s->lock);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    return acc_read_whole(dw, NULL);
}

/* The same receiver turned off with nothing received, the plan changed
 * meanwhile: the accumulator is the frame's CIR still. */
static const char *
step_acc_enable_then_off(dw1000_t *dw, struct stub *s)
{
    const char *why;

    acc_pattern(acc_later, 91);
    dw1000_emulation_rx_default(emup, &(struct dw1000_emulation_rx_plan){
	.accumulator = acc_later, .accumulator_len = sizeof(acc_later) });
    dw1000_txrx_off(dw);
    why = acc_read_whole(dw, acc_frame);

    pthread_mutex_lock(&s->lock);
    s->silent = false;
    pthread_mutex_unlock(&s->lock);
    dw1000_emulation_rx_default(emup, NULL);
    return why;
}
#endif

/* RSTn is released, never set: only dw1000_hardreset() resets the model.
 * TX_FCTRL is non-zero after a reset. */
static const char *
step_hardreset(dw1000_t *dw)
{
    _dw1000_reg_write32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE, 0);
    _dw1000_ioline_set(dw->config->reset);
    if (_dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE) != 0)
	return "a plain set of the reset line reset the model";

    dw1000_hardreset(dw);
    if (_dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE) == 0)
	return "dw1000_hardreset did not reset the model";
    return NULL;
}


/*----------------------------------------------------------------------*/
/* Plumbing                                                             */
/*----------------------------------------------------------------------*/

static bool
stub_start(struct stub *s, const char *path, pthread_t *thread)
{
    struct sockaddr_un addr;

    memset(s, 0, sizeof(*s));
    s->fd    = -1;
    s->clock = STUB_CLOCK_START;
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

/* A clock that is real time plus a fixed offset of 2^39 ticks. */
#define OFFSET_TICKS (1ull << 39)

static uint64_t
offset_now(void *arg)
{
    struct timespec ts;

    (void)arg;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * DW1000_TIME_CLOCK_HZ
	 + (uint64_t)ts.tv_nsec * 638976ull / 10000ull + OFFSET_TICKS;
}

/* The same wait as real time, shifted by the same offset. */
static int
offset_wait_until(void *arg, pthread_cond_t *cond, pthread_mutex_t *mutex,
		  uint64_t at)
{
    uint64_t real = at - OFFSET_TICKS;
    struct timespec until = {
	.tv_sec  = (time_t)(real / DW1000_TIME_CLOCK_HZ),
	.tv_nsec = (long)((real % DW1000_TIME_CLOCK_HZ) * 10000ull / 638976ull),
    };

    (void)arg;
    return pthread_cond_timedwait(cond, mutex, &until);
}

static const struct dw1000_emulation_clock offset_clock = {
    .now        = offset_now,
    .wait_until = offset_wait_until,
};

/* Registers the model stores and drives nothing from: a host access must
 * neither abort the model nor lose the value. The event counters are
 * reached through the raw DIG_DIAG bank, the way the driver does, because
 * no emulation build sets DW1000_WITH_EVENT_COUNTERS.
 */
static const char *
step_placeholder_registers(dw1000_t *dw)
{
    dw1000_tx_set_rx_activation_delay(dw, 0);
    if (_dw1000_reg_read32(dw, DW1000_REG_ACK_RESP_T, DW1000_OFF_NONE) &
	DW1000_MSK_ACK_RESP_T_W4R_TIM)
	return "ACK_RESP_T W4R_TIM is not 0 after being set to 0";

    _dw1000_reg_write32(dw, DW1000_REG_PANADR, DW1000_OFF_NONE, 0x12345678u);
    if (_dw1000_reg_read32(dw, DW1000_REG_PANADR, DW1000_OFF_NONE) !=
	0x12345678u)
	return "PANADR did not read back what was written";

    _dw1000_reg_write16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_CTRL,
			DW1000_FLG_EVC_CTRL_EVC_CLR);
    _dw1000_reg_write16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_CTRL,
			DW1000_FLG_EVC_CTRL_EVC_EN);
    if (_dw1000_reg_read16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_PHE) != 0)
	return "an event counter is not 0: the model counts nothing";
    return NULL;
}

/* The model's clock is the installed one: within 1 s of real time plus
 * the offset, masked to 40 bits.
 */
static const char *
step_clock_seam(void)
{
    const uint64_t mask = (1ull << 40) - 1;
    uint64_t want = offset_now(NULL) & mask;
    uint64_t got  = dw1000_emulation_clock();
    uint64_t diff = (got - want) & mask;
    uint64_t sec  = DW1000_TIME_CLOCK_HZ;

    if (diff > mask - diff)
	diff = mask + 1 - diff;
    if (diff > sec)
	return REASON("the clock reads 0x%010" PRIx64 ", want 0x%010" PRIx64
		      " within 1 s", got, want);
    return NULL;
}

/*----------------------------------------------------------------------*/
/* Tearing a connection down                                            */
/*----------------------------------------------------------------------*/

/* Descriptors open in this process: every number the table holds. */
static int
open_fds(void)
{
    int n = 0;

    for (int fd = 0; fd < getdtablesize(); fd++)
	if (fcntl(fd, F_GETFD) != -1)
	    n++;
    return n;
}

/* A medium of its own on @p path, for a step that closes its connection:
 * the stub exits when it is told RSVC_CLOSE.
 */
static rsvc_t *
teardown_open(struct stub *s, pthread_t *thread, const char *path)
{
    unlink(path);
    if (!stub_start(s, path, thread))
	return NULL;
    return rsvc_open((char *)path, (char *)"teardown", NULL);
}

static void
teardown_finish(struct stub *s, pthread_t thread, const char *path)
{
    pthread_join(thread, NULL);
    close(s->fd);
    unlink(path);
}

/* rsvc_close() gives back the descriptor rsvc_open() took, and a second
 * rsvc_close() on the same context is harmless.
 */
static const char *
step_close_releases_fd(const char *path)
{
    const int rounds = 8;
    int before = open_fds();

    for (int i = 0; i < rounds; i++) {
	struct stub stub;
	pthread_t   thread;
	rsvc_t     *rs = teardown_open(&stub, &thread, path);

	if (rs == NULL)
	    return REASON("rsvc_open failed on round %d", i);
	rsvc_close(rs);
	rsvc_close(rs);
	teardown_finish(&stub, thread, path);
	/* The context is deliberately not freed: it is opaque here. */
    }

    int after = open_fds();
    if (after != before)
	return REASON("%d descriptors open before %d open and close"
		      " rounds, %d after", before, rounds, after);
    return NULL;
}

struct flood {
    struct stub *stub;
    atomic_bool  stop;
};

/* RX interrupt datagrams to the node without pause: a frame as short as
 * the model accepts (a payload byte and its FCS).
 */
static void *
flooder(void *arg)
{
    struct flood *f = arg;
    struct dw1000_driver_iopkt pkt;
    const size_t frame_off = offsetof(struct dw1000_driver_iopkt, rx.frame);
    uint8_t buf[sizeof(struct rsvc_outhdr) + sizeof(pkt)];
    struct rsvc_outhdr hdr = {
	.type  = RSVC_UWB_IO,
	.flags = RSVC_HDR_FLG_INTERRUPT,
    };
    uint16_t fcs;
    size_t len = sizeof(hdr) + frame_off + 3;

    memset(&pkt, 0, sizeof(pkt));
    pkt.type          = DW1000_RSVC_RX;
    pkt.rx.frame[0]   = 0x42;
    fcs               = crc16_ccitt(pkt.rx.frame, 1);
    pkt.rx.frame[1]   = (uint8_t)(fcs & 0xff);
    pkt.rx.frame[2]   = (uint8_t)(fcs >> 8);
    memcpy(buf, &hdr, sizeof(hdr));
    memcpy(buf + sizeof(hdr), &pkt, frame_off + 3);

    while (!atomic_load(&f->stop)) {
	(void)sendto(f->stub->fd, buf, len, MSG_DONTWAIT,
		     (struct sockaddr *)&f->stub->peer, f->stub->peerlen);
	usleep(50);
    }
    return NULL;
}

/* The model is stopped and destroyed while the medium keeps delivering
 * frames, and only then is the connection closed. The reader must not
 * call into the freed model; built with -fsanitize=address (the
 * smoke_asan build) a call that does is reported and the run fails.
 */
static const char *
step_destroy_before_close(const char *path)
{
    struct stub   stub;
    struct flood  flood = { .stub = &stub };
    pthread_t     thread, flood_thread;
    rsvc_t       *rs = teardown_open(&stub, &thread, path);
    struct dw1000_emulation *em;

    if (rs == NULL)
	return "rsvc_open failed";
    em = dw1000_emulation_create(rs, NULL, NULL);
    if (em == NULL)
	return "dw1000_emulation_create failed";

    atomic_init(&flood.stop, false);
    if (pthread_create(&flood_thread, NULL, flooder, &flood) != 0)
	return "cannot start the flooding thread";
    usleep(20000);

    dw1000_emulation_stop(em);
    dw1000_emulation_destroy(em);
    usleep(20000);	/* frames keep arriving with no model */

    atomic_store(&flood.stop, true);
    pthread_join(flood_thread, NULL);
    rsvc_close(rs);
    teardown_finish(&stub, thread, path);
    return NULL;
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

    static struct dw1000_ioline ioline_irq = {
	.line = DW1000_IOLINE_IRQ,
    };
    static struct dw1000_ioline ioline_reset = {
	.line = DW1000_IOLINE_RESET,
    };
    static dw1000_spi_driver_t spi;

    /* The wakeup line is left unset: driving it aborts the process
     * (osal.c says so itself), and NULL is DW1000_IOLINE_NONE.
     */
    static dw1000_config_t config = {
	.spi              = &spi,
	.irq              = &ioline_irq,
	.reset            = &ioline_reset,
	.wakeup           = NULL,
	.leds             = 0,
	.lde_loading      = 1,
	.dblbuff          = 0,   /* the model emulates neither the swing */
	.rxauto           = 0,   /* set nor an automatic re-enable */
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	.cb.tx_done       = cb_tx_done,
	.cb.rx_ok         = cb_rx_ok,
	.cb.rx_error      = cb_rx_error,
	.cb.rx_bad_frame  = cb_rx_bad_frame,
	.cb.rx_timeout    = cb_rx_timeout,
    };

    /* Any legal radio will do here: channel 5 at 64 MHz PRF, 6.8 Mbps.
     * Its 128-symbol preamble is a proprietary length and .proprietary.sfd
     * a proprietary field, so it builds with the driver's defaults
     * (DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH and _SFD on), as every test
     * here does.
     */
    struct dw1000_radio radio = {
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

    setvbuf(stdout, NULL, _IOLBF, 0);
    dw1000_emulation_clock_set(&offset_clock);
    signal(SIGALRM, on_alarm);
    alarm(20);

    if (!make_socket_dir("smoke", dir, sizeof(dir), sockpath, sizeof(sockpath))) {
	fprintf(stderr, "smoke: cannot make a socket directory\n");
	return 1;
    }

    /* Before rsvc_open(), which sends RSVC_OPEN and waits for the
     * reply.
     */
    if (!stub_start(&stub, sockpath, &stub_thread)) {
	fprintf(stderr, "smoke: cannot start the stub medium: %s\n",
		strerror(errno));
	return 1;
    }

    if ((rsvc = rsvc_open(sockpath, (char *)"smoke", NULL)) == NULL) {
	fprintf(stderr, "smoke: rsvc_open failed\n");
	return 1;
    }

    emulation = dw1000_emulation_create(rsvc, line_cb, NULL);
    emup      = emulation;
    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    if (rsvc_o(rsvc, RSVC_SEED_GET, &seed, &seedlen) < 0) {
	fprintf(stderr, "smoke: RSVC_SEED_GET failed\n");
	return 1;
    }

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0) {
	fprintf(stderr, "smoke: dw1000_initialise failed\n");
	return 1;
    }
    if (dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "smoke: dw1000_configure failed\n");
	return 1;
    }

    step("tx",          step_tx(&dw, &stub));
    step("rx good",     step_rx_good(&dw, &stub));
    step("rx bad crc",  step_rx_bad_crc(&dw, &stub));
    step("rx bad crc, no rx_bad_frame",
			step_rx_bad_crc_no_callback(&dw, &stub, &config));
    step("rx malformed", step_rx_malformed(&dw, &stub));
    step("tx ranging",  step_tx_ranging(&dw, &stub));
    step("rx from the line callback",
			step_rx_from_line_callback(&dw, &stub));
    step("rx plans, one per frame",
			step_rx_plans_per_frame(&dw, &stub));
#if defined(DW1000_EMULATION_TEST_HOOKS)
    step("irq hold",    step_irq_hold(&dw, &stub));
#endif
#if DW1000_WITH_ACCUMULATOR
    step("accumulator after a frame", step_acc_after_frame(&dw, &stub));
    step("accumulator with the receiver on",
			step_acc_receiver_on(&dw, &stub));
    step("accumulator after an enable with nothing received",
			step_acc_enable_then_off(&dw, &stub));
#endif

    step("hardreset releases the reset line", step_hardreset(&dw));
    step("placeholder registers take their accesses",
			step_placeholder_registers(&dw));
    step("clock seam", step_clock_seam());

    {
	char path2[sizeof(sockpath)];

	snprintf(path2, sizeof(path2), "%s/medium2", dir);
	step("close releases its descriptor", step_close_releases_fd(path2));
	step("destroy before close", step_destroy_before_close(path2));
    }

    dw1000_txrx_off(&dw);
    rsvc_close(rsvc);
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
