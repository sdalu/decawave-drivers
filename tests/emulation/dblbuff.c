/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The double receive buffer of UM 4.3: the swinging set of table 7, the
 * HSRBP and ICRBP pointers, the HRBPT command, and the overrun.
 *
 * This one works at the register level rather than through the driver's
 * callbacks. What is being checked is which of two register sets an
 * access lands in, and that is a question about the model, not about
 * the driver's event loop, so the steps read SYS_STATUS, RX_FINFO and
 * RX_BUFFER directly and say where each byte came from.
 *
 * Its medium delivers a burst: on one RX_CONFIG it sends as many frames
 * as the step asked for, back to back, each carrying its own number in
 * its first payload byte and a good FCS. That is what an overrun needs
 * and what a single-frame medium cannot produce, and it only works
 * because the model now honours RXAUTR, without which the receiver
 * would be idle again before the second frame arrived.
 *
 * The rules smoke.c states about any medium hold here too.
 */

#include <errno.h>
#include <inttypes.h>
#include <math.h>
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
#include "dw1000/emulation.h"
#include "dw1000/osal.h"
#include "rsvc.h"

#include "../common/check.h"
#include "stub.h"


#define STUB_SEED                       0x0DB1F00Du


/*----------------------------------------------------------------------*/
/* Frame check sequence                                                 */
/*----------------------------------------------------------------------*/


/*----------------------------------------------------------------------*/
/* The stub medium                                                      */
/*----------------------------------------------------------------------*/

#define BURST_PAYLOAD_LEN       20
#define BURST_FRAME_LEN         (BURST_PAYLOAD_LEN + DW1000_CRC_LENGTH)

struct stub {
    int      fd;
    char     path[sizeof(((struct sockaddr_un *)0)->sun_path)];

    pthread_mutex_t lock;

    unsigned burst;                     /* frames to send on RX_CONFIG */
    unsigned next_id;                   /* first payload byte of the next */
    unsigned sent;                      /* frames actually sent */
    unsigned on_wire;                   /* ... counted once each has
					 * left the stub's socket */
    int      corrupt;                   /* index in the burst to damage,
					 * or -1 for none */

    /* Signalled whenever a counter above or `held` below changes, for
     * the bounded waits on them.
     */
    pthread_cond_t  changed;

    /* When set, the completion of the next send is held back until the
     * step releases it (stub_release_tx_done()), so that a step can act
     * on the chip while the frame is still on the air.
     * step_stale_frame_told_apart() is the one step here that needs a
     * send it can run an event pass under. The stub clears it as it
     * holds one.
     */
    bool     hold_for_step;
    bool     held;                      /* a completion is held */
    struct dw1000_driver_iopkt held_out;
    struct sockaddr_un held_peer;       /* where it goes, when released */
    socklen_t held_peerlen;

    /* The device time the stub stamped the last burst frame with, which
     * is what the model writes into RX_TIME.RX_STAMP for it
     * (port/emulation/README.md, "Timestamp convention"): the only way
     * a step can say whether the stamp a callback read is this frame's
     * or an older one's.
     */
    uint64_t last_rx_stamp;
};

/* One burst frame: payload[0] is its number, the rest is filler, and the
 * last two bytes are the FCS the model will check.
 */
static size_t
burst_frame(uint8_t *frame, unsigned id)
{
    uint16_t fcs;

    memset(frame, 0xA5, BURST_PAYLOAD_LEN);
    frame[0] = (uint8_t)id;
    fcs = crc16_ccitt(frame, BURST_PAYLOAD_LEN);
    frame[BURST_PAYLOAD_LEN    ] = (uint8_t)(fcs & 0xFF);
    frame[BURST_PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    return BURST_FRAME_LEN;
}

static void
stub_uwb_io(struct stub *s, const struct sockaddr_un *peer, socklen_t peerlen,
	    uint64_t id, const uint8_t *payload, size_t paylen)
{
    struct dw1000_driver_iopkt in, out;

    memset(&in, 0, sizeof(in));
    memcpy(&in, payload, paylen < sizeof(in) ? paylen : sizeof(in));

    switch (in.type) {
    case DW1000_RSVC_TX: {
	uint64_t now = dw1000_emulation_clock();
	uint64_t stamp;
	bool     hold;

	/* The model asserts, for an immediate send, that TX_STAMP less
	 * its own TX_ANTD lands on a 512-tick boundary. So round first,
	 * then add the antenna delay the node supplied, which is the
	 * convention port/emulation/README.md states (timing.c's stub
	 * does the same, and for the same reason).
	 */
	stamp = (DW1000_CLOCK_ROUNDUP(now) + in.tx.antenna_delay)
	        & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);

	pthread_mutex_lock(&s->lock);
	hold = s->hold_for_step && !s->held;
	pthread_mutex_unlock(&s->lock);

	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

	memset(&out, 0, sizeof(out));
	out.drvid             = in.drvid;
	out.type              = DW1000_RSVC_TX_DONE;
	out.tx_done.timestamp = stamp;
	out.tx_done.seq       = in.tx.seq;

	/* The frame stays on the air until the step lets it go: nothing
	 * else is delivered meanwhile, which is what a step running an
	 * event pass over its own send wants: the only frame in play is
	 * the one already buffered.
	 */
	if (hold) {
	    pthread_mutex_lock(&s->lock);
	    s->held_out      = out;
	    s->held_peer     = *peer;
	    s->held_peerlen  = peerlen;
	    s->held          = true;
	    s->hold_for_step = false;
	    pthread_cond_broadcast(&s->changed);
	    pthread_mutex_unlock(&s->lock);
	    break;
	}
	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		  RSVC_HDR_FLG_INTERRUPT, &out,
		  offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
		  sizeof(out.tx_done.seq));
	break;
    }

    case DW1000_RSVC_RX_CONFIG: {
	unsigned n, first;
	int      corrupt;

	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

	pthread_mutex_lock(&s->lock);
	n       = s->burst;
	first   = s->next_id;
	corrupt = s->corrupt;
	s->next_id += n;
	s->burst    = 0;
	s->corrupt  = -1;
	s->sent    += n;
	pthread_cond_broadcast(&s->changed);
	pthread_mutex_unlock(&s->lock);

	for (unsigned i = 0 ; i < n ; i++) {
	    size_t framelen;

	    memset(&out, 0, sizeof(out));
	    out.drvid        = 0;
	    out.type         = DW1000_RSVC_RX;
	    out.rx.flags     = 0;
	    out.rx.timestamp = dw1000_emulation_clock();
	    framelen = burst_frame(out.rx.frame, first + i);

	    pthread_mutex_lock(&s->lock);
	    s->last_rx_stamp = out.rx.timestamp;
	    pthread_mutex_unlock(&s->lock);

	    // Damage the FCS of the nominated frame, if any.
	    if (corrupt >= 0 && (unsigned)corrupt == i)
		out.rx.frame[framelen - 1] ^= 0xFF;

	    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
		      RSVC_HDR_FLG_INTERRUPT, &out,
		      offsetof(struct dw1000_driver_iopkt, rx.frame) +
		      framelen);

	    pthread_mutex_lock(&s->lock);
	    s->on_wire++;
	    pthread_cond_broadcast(&s->changed);
	    pthread_mutex_unlock(&s->lock);
	}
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

/* The line callback only signals; nothing here waits on the driver's
 * event loop, since the steps read registers rather than watch
 * callbacks. It is still needed: the model calls it, and a node that
 * supplied none would simply never be told.
 */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake;
    bool            irq;
} evt = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .wake = PTHREAD_COND_INITIALIZER,
};

static void cb_nothing(dw1000_t *dw, uint32_t status)
{ (void)dw; (void)status; }

static void
line_cb(int line, void *args)
{
    (void)args;
    if (line != DW1000_IOLINE_IRQ)
	return;

    pthread_mutex_lock(&evt.lock);
    evt.irq = true;
    pthread_cond_signal(&evt.wake);
    pthread_mutex_unlock(&evt.lock);
}


/*----------------------------------------------------------------------*/
/* Steps                                                                */
/*----------------------------------------------------------------------*/

/* The two pointers, as a host reads them out of SYS_STATUS. */
static void
buffer_pointers(dw1000_t *dw, int *host, int *ic)
{
    uint32_t st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				     DW1000_OFF_NONE);
    *host = DW1000_GET_FLG(st, SYS_STATUS_HSRBP);
    *ic   = DW1000_GET_FLG(st, SYS_STATUS_ICRBP);
}

/* PMSC_STATE, SYS_STATE bits 16..20 (UM 7.2.35): 1 IDLE, 5 RX. */
static unsigned
pmsc_state(dw1000_t *dw)
{
    uint32_t v = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATE,
				    DW1000_OFF_NONE);
    return (v >> 16) & 0x1f;
}

static uint32_t
sys_status(dw1000_t *dw)
{
    return _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
}

/* The HRBPT command, as UM 7.2.15 has the host issue it: the last byte
 * of SYS_CTRL and nothing else.
 */
static void
hrbpt(dw1000_t *dw)
{
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
		       1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24));
}

/* Clear the four swinging status bits in the set the host is on, the way
 * UM 4.3.3 has it done between frames.
 */
static void
clear_rx_status(dw1000_t *dw)
{
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_FLG_SYS_STATUS_RXDFR   |
			DW1000_FLG_SYS_STATUS_RXFCG   |
			DW1000_FLG_SYS_STATUS_RXFCE   |
			DW1000_FLG_SYS_STATUS_LDEDONE);
}

/* The first payload byte of the frame in the set the host is on: which
 * burst frame this buffer holds.
 */
static int
buffered_frame_id(dw1000_t *dw)
{
    uint8_t byte = 0;
    _dw1000_reg_read(dw, DW1000_REG_RX_BUFFER, 0, &byte, 1);
    return byte;
}

/* What the rx_ok callback of step_hold_survives_txrx_off() records.
 *
 * Inactive for every other step: dw1000_initialise() only unmasks the
 * events it has a callback for, so the config must carry an rx_ok
 * whether or not a step wants one, and the steps that do not must not
 * have it touching the chip underneath them.
 */
static struct {
    bool   active;
    bool   called;
    int    id_before;           /* frame the callback was handed */
    int    id_after;            /* and what it held afterwards */
    int    host_in, ic_in;      /* the pointers, as the callback saw them */
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
    bool   rx1_mode;            /* run the errata RX-1 sends instead */
    int    rx1_long_rc;         /* 129 bytes: past TX index 127 */
    int    rx1_short_rc;        /* 128 bytes: the last safe length */
#endif
} rx_probe;

/* What step_error_beside_a_good_frame() records.
 *
 * Separate from rx_probe: that one is about a frame held across
 * dw1000_txrx_off(), this one about what the driver's pass does with a
 * frame that lands while rx_ok is running. Both ride the same rx_ok
 * callback, which the config has to carry for every step.
 */
static struct {
    bool     active;
    bool     pass2;             /* which pass is running now          */
    unsigned rx_ok;             /* rx_ok callbacks, over both passes  */
    unsigned rx_error;          /* rx_error callbacks, likewise       */
    unsigned rx_ok_2;           /* ... and how many in the second     */
    unsigned rx_error_2;
    int      id_ok;             /* frame the first rx_ok was handed   */
    int      id_ok_2;           /* ... and the one in the second pass */
    int      host_in, ic_in;    /* the pointers, entering rx_ok       */
    bool     third_taken;       /* the model completed the third frame */
    uint32_t st_cb_entry;       /* SYS_STATUS entering rx_ok          */
    uint32_t st_cb_third;       /* ... once the third frame was in    */
    uint32_t st_error;          /* the word rx_error was handed       */
    /* step_receiver_back_before_rx_error() only */
    bool     window;            /* that step is the one running        */
    unsigned pmsc_in_error;     /* PMSC_STATE as rx_error found it     */
    int      ic_third;          /* ICRBP once the third frame was in    */
    int      ic_err_in;         /* ICRBP entering rx_error             */
    bool     fourth_taken;      /* a fourth frame completed in rx_error */
    uint32_t st_error_fourth;   /* SYS_STATUS once it had              */
    unsigned later_ok;          /* rx_ok over the passes after the first */
    int      later_id[2];       /* ... and the frames they were handed */
} err_probe;

/* What step_stale_frame_told_apart() records: how many times each
 * callback ran over the two passes, and which frame rx_ok was handed.
 * Like the two probes above it rides the callbacks the config carries
 * for every step, and does nothing while its step is not running.
 */
static struct {
    bool     active;
    unsigned rx_ok;
    unsigned tx_done;
    int      id_ok;                     /* the frame the first rx_ok got */
    int      id_again;                  /* ... and what a second was handed */
} stale_probe;

/* What the LDE step records: how often each callback ran, what the word
 * rx_error was handed for the cut frame was, and what the first rx_ok
 * was handed. The receive timestamp is read there and nowhere else:
 * RX_TIME swings with the buffer pointer and the driver releases the
 * buffer as soon as the callback returns, so a step that read it
 * afterwards would be reading the other buffer.
 */
static struct {
    bool     active;
    unsigned rx_ok;
    unsigned rx_error;
    unsigned tx_done;
    uint32_t st_error;                  /* the word rx_error was handed  */
    uint32_t st_first;                  /* the word the first rx_ok got  */
    int      id_first;                  /* ... and the frame it held     */
    uint64_t rmarker_first;             /* ... and the RX_TIME it read   */
    uint32_t st_later;                  /* the same, for a later rx_ok   */
    int      id_later;
    uint64_t rmarker_later;
} lde_probe;

/* What step_carrier_integrator_is_the_frames() records: what the driver
 * reported for the frame in rx_ok, before and after a second frame landed
 * in the other buffer, and what the live register held by then.
 */
static struct {
    bool     active;
    int32_t  next;              /* the default plan's, from rx_ok      */
    unsigned rx_ok;
    int32_t  cint_entry;        /* reported, entering rx_ok              */
    int32_t  cint_after;        /* ... once the next frame was in        */
    int32_t  cint_live;         /* the register itself, by then          */
    double   drift;             /* dw1000_rx_get_carrier_drift(), likewise */
    bool     next_taken;        /* the model completed the next frame    */
    int32_t  cint_second;       /* reported for that frame, next pass    */
} car_probe;

/* What step_rx_diagnostics_are_the_frames() records, as car_probe does
 * for the integrator: what dw1000_rx_get_diagnostics() reported for the
 * frame in rx_ok, before and after a second frame landed in the other
 * buffer, the live DRX_RXPACC_NOSAT by then, and the next pass's.
 */
static struct {
    bool     active;
    struct dw1000_emulation_rx_diagnostics next; /* the plan, from rx_ok */
    unsigned rx_ok;
    dw1000_rxdiag_t entry;      /* reported, entering rx_ok              */
    dw1000_rxdiag_t after;      /* ... once the next frame was in        */
    uint16_t nosat_live;        /* the register itself, by then          */
    bool     next_taken;        /* the model completed the next frame    */
    dw1000_rxdiag_t second;     /* reported for that frame, next pass    */
} diag_probe;

/* The model itself, for the steps that reach past the registers to ask
 * it for what it would never produce on its own: a failed frame, a
 * carrier integrator, a frame's receive diagnostics. Set by main().
 */
static struct dw1000_emulation *g_emulation;

/* The medium, reachable from inside a callback: the third frame is asked
 * for there rather than by the step, which is the whole point.
 */
static struct stub *g_stub;

/* The node's connection to the medium, for the one round trip that says
 * every frame the stub sent before it has been handled: the reader
 * thread hands each frame to the model before it reads the next
 * datagram, a reply included. Set by main().
 */
static rsvc_t *g_rsvc;

/* Bounds on waiting for an event: a step that hangs tells nobody
 * anything, so each wait gives up after this long and its caller turns
 * that into a REASON naming what was waited for. No step asserts on how
 * long an event took, only on whether it came.
 */
#define EVENT_TIMEOUT_MS        5000

/* How long the held-deadline hooks may take (dw1000/emulation.h). */
#define HOLD_WAIT_MS            2000

/* How long the medium's own thread may take to send what it was asked
 * for, and to release a completion it holds. Absolute, on the host
 * clock, for pthread_cond_timedwait().
 */
static void
deadline_in_ms(unsigned ms, struct timespec *at)
{
    clock_gettime(CLOCK_REALTIME, at);
    at->tv_sec  += ms / 1000;
    at->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (at->tv_nsec >= 1000000000L) {
	at->tv_sec++;
	at->tv_nsec -= 1000000000L;
    }
}

/* Until the stub has sent every frame it was asked for: the burst
 * request answered (burst back to 0) and each frame counted once it has
 * left its socket. False at the bound.
 */
static bool
stub_wait_sent(struct stub *s)
{
    struct timespec at;
    bool            sent;

    deadline_in_ms(EVENT_TIMEOUT_MS, &at);
    pthread_mutex_lock(&s->lock);
    while (!(sent = (s->on_wire == s->next_id) && (s->burst == 0))) {
	if (pthread_cond_timedwait(&s->changed, &s->lock, &at) == ETIMEDOUT) {
	    sent = (s->on_wire == s->next_id) && (s->burst == 0);
	    break;
	}
    }
    pthread_mutex_unlock(&s->lock);
    return sent;
}

/* Until every frame the stub has been asked for so far has been handled
 * by the model, whether it landed or was dropped, and the model has done
 * everything that set off: a frame dropped with nothing listening leaves
 * no mark to wait for. The stub counts each frame once it has left its
 * socket; one round trip on the connection after the last of them is
 * then answered only once the reader thread has handed every one of them
 * to the model, and the model settling covers the interrupt edges they
 * raised. False when the stub had not sent them all, the round trip
 * failed, or the model did not settle. Frozen or thawed alike: no
 * deadline is armed by a frame in the atomic LDE mode, and one armed
 * under the frozen clock is not due.
 */
static bool
frames_landed(struct stub *s)
{
    uint32_t seed;
    size_t   seedlen = sizeof(seed);

    if (!stub_wait_sent(s))
	return false;
    if (rsvc_o(g_rsvc, RSVC_SEED_GET, &seed, &seedlen) < 0)
	return false;
    return dw1000_emulation_settle(g_emulation, EVENT_TIMEOUT_MS);
}

/* The word actually read is handed back either way: when the bits do
 * not all stand it is the evidence. Whether the frame has landed is
 * frames_landed()'s to say, so one read is the answer.
 */
static bool
status_stands(dw1000_t *dw, uint32_t bits, uint32_t *got)
{
    *got = sys_status(dw);
    return (*got & bits) == bits;
}

/* Whether the IC has moved off the buffer it was on, which is how the
 * model says it has taken a frame and written it away: the frame asked
 * for from inside a callback, waited for until the model has it.
 */
static bool
frame_taken(dw1000_t *dw, int ic_before)
{
    int host, ic;

    if (!frames_landed(g_stub))
	return false;
    buffer_pointers(dw, &host, &ic);
    return ic != ic_before;
}

/* A step whose model time matters runs on the frozen test clock: it
 * freezes, drives the driver, waits for the stub, and moves the clock to
 * each armed deadline, so that what it asserts is an exact tick count and
 * nothing it waits for can be outrun by the model. It thaws before it
 * returns, every way out. A step that arms no deadline of its own runs
 * thawed, as the clock does until a step freezes it.
 */

/* Moves the frozen clock on by @p ticks and waits for the model to be
 * done with whatever that made due. Not for a step holding the deadline
 * thread (dw1000_emulation_timer_hold()): a held action is not done, so
 * settle would wait out its bound.
 */
static const char *
advance(uint64_t ticks)
{
    dw1000_emulation_clock_advance(ticks);
    if (!dw1000_emulation_settle(g_emulation, EVENT_TIMEOUT_MS))
	return REASON("the model did not settle within %d ms of an advance"
		      " of %" PRIu64 " ticks", EVENT_TIMEOUT_MS, ticks);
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

/* Ask the medium for a burst without going through dw1000_rx_start().
 *
 * deliver() is the way a step does it; this is the way a callback does
 * it. Inside rx_ok the driver is part way through a pass, has already
 * re-enabled the receiver and holds the buffer being read out, and
 * dw1000_rx_start() would apply the driver's own receive policy on top
 * of that. RXENAB written straight into SYS_CTRL is what hrbpt() above
 * does for HRBPT: the one register write the chip needs, and the model
 * asks the medium for frames on every receiver enable, which is what
 * makes the burst arrive.
 */
static void
deliver_from_callback(dw1000_t *dw, struct stub *s, unsigned n)
{
    pthread_mutex_lock(&s->lock);
    s->burst = n;
    pthread_mutex_unlock(&s->lock);

    _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
			DW1000_FLG_SYS_CTRL_RXENAB);
}

/* rx_ok, for step_error_beside_a_good_frame().
 *
 * The first call is the one that matters: the driver has re-enabled the
 * receiver and is holding the first frame's buffer for this read-out, so
 * a third frame asked for here lands in the other buffer while the
 * callback runs, which is step 3 of the finding's trigger.
 */
static void
err_probe_rx_ok(dw1000_t *dw, uint32_t status)
{
    err_probe.rx_ok++;
    if (err_probe.pass2) {
	err_probe.rx_ok_2++;
	err_probe.id_ok_2 = buffered_frame_id(dw);
	if (err_probe.later_ok < 2)
	    err_probe.later_id[err_probe.later_ok] = err_probe.id_ok_2;
	err_probe.later_ok++;
	return;
    }
    if (err_probe.rx_ok > 1)
	return;

    err_probe.st_cb_entry = status;
    err_probe.id_ok       = buffered_frame_id(dw);
    buffer_pointers(dw, &err_probe.host_in, &err_probe.ic_in);

    deliver_from_callback(dw, g_stub, 1);
    err_probe.third_taken = frame_taken(dw, err_probe.ic_in);
    err_probe.st_cb_third = sys_status(dw);

    /* step_receiver_back_before_rx_error(): a fourth frame, asked of
     * the medium now and delivered on the next RXENAB the driver itself
     * writes -- the model asks the medium only on a host enable, never
     * when RXAUTR brings the receiver back -- so where that enable sits
     * in the pass is what decides whether rx_error already sees it.
     */
    if (err_probe.window) {
	int host;
	buffer_pointers(dw, &host, &err_probe.ic_third);
	pthread_mutex_lock(&g_stub->lock);
	g_stub->burst = 1;
	pthread_mutex_unlock(&g_stub->lock);
    }
}

/* What step_rx_bad_frame() records: both receive-error callbacks, in the
 * order they ran, and what rx_bad_frame could read where it stood.
 * Inactive for every other step; rx_bad_frame is registered only for
 * that step (the config carries NULL otherwise).
 */
static struct {
    bool     active;
    unsigned seq;
    unsigned bad_seq;
    unsigned error_seq;
    unsigned bad_count;
    unsigned error_count;
    uint32_t bad_status;
    uint32_t error_status;
    size_t   length;
    uint8_t  data[DW1000_FRAME_MAXSIZE];
    uint64_t stamp;
    int      host;
    int      ic;
} bad_probe;

static void
cb_rx_bad_probe(dw1000_t *dw, uint32_t status, size_t length)
{
    if (! bad_probe.active)
	return;

    bad_probe.bad_count++;
    bad_probe.bad_seq    = ++bad_probe.seq;
    bad_probe.bad_status = status;
    bad_probe.length     = length;
    if (length <= sizeof(bad_probe.data))
	dw1000_rx_read_frame_data(dw, bad_probe.data, length, 0);
    bad_probe.stamp = dw1000_rx_get_rmarker_time(dw);
    buffer_pointers(dw, &bad_probe.host, &bad_probe.ic);
}

static void
cb_rx_error_probe(dw1000_t *dw, uint32_t status)
{
    if (bad_probe.active) {
	bad_probe.error_count++;
	bad_probe.error_seq    = ++bad_probe.seq;
	bad_probe.error_status = status;
	return;
    }

    /* The LDE step, whose cut frame comes through here and nowhere
     * else. Ahead of the err_probe guard, as cb_rx_probe() does it, and
     * with nothing of err_probe touched: the two are never active at
     * once.
     */
    if (lde_probe.active) {
	lde_probe.rx_error++;
	lde_probe.st_error = status;
	return;
    }

    if (! err_probe.active)
	return;

    err_probe.rx_error++;
    if (err_probe.pass2) {
	err_probe.rx_error_2++;
	return;
    }
    err_probe.st_error = status;
    if (! err_probe.window)
	return;

    /* Is the receiver already back? PMSC_STATE says; and if it is, the
     * fourth frame asked for in rx_ok has landed on that enable -- the
     * medium answers at once, so usually before this callback is even
     * entered, which ICRBP having moved on since the third frame shows;
     * else it lands while this callback runs. Either way it is inside
     * the window the end-of-pass enable left open.
     */
    int host;
    err_probe.pmsc_in_error = pmsc_state(dw);
    buffer_pointers(dw, &host, &err_probe.ic_err_in);
    err_probe.fourth_taken = (err_probe.pmsc_in_error == 5) &&
	((err_probe.ic_err_in != err_probe.ic_third) ||
	 frame_taken(dw, err_probe.ic_err_in));
    err_probe.st_error_fourth = sys_status(dw);
}

/* tx_done, for step_stale_frame_told_apart(): the completion of the send
 * that pass was run under. Inactive for every other step, which is why
 * the config could carry cb_nothing before.
 */
static void
cb_tx_done_probe(dw1000_t *dw, uint32_t status)
{
    (void)dw; (void)status;

    if (stale_probe.active)
	stale_probe.tx_done++;
    if (lde_probe.active)
	lde_probe.tx_done++;
}

static void
cb_rx_probe(dw1000_t *dw, uint32_t status, size_t len, bool rng)
{
    (void)len; (void)rng;

    if (lde_probe.active) {
	if (lde_probe.rx_ok++ == 0) {
	    lde_probe.st_first      = status;
	    lde_probe.id_first      = buffered_frame_id(dw);
	    lde_probe.rmarker_first = dw1000_rx_get_rmarker_time(dw);
	} else {
	    lde_probe.st_later      = status;
	    lde_probe.id_later      = buffered_frame_id(dw);
	    lde_probe.rmarker_later = dw1000_rx_get_rmarker_time(dw);
	}
	return;
    }

    if (stale_probe.active) {
	(void)status;
	if (stale_probe.rx_ok++ == 0)
	    stale_probe.id_ok = buffered_frame_id(dw);
	else
	    stale_probe.id_again = buffered_frame_id(dw);
	return;
    }

    if (err_probe.active) {
	err_probe_rx_ok(dw, status);
	return;
    }

    if (diag_probe.active) {
	if (diag_probe.rx_ok++ > 0) {
	    dw1000_rx_get_diagnostics(dw, &diag_probe.second);
	    return;
	}
	int host, ic;
	dw1000_rx_get_diagnostics(dw, &diag_probe.entry);
	buffer_pointers(dw, &host, &ic);
	dw1000_emulation_rx_default(g_emulation,
	    &(struct dw1000_emulation_rx_plan){ .diag = diag_probe.next });
	deliver_from_callback(dw, g_stub, 1);
	diag_probe.next_taken = frame_taken(dw, ic);
	dw1000_rx_get_diagnostics(dw, &diag_probe.after);
	diag_probe.nosat_live =
	    _dw1000_reg_read16(dw, DW1000_REG_DRX_CONF,
			       DW1000_OFF_DRX_RXPACC_NOSAT);
	return;
    }

    if (car_probe.active) {
	if (car_probe.rx_ok++ > 0) {
	    car_probe.cint_second = dw1000_rx_get_carrier_integrator(dw);
	    return;
	}
	int host, ic;
	car_probe.cint_entry = dw1000_rx_get_carrier_integrator(dw);
	buffer_pointers(dw, &host, &ic);
	dw1000_emulation_rx_default(g_emulation,
	    &(struct dw1000_emulation_rx_plan){
		.carrier_integrator = car_probe.next });
	deliver_from_callback(dw, g_stub, 1);
	car_probe.next_taken = frame_taken(dw, ic);
	car_probe.cint_after = dw1000_rx_get_carrier_integrator(dw);
	car_probe.drift      = dw1000_rx_get_carrier_drift(dw);
	uint8_t b[DW1000_LEN_DRX_CAR_INT];
	_dw1000_reg_read(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_CAR_INT,
			 b, sizeof(b));
	int32_t x = (int32_t)(((uint32_t)b[0] | ((uint32_t)b[1] << 8) |
			       ((uint32_t)b[2] << 16)) & DW1000_MSK_DRX_CAR_INT);
	car_probe.cint_live = (x ^ (1 << 20)) - (1 << 20);
	return;
    }

    (void)status;

    if (! rx_probe.active)
	return;
    rx_probe.called = true;

#if DW1000_WITH_PROPRIETARY_LONG_FRAME
    if (rx_probe.rx1_mode) {
	static uint8_t big[160];
	memset(big, 0x33, sizeof(big));

	/* The send functions want IDLE, and in double buffered mode the
	 * driver re-enabled the receiver before entering this callback,
	 * so a responder answering from here has to stop it first. This
	 * is the call their @pre names for the double buffered case:
	 * dw1000_txrx_off() would drop the receive status of the frame
	 * being held, and holding it is the whole point here.
	 */
	dw1000_txrx_idle(dw);

	/* A frame is held right now, which is the erratum's "before
	 * reading the received frame". 129 bytes from offset 0 touches
	 * TX index 128; 128 bytes stops at 127.
	 */
	rx_probe.rx1_long_rc  = dw1000_tx_send(dw, big, 129,
					       DW1000_TX_IMMEDIATE);

	/* Back to IDLE before the second one. When the guard is in place
	 * the first send was refused and the chip never left IDLE, but
	 * this step has to report that refusal failing rather than die on
	 * the model's state assertion, which is what a send issued into a
	 * transmitter still busy with the first one would do.
	 */
	dw1000_txrx_idle(dw);

	rx_probe.rx1_short_rc = dw1000_tx_send(dw, big, 128,
					       DW1000_TX_IMMEDIATE);
	return;
    }
#endif

    buffer_pointers(dw, &rx_probe.host_in, &rx_probe.ic_in);
    rx_probe.id_before = buffered_frame_id(dw);

    /* What a responder answering from here has to do first: the send
     * functions require IDLE, and in double buffered mode the driver
     * re-enabled the receiver before this callback was entered. This is
     * the call their @pre names.
     */
    dw1000_txrx_off(dw);

    rx_probe.id_after = buffered_frame_id(dw);
}

/* Put the chip back to a known state.
 *
 * The steps below each make claims about which buffer holds what, and a
 * step that inherited a half-consumed buffer or a stray RXOVRR from the
 * one before it would be testing the previous step's leftovers. A hard
 * reset is the honest way to get there: it is what a host has, it
 * resets the model's pointers and pending count along with the
 * registers, and re-running initialise and configure afterwards is what
 * any host would do.
 */
/* Not const: step_receiver_back_before_rx_error() flips rx_keep_on for
 * its own run, the way timing.c's keep-on steps do, and clears it before
 * every return.
 */
static dw1000_config_t *g_config;
static struct dw1000_radio    g_radio;

static const char *
restart(dw1000_t *dw)
{
    dw1000_init(dw, g_config);
    dw1000_hardreset(dw);
    if (dw1000_initialise(dw) != 0)
	return "dw1000_initialise failed on restart";
    if (dw1000_configure(dw, &g_radio) != 0)
	return "dw1000_configure failed on restart";

    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    return NULL;
}

/* What a landed frame leaves in SYS_STATUS: a good frame, a damaged one,
 * a header error, a frame lost to a full buffer pair.
 */
#define RX_END_BITS     (DW1000_FLG_SYS_STATUS_RXFCG |  \
			 DW1000_FLG_SYS_STATUS_RXFCE |  \
			 DW1000_FLG_SYS_STATUS_RXPHE |  \
			 DW1000_FLG_SYS_STATUS_RXRFSL | \
			 DW1000_FLG_SYS_STATUS_RXOVRR)

/* How the pointers stand when a burst has landed. */
enum ptrs { PTRS_ANY, PTRS_EQUAL };

static void
start_burst(dw1000_t *dw, struct stub *s, unsigned n)
{
    pthread_mutex_lock(&s->lock);
    s->burst = n;
    pthread_mutex_unlock(&s->lock);

    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE | DW1000_RX_NO_DBLBUFF_SYNC);
}

/* Ask the medium for a burst, wait for the model to have handled all of
 * it, and say whether `bits` all stand in SYS_STATUS and the pointers
 * stand as `ptrs` says: the state its last frame leaves, which a step
 * names because the earlier frames of a burst leave a different one.
 * False when the burst had not landed or the state is not that, which
 * the step reports, since every check after it would be reading what
 * the burst never left.
 */
static bool
deliver_until(dw1000_t *dw, struct stub *s, unsigned n, uint32_t bits,
	      enum ptrs ptrs)
{
    uint32_t st;
    int      host, ic;

    start_burst(dw, s, n);
    if (!frames_landed(s))
	return false;

    st = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    return (st & bits) == bits && (ptrs == PTRS_ANY || host == ic);
}

/* Ask the medium for one frame and wait for the model to have handled
 * it: the frame has left its mark by then, which a step reads. NULL, or
 * why the frame had not landed.
 */
static const char *
deliver(dw1000_t *dw, struct stub *s)
{
    start_burst(dw, s, 1);
    if (!frames_landed(s))
	return "the frame the medium was asked for was not handled by the"
	       " model";
    return NULL;
}

/* A frame whose LDE run is armed and not yet due (the clock is frozen
 * and the run has a length): handed back once it has landed, RXFCG
 * standing and LDEDONE not. The word read is handed back either way.
 */
static bool
deliver_and_catch(dw1000_t *dw, struct stub *s, uint32_t bits, uint32_t *got)
{
    start_burst(dw, s, 1);
    if (!frames_landed(s)) {
	*got = sys_status(dw);
	return false;
    }
    return status_stands(dw, bits, got);
}

/* Until the stub holds the completion hold_for_step asked for: it holds
 * it on its own thread, after it has answered the send. False at the
 * bound.
 */
static bool
stub_wait_held(struct stub *s)
{
    struct timespec at;
    bool            held;

    deadline_in_ms(EVENT_TIMEOUT_MS, &at);
    pthread_mutex_lock(&s->lock);
    while (!(held = s->held)) {
	if (pthread_cond_timedwait(&s->changed, &s->lock, &at) == ETIMEDOUT) {
	    held = s->held;
	    break;
	}
    }
    pthread_mutex_unlock(&s->lock);
    return held;
}

/* Sends the completion the stub holds, and waits for the model to have
 * taken it and done what it set off. False when none was held or the
 * model did not settle.
 */
static bool
stub_release_tx_done(struct stub *s)
{
    struct dw1000_driver_iopkt late;
    struct sockaddr_un         peer;
    socklen_t                  peerlen;

    pthread_mutex_lock(&s->lock);
    if (!s->held) {
	pthread_mutex_unlock(&s->lock);
	return false;
    }
    late    = s->held_out;
    peer    = s->held_peer;
    peerlen = s->held_peerlen;
    s->held = false;
    pthread_mutex_unlock(&s->lock);

    stub_send(s->fd, &peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &late,
	      offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
	      sizeof(late.tx_done.seq));
    return frames_landed(s);
}

/* The stamp the stub gave the frame it sent last. */
static uint64_t
stub_last_stamp(struct stub *s)
{
    uint64_t stamp;

    pthread_mutex_lock(&s->lock);
    stamp = s->last_rx_stamp;
    pthread_mutex_unlock(&s->lock);
    return stamp;
}

/* Nothing received yet: the two pointers must agree, which is what UM
 * 4.3.1 requires before the receiver is enabled at all.
 */
static const char *
step_aligned_at_reset(dw1000_t *dw, struct stub *s)
{
    int host, ic;

    (void)s;
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("HSRBP is %d and ICRBP is %d before any frame",
		      host, ic);
    return NULL;
}

/* One frame. UM 4.3.2: a good CRC moves ICRBP and nothing moves HSRBP,
 * so the two must now differ: that difference is how a host knows
 * there is a frame waiting.
 */
static const char *
step_one_frame_moves_ic(dw1000_t *dw, struct stub *s)
{
    int host, ic, id;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    if ((why = deliver(dw, s)) != NULL)
	return why;

    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("ICRBP did not move for a good frame (both %d)", host);
    if (!(sys_status(dw) & DW1000_FLG_SYS_STATUS_RXFCG))
	return "RXFCG is not set in the set the host is on";

    id = buffered_frame_id(dw);
    if (id != 0)
	return REASON("the host's buffer holds frame %d, want 0", id);

    /* And releasing it brings them back together. */
    clear_rx_status(dw);
    hrbpt(dw);
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("HRBPT left HSRBP at %d and ICRBP at %d", host, ic);

    return NULL;
}

/* Two frames, neither released. They must be in different sets, and the
 * host must reach them one at a time, in order.
 */
static const char *
step_two_frames_two_sets(dw1000_t *dw, struct stub *s)
{
    int host, ic, first, second;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    if (! deliver_until(dw, s, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_EQUAL))
	return REASON("a burst of two left no RXFCG with the pointers"
		      " together once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    /* Both buffers are full, so the IC has come all the way round and
     * the pointers agree again, with two frames outstanding, not none.
     */
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("after two frames HSRBP is %d and ICRBP is %d",
		      host, ic);

    first = buffered_frame_id(dw);
    if (first != 1)
	return REASON("the first buffer holds frame %d, want 1", first);

    clear_rx_status(dw);
    hrbpt(dw);

    second = buffered_frame_id(dw);
    if (second != 2)
	return REASON("the second buffer holds frame %d, want 2", second);
    if (!(sys_status(dw) & DW1000_FLG_SYS_STATUS_RXFCG))
	return "the second buffer carries no RXFCG of its own";

    clear_rx_status(dw);
    hrbpt(dw);
    return NULL;
}

/* Three frames, none released: the third has nowhere to go. UM 4.3.5
 * sets RXOVRR and abandons it.
 */
static const char *
step_overrun(dw1000_t *dw, struct stub *s)
{
    unsigned before, after;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    pthread_mutex_lock(&s->lock);
    before = s->next_id;
    pthread_mutex_unlock(&s->lock);

    if (! deliver_until(dw, s, 3, DW1000_FLG_SYS_STATUS_RXOVRR, PTRS_ANY))
	return REASON("a third frame with both buffers full did not set"
		      " RXOVRR once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    /* The two buffers hold the first two frames of the burst; the third
     * was abandoned, so neither buffer carries it.
     */
    if (buffered_frame_id(dw) != (int)before)
	return REASON("the host's buffer holds frame %d, want %u",
		      buffered_frame_id(dw), before);
    clear_rx_status(dw);
    hrbpt(dw);
    if (buffered_frame_id(dw) != (int)(before + 1))
	return REASON("the other buffer holds frame %d, want %u",
		      buffered_frame_id(dw), before + 1);

    /* UM 4.3.5: RXOVRR "will be cleared as soon as the host issues the
     * HRBPT command", and the one just issued did release a buffer, so
     * it is already gone.
     */
    if (sys_status(dw) & DW1000_FLG_SYS_STATUS_RXOVRR)
	return "RXOVRR survived the HRBPT that freed a buffer";

    clear_rx_status(dw);
    hrbpt(dw);

    pthread_mutex_lock(&s->lock);
    after = s->sent;
    pthread_mutex_unlock(&s->lock);
    if (after != before + 3)
	return REASON("the medium sent %u frames in total, expected %u",
		      after, before + 3);

    return NULL;
}

/* With DIS_DRXB set there is one buffer. Neither pointer moves however
 * many frames arrive, every frame lands in the same place, and there is
 * nothing to overrun.
 *
 * The two bits are not checked against zero: the manual does not say
 * they are reset when double buffering is turned off, so they keep
 * whatever they last were. What matters is that they stop moving.
 */
static const char *
step_single_buffered(dw1000_t *dw, struct stub *s)
{
    int host0, ic0, host1, ic1, id;
    unsigned first;
    uint32_t cfg;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    cfg = _dw1000_reg_read32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE);
    DW1000_SET_FLG(cfg, SYS_CFG_DIS_DRXB);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE, cfg);

    buffer_pointers(dw, &host0, &ic0);

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);

    /* The second frame arrives with nothing listening and is dropped,
     * which leaves no mark of its own: deliver_until() waits for the
     * model to have handled the whole burst, the dropped frame included.
     */
    if (! deliver_until(dw, s, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_ANY))
	return REASON("a burst of two left no RXFCG once handled"
		      " (status 0x%08" PRIx32 ")", sys_status(dw));

    buffer_pointers(dw, &host1, &ic1);
    if (host1 != host0 || ic1 != ic0)
	return REASON("single buffered, but the pointers moved from"
		      " (%d,%d) to (%d,%d)", host0, ic0, host1, ic1);
    if (sys_status(dw) & DW1000_FLG_SYS_STATUS_RXOVRR)
	return "single buffered, but an overrun was reported";

    /* The buffer holds the FIRST frame of the burst, not the last.
     *
     * UM 7.2.6 gives RXAUTR two different meanings: double buffered it
     * re-enables "after a frame reception event or failure", single
     * buffered only "after a frame reception failure". So a good frame
     * stops the receiver here, and the second frame of the burst arrives
     * with nothing listening and is dropped. A model that re-enabled on
     * a good frame in single-buffered mode would leave frame 2 in the
     * buffer, and that is what this used to assert.
     */
    id = buffered_frame_id(dw);
    if (id != (int)first)
	return REASON("the single buffer holds frame %d, want %u"
		      " (a good frame must not re-enable the receiver when"
		      " single buffered)", id, first);

    clear_rx_status(dw);
    return NULL;
}


/* The second buffered frame must raise the interrupt line.
 *
 * IRQS is the OR of the unmasked status bits *as the host sees them*
 * (UM 7.2.17), and four of those bits are per-buffer. A model that took
 * them from the IC's set instead would, with both buffers full, look at
 * the set the IC had already swung away from and find nothing: IRQS
 * reads zero, no edge is raised, and the second frame sits unnoticed
 * until a third one arrives. That is what this pins.
 */
static const char *
step_second_frame_interrupts(dw1000_t *dw, struct stub *s)
{
    uint32_t mask, st;
    unsigned first;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);

    mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    if (!(mask & DW1000_FLG_SYS_STATUS_RXFCG))
	return "RXFCG is masked, so this step would prove nothing";

    if (! deliver_until(dw, s, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_EQUAL))
	return REASON("a burst of two left no RXFCG with the pointers"
		      " together once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    // First frame: in the set the host is on, and the line is asserted.
    if (buffered_frame_id(dw) != (int)first)
	return REASON("the host's buffer holds frame %d, want %u",
		      buffered_frame_id(dw), first);
    st = sys_status(dw);
    if (!(st & DW1000_FLG_SYS_STATUS_IRQS))
	return "IRQS is clear with a frame waiting in the host's buffer";

    // Consume it and move on to the second.
    clear_rx_status(dw);
    hrbpt(dw);

    if (buffered_frame_id(dw) != (int)(first + 1))
	return REASON("the second buffer holds frame %d, want %u",
		      buffered_frame_id(dw), first + 1);

    st = sys_status(dw);
    if (!(st & DW1000_FLG_SYS_STATUS_RXFCG))
	return "the second buffer carries no RXFCG";
    if (!(st & DW1000_FLG_SYS_STATUS_IRQS))
	return REASON("IRQS is clear although RXFCG is set and unmasked in"
		      " the set the host is now on (status 0x%08" PRIx32
		      ", mask 0x%08" PRIx32 ")", st, mask);

    clear_rx_status(dw);
    hrbpt(dw);
    return NULL;
}

/* A frame with a bad FCS does not move the IC pointer.
 *
 * UM 4.3.2: "In the case that a received frame is rejected by frame
 * filtering or bad CRC the ICRBP will not move on and the buffer will be
 * reused for the next incoming frame." So of a burst of two whose first
 * is damaged, only the second is kept, and it is kept in the buffer the
 * damaged one landed in.
 */
static const char *
step_bad_crc_keeps_buffer(dw1000_t *dw, struct stub *s)
{
    int host_before, ic_before, host_after, ic_after, id;
    unsigned first;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    buffer_pointers(dw, &host_before, &ic_before);

    pthread_mutex_lock(&s->lock);
    first      = s->next_id;
    s->corrupt = 0;             /* damage the first of the two */
    pthread_mutex_unlock(&s->lock);

    if (! deliver_until(dw, s, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_ANY))
	return REASON("a damaged frame then a good one left no RXFCG"
		      " once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    /* One frame was kept, not two: the IC pointer moved once, so it now
     * differs from the host's, which has not moved at all.
     */
    buffer_pointers(dw, &host_after, &ic_after);
    if (host_after != host_before)
	return REASON("HSRBP moved on its own, %d to %d",
		      host_before, host_after);
    /* The pointer is one bit, so two moves read like none: the buffer
     * the host is on tells them apart, holding the damaged frame when
     * both were kept.
     */
    id = buffered_frame_id(dw);
    if (ic_after == ic_before) {
	if (id == (int)first)
	    return "ICRBP moved twice, so the damaged frame was kept";
	return "ICRBP did not move for the good frame of the pair";
    }

    // And what is in the buffer is the good frame, not the damaged one.
    if (id != (int)(first + 1))
	return REASON("the buffer holds frame %d, want %u: the damaged"
		      " frame's buffer must have been reused",
		      id, first + 1);

    /* RXFCE is deliberately not checked. The damaged frame set it in
     * this buffer and the good frame then reused the very same buffer,
     * which is the behaviour under test, so its RXFCG has replaced it.
     * A buffer that still showed RXFCE here would mean the good frame
     * had gone somewhere else.
     */

    clear_rx_status(dw);
    hrbpt(dw);
    return NULL;
}


/* Double buffering with nowhere to report an overrun is refused.
 *
 * The overrun recovery re-arms nothing by itself: it puts the chip back
 * in order and reports a receive error, and the host's rx_error callback
 * is what enables the receiver again, as it does for any other error.
 * With no callback registered the recovery still runs and the receiver
 * stays off for good, which is silent and permanent, so
 * dw1000_initialise() refuses the pairing instead.
 *
 * Refused before any SPI traffic, which is why this step can run a
 * second driver context against the same model without disturbing it.
 */
static const char *
step_dblbuff_needs_rx_error(dw1000_t *dw, struct stub *s)
{
    dw1000_config_t cfg = *g_config;
    dw1000_t        other;

    (void)dw; (void)s;

    cfg.cb.rx_error = NULL;
    dw1000_init(&other, &cfg);
    if (dw1000_initialise(&other) == 0)
	return "dblbuff with no rx_error callback was accepted";

    /* And it is that pairing that is refused, not double buffering: the
     * same configuration with the callback back is accepted. Every other
     * step in this file relies on that, restart() included.
     */
    cfg.cb.rx_error = cb_nothing;
    dw1000_init(&other, &cfg);
    if (dw1000_initialise(&other) != 0)
	return "dblbuff with an rx_error callback was refused";

    /* Single buffered, still with no callback: not this check's business,
     * and a check that refused it would break every host that receives
     * into one buffer and ignores errors.
     */
    cfg.dblbuff     = 0;
    cfg.cb.rx_error = NULL;
    dw1000_init(&other, &cfg);
    if (dw1000_initialise(&other) != 0)
	return "a single buffered configuration with no rx_error callback"
	       " was refused";

    return NULL;
}

/* A host that turns the transceiver off from inside rx_ok keeps its frame.
 *
 * In double buffered mode the two pointers are misaligned on purpose
 * while a frame is read out: ICRBP is on the buffer the chip is filling,
 * HSRBP on the one being read. dw1000_txrx_off() drops the receive
 * status, and that used to take _dw1000_rx_sync_dblbuff() with it:
 * aligning the pointers there issues HRBPT (UM 4.3.3, figure 14), which
 * hands the buffer being read straight back to the chip. The rest of the
 * read-out then came from the other buffer and the driver's own toggle
 * afterwards left the pointers inverted, so the next frame was read from
 * the wrong one too. Nothing reported any of it.
 *
 * A responder reaches this by doing exactly what the send functions ask:
 * they require IDLE, and the driver has already re-enabled the receiver
 * by the time rx_ok runs.
 */
static const char *
step_hold_survives_txrx_off(dw1000_t *dw, struct stub *s)
{
    unsigned    first;
    int         host, ic;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);

    if ((why = deliver(dw, s)) != NULL)
	return why;

    memset(&rx_probe, 0, sizeof(rx_probe));
    rx_probe.active = true;
    bool processed  = dw1000_process_events(dw);
    rx_probe.active = false;

    if (! processed)
	return "dw1000_process_events() reported nothing for the frame";
    if (! rx_probe.called)
	return "the rx_ok callback never ran";

    /* The premise: a frame is held, so the pointers differ on entry.
     * Without that this step proves nothing, whichever way it ends.
     */
    if (rx_probe.host_in == rx_probe.ic_in)
	return REASON("HSRBP and ICRBP were both %d inside the callback:"
		      " no frame was being held, so nothing was at risk",
		      rx_probe.host_in);

    if (rx_probe.id_before != (int)first)
	return REASON("the callback was handed frame %d, want %u",
		      rx_probe.id_before, first);

    if (rx_probe.id_after != rx_probe.id_before)
	return REASON("the frame read %d before dw1000_txrx_off() and %d"
		      " after: the buffer was handed back mid-read-out",
		      rx_probe.id_before, rx_probe.id_after);

    /* And the driver's own toggle still lands the pointers together,
     * which is where UM 4.3.1 wants them before the next frame. A sync
     * that fired inside the callback leaves them inverted instead.
     */
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("HSRBP is %d and ICRBP is %d after the read-out:"
		      " the host pointer moved twice", host, ic);
    return NULL;
}


/* dw1000_rx_start() on a receiver that already holds a frame the host
 * has not been told about yet. The transition table's cell for it in RX
 * is "RXENAB again, RX", and the call reports success;
 * _dw1000_rx_sync_dblbuff() used to read ICRBP != HSRBP as a
 * misalignment to repair and issue HRBPT, which hands that frame back to
 * the chip with its RXFCG swinging out behind it, so nothing is left to
 * show it existed. rx_held guards only the read-out window, which a
 * frame reported by the chip and not yet reported to the host has not
 * reached.
 */
static const char *
step_rx_start_keeps_a_queued_frame(dw1000_t *dw, struct stub *s)
{
    unsigned    first;
    int         host, ic, rc;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);

    if ((why = deliver(dw, s)) != NULL)
	return why;

    /* The premise: a frame is queued and unprocessed, so the pointers
     * differ and the chip's RXFCG stands. Without that this step proves
     * nothing, whichever way it ends.
     */
    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("HSRBP and ICRBP are both %d: no frame is queued, so"
		      " nothing is at risk", host);
    if (!(sys_status(dw) & DW1000_FLG_SYS_STATUS_RXFCG))
	return "RXFCG is not set for the queued frame";

    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0)
	return REASON("dw1000_rx_start() over the queued frame answered %d,"
		      " not 0", rc);

    memset(&rx_probe, 0, sizeof(rx_probe));
    rx_probe.active = true;
    bool processed  = dw1000_process_events(dw);
    rx_probe.active = false;

    if (! processed || ! rx_probe.called)
	return "no rx_ok for the queued frame: dw1000_rx_start() handed it"
	       " back to the chip unread";
    if (rx_probe.id_before != (int)first)
	return REASON("the callback was handed frame %d, want %u",
		      rx_probe.id_before, first);
    return NULL;
}

/* A receive error standing in the same status word as a good frame.
 *
 * The receive bits
 * that are NOT in the double buffered swinging set (RXPHE here, and
 * RXRFSL, RXSFDTO, AFFREJ, LDEERR, RXRFTO, RXPTO with it) can stand in
 * the same SYS_STATUS word as a good frame's RXFCG, and
 * dw1000_process_events() runs its branches over one snapshot in a fixed
 * order. The RXFCG branch goes first: it re-enables the receiver,
 * reports the frame and toggles HRBPT -- after which the other buffer's
 * swinging bits, a second frame's RXFCG included, are what the host
 * reads. The error branch then runs on the same snapshot: TRXOFF, and
 * ALL_RX_GOOD written into SYS_STATUS, which clears that second frame's
 * RXFCG and RXDFR although no branch has reported it, after which
 * _dw1000_txrx_off()'s own _dw1000_rx_sync_dblbuff() finds nothing left
 * to protect and issues HRBPT, handing the buffer back. The frame is
 * gone with no callback and no counter.
 *
 * Three frames make the case: one good and unreported, one that fails in
 * its PHY header (a receive plan's phy_fail, the model raising
 * no such error on its own), and a third delivered from inside rx_ok,
 * where the receiver the branch has just re-enabled is listening. The
 * third one is the one that must survive, and this step asks only that
 * it is still reported somehow: visible in SYS_STATUS when the pass
 * ends, or handed to rx_ok by the pass after it.
 *
 * rxauto matters and is why the finding's own trigger is not quite
 * reproducible as written: with RXAUTR clear the receiver is idle once a
 * good frame is in, so no error can arrive to stand beside its RXFCG.
 * The config this file runs has it set, which UM 4.3.1 recommends
 * alongside the double buffer anyway.
 */
static const char *
step_error_beside_a_good_frame_body(dw1000_t *dw, struct stub *s)
{
    unsigned    first;
    int         host, ic;
    uint32_t    st_one, st_two, st_after;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);

    memset(&err_probe, 0, sizeof(err_probe));
    g_stub = s;

    /* Frame 1: good, completed into the host's buffer, unreported. */
    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st_one))
	return REASON("no RXFCG for the first frame once handled"
		      " (status 0x%08" PRIx32 ")", st_one);
    printf("    status after frame 1        : 0x%08" PRIx32 "\n", st_one);

    /* Frame 2: fails in its PHY header, so RXPHE joins that RXFCG. */
    dw1000_emulation_rx_next(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG |
			      DW1000_FLG_SYS_STATUS_RXPHE, &st_two))
	return REASON("RXPHE never stood beside RXFCG once handled"
		      " (status 0x%08" PRIx32 "): the plan did not raise a"
		      " PHY header error", st_two);
    printf("    status after frame 2        : 0x%08" PRIx32 "\n", st_two);

    /* The premise. Without a frame held in the other buffer -- pointers
     * apart -- the RXFCG branch has nothing to toggle onto and this step
     * proves nothing, whichever way it ends.
     */
    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("HSRBP and ICRBP are both %d: the good frame is not"
		      " waiting in a buffer of its own", host);
    if (st_two & DW1000_FLG_SYS_STATUS_RXOVRR)
	return REASON("an overrun stands in 0x%08" PRIx32 ": that is a"
		      " different path through the pass", st_two);

    /* The pass. rx_ok asks the medium for frame 3 and waits for the
     * model to complete it, which is the finding's step 3.
     */
    err_probe.active = true;
    bool processed   = dw1000_process_events(dw);

    printf("    status inside rx_ok, entry  : 0x%08" PRIx32 "\n",
	   err_probe.st_cb_entry);
    printf("    status inside rx_ok, frame 3: 0x%08" PRIx32 "\n",
	   err_probe.st_cb_third);
    printf("    status handed to rx_error   : 0x%08" PRIx32 "\n",
	   err_probe.st_error);

    st_after = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    printf("    status after the first pass : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_after, host, ic);

    if (! processed)
	return "dw1000_process_events() reported nothing for a word"
	       " carrying both a good frame and a receive error";
    if (err_probe.rx_ok == 0)
	return "the rx_ok callback never ran for the good frame";
    if (err_probe.id_ok != (int)first)
	return REASON("rx_ok was handed frame %d, want %u",
		      err_probe.id_ok, first);
    if (err_probe.rx_error == 0)
	return "the rx_error callback never ran for RXPHE";
    if (! err_probe.third_taken)
	return REASON("the model did not complete a third frame"
		      " after rx_ok asked for one (status 0x%08" PRIx32 "):"
		      " nothing landed while the pass was running",
		      err_probe.st_cb_third);

    /* The pass after it. Frame 3 is still owed to the host: either it is
     * in the status word the pass left behind, or this second pass hands
     * it to rx_ok. Anything else and it was dropped between the two.
     */
    err_probe.pass2 = true;
    dw1000_process_events(dw);
    err_probe.active = false;

    printf("    second pass                 : %u rx_ok, %u rx_error\n",
	   err_probe.rx_ok_2, err_probe.rx_error_2);

    if (err_probe.rx_ok_2 > 0 || (st_after & DW1000_FLG_SYS_STATUS_RXFCG)) {
	/* Whether frame 3 stood in the word the pass left or not, the
	 * second pass reports it once, and not the first frame again. */
	if (err_probe.rx_ok_2 != 1)
	    return REASON("the second pass raised %u rx_ok, want 1 (frame"
			  " %u, once)", err_probe.rx_ok_2, first + 2);
	if (err_probe.id_ok_2 != (int)(first + 2))
	    return REASON("the second pass reported frame %d, want %u",
			  err_probe.id_ok_2, first + 2);
	return NULL;
    }

    return REASON("frame %u is gone: RXFCG stood with RXPHE (0x%08" PRIx32
		  "), the pass left 0x%08" PRIx32 " with no RXFCG and the"
		  " pointers aligned (%d,%d), and the second pass raised"
		  " %u rx_ok and %u rx_error",
		  first + 2, st_two, st_after, host, ic,
		  err_probe.rx_ok_2, err_probe.rx_error_2);
}

static const char *
step_error_beside_a_good_frame(dw1000_t *dw, struct stub *s)
{
    /* The probe rides callbacks every later step runs as well, so it is
     * put down on every way out of the body, a failing one included. */
    const char *why = step_error_beside_a_good_frame_body(dw, s);
    err_probe.active = false;
    return why;
}

/* The same word, RXPHE beside RXFCG, and the same third frame during
 * rx_ok; then what the error branch does once it has dropped the status
 * and applied the UM 4.1.6 receiver reset. With the receiver wanted
 * (rx_keep_on), it is put back before the rx_error callback runs, not
 * at the end of the pass: PMSC_STATE reads RX inside the callback, and a
 * fourth frame asked for on that enable is complete before the callback
 * returns. The two passes after it hand frames 3 and 4 to rx_ok, in
 * order. The step names the window it closes: a preamble starting
 * between the reset and the end of the pass.
 */
static const char *
step_receiver_back_before_rx_error_body(dw1000_t *dw, struct stub *s)
{
    unsigned    first;
    int         host, ic;
    uint32_t    st_one, st_two;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);

    memset(&err_probe, 0, sizeof(err_probe));
    g_stub = s;

    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st_one))
	return REASON("no RXFCG for the first frame once handled"
		      " (status 0x%08" PRIx32 ")", st_one);
    dw1000_emulation_rx_next(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG |
			      DW1000_FLG_SYS_STATUS_RXPHE, &st_two))
	return REASON("RXPHE never stood beside RXFCG once handled"
		      " (status 0x%08" PRIx32 ")", st_two);
    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("HSRBP and ICRBP are both %d: the good frame is not"
		      " waiting in a buffer of its own", host);
    if (st_two & DW1000_FLG_SYS_STATUS_RXOVRR)
	return REASON("an overrun stands in 0x%08" PRIx32, st_two);

    err_probe.active = true;
    err_probe.window = true;
    dw1000_process_events(dw);

    printf("    PMSC_STATE inside rx_error  : %u (5 is RX, 1 is IDLE)\n",
	   err_probe.pmsc_in_error);
    printf("    fourth frame in rx_error    : %s (status 0x%08" PRIx32 ")\n",
	   err_probe.fourth_taken ? "complete" : "not taken",
	   err_probe.st_error_fourth);

    if (err_probe.rx_ok == 0)
	return "the rx_ok callback never ran for the good frame";
    if (! err_probe.third_taken)
	return REASON("the model did not complete a third frame"
		      " after rx_ok asked for one (status 0x%08" PRIx32 ")",
		      err_probe.st_cb_third);
    if (err_probe.rx_error == 0)
	return "the rx_error callback never ran for RXPHE";
    if (err_probe.pmsc_in_error != 5)
	return REASON("the receiver was still down inside rx_error"
		      " (PMSC_STATE %u, want 5): the pass puts it back only"
		      " at its end, and a preamble starting before then is"
		      " missed", err_probe.pmsc_in_error);
    if (! err_probe.fourth_taken)
	return REASON("the receiver read RX inside rx_error but the fourth"
		      " frame did not complete (status 0x%08"
		      PRIx32 ")", err_probe.st_error_fourth);

    err_probe.pass2 = true;
    dw1000_process_events(dw);
    dw1000_process_events(dw);
    err_probe.active = false;

    printf("    two passes after            : %u rx_ok (frames %d, %d)\n",
	   err_probe.later_ok, err_probe.later_id[0], err_probe.later_id[1]);

    if (err_probe.later_ok != 2)
	return REASON("the two passes after it reported %u frame(s), want"
		      " frames %u and %u", err_probe.later_ok, first + 2,
		      first + 3);
    if (err_probe.later_id[0] != (int)(first + 2) ||
	err_probe.later_id[1] != (int)(first + 3))
	return REASON("the passes after it reported frames %d and %d, want"
		      " %u then %u", err_probe.later_id[0],
		      err_probe.later_id[1], first + 2, first + 3);
    return NULL;
}

static const char *
step_receiver_back_before_rx_error(dw1000_t *dw, struct stub *s)
{
    /* The receiver is the driver's to keep on for this step only; the
     * host's dw1000_rx_start() in deliver() records the wish. */
    g_config->rx_keep_on = 1;
    const char *why = step_receiver_back_before_rx_error_body(dw, s);
    g_config->rx_keep_on = 0;

    /* As in step_error_beside_a_good_frame(): the probe is put down on
     * every way out of the body. */
    err_probe.active = false;
    err_probe.window = false;
    return why;
}


/* A stale good frame, and the driver telling it apart.
 *
 * DW1000.md, "With the buffer pointers aligned, the swinging status bits
 * are the chip's flags, not the buffer's", third
 * observation, and the path the bench reached it by: a frame lands with
 * the receiver not coming back by itself (RXAUTR clear), the host sends,
 * and the event pass that runs while that send is on the air finds
 * RXFCG with no TXFRS. Double buffered, that branch does not enable the
 * receiver over a send: the frame is read out with the receiver off,
 * the clear takes, and the HRBPT after the callback lands the host on
 * the buffer the chip parked on, the two pointers aligned.
 *
 * What the host reads there is the chip's own record of that last
 * reception: RXFCG|RXDFR|LDEDONE again, with RXPRD|RXSFDD|RXPHD clear,
 * over receive registers that select the host's buffer (the frame
 * before the one just read). A masked clear written there does not
 * take; the next receiver enable is what resets them. That is the model
 * side of this step.
 *
 * The driver side is the guard of 273fb9d in dw1000_process_events():
 * the completion's pass, a separate later pass, sees exactly that word
 * and reports nothing, where before it delivered the previous frame a
 * second time with this one's flags.
 */
static const char *
step_stale_frame_told_apart_body(dw1000_t *dw, struct stub *s)
{
    const uint32_t swing  = DW1000_FLG_SYS_STATUS_RXDFR |
			    DW1000_FLG_SYS_STATUS_RXFCG |
			    DW1000_FLG_SYS_STATUS_LDEDONE;
    const uint32_t detect = DW1000_FLG_SYS_STATUS_RXPRD  |
			    DW1000_FLG_SYS_STATUS_RXSFDD |
			    DW1000_FLG_SYS_STATUS_RXPHD;
    uint8_t     payload[16];
    unsigned    first;
    int         host, ic, rc;
    uint32_t    st_frame, st_pass, st_clear, st_txfrs, st_pass2, st_enabled;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    memset(&stale_probe, 0, sizeof(stale_probe));
    memset(payload, 0x5A, sizeof(payload));

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);

    /* Frame 1. With RXAUTR clear the chip idles once it is in, which is
     * the bench's setting and what leaves the host to read it out over
     * its own send.
     */
    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st_frame))
	return REASON("no RXFCG for the frame once handled"
		      " (status 0x%08" PRIx32 ")", st_frame);
    printf("    status after frame 1        : 0x%08" PRIx32 "\n", st_frame);

    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("HSRBP and ICRBP are both %d: the frame is not"
		      " waiting in a buffer of its own", host);

    /* The send, held on the air by the medium until the step lets it
     * go. dw1000_tx_send() reaches IDLE keeping the receiver's events,
     * so the frame's RXFCG is still there, and with no TXFRS beside it:
     * the completion is a pass of its own.
     */
    pthread_mutex_lock(&s->lock);
    s->hold_for_step = true;
    pthread_mutex_unlock(&s->lock);

    stale_probe.active = true;
    rc = dw1000_tx_send(dw, payload, sizeof(payload), DW1000_TX_IMMEDIATE);
    if (rc != 0)
	return REASON("the send over the buffered frame was refused (%d)",
		      rc);
    if (! stub_wait_held(s))
	return "the medium did not hold the send's completion";

    /* The pass over the send. */
    dw1000_process_events(dw);
    st_pass = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    printf("    status after the send's pass: 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_pass, host, ic);

    if (stale_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times over the buffered frame, want 1",
		      stale_probe.rx_ok);
    if (stale_probe.id_ok != (int)first)
	return REASON("rx_ok was handed frame %d, want %u",
		      stale_probe.id_ok, first);
    if (host != ic)
	return REASON("the pass left HSRBP at %d and ICRBP at %d: the"
		      " toggle after the read-out did not land the host on"
		      " the chip's buffer", host, ic);

    /* The model side: the chip's flags, not the buffer's. */
    if ((st_pass & swing) != swing)
	return REASON("with the pointers aligned the word reads 0x%08" PRIx32
		      ": RXFCG|RXDFR|LDEDONE must read set again, the chip's"
		      " record of its last reception", st_pass);
    if (st_pass & detect)
	return REASON("0x%08" PRIx32 " carries RXPRD, RXSFDD or RXPHD: the"
		      " detect bits were cleared with the frame and nothing"
		      " has been received since", st_pass);

    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE, swing);
    st_clear = sys_status(dw);
    printf("    status after a masked clear : 0x%08" PRIx32 "\n", st_clear);
    if ((st_clear & swing) != swing)
	return REASON("a masked clear written with the pointers aligned"
		      " took (0x%08" PRIx32 "): no status write clears the"
		      " chip's own flags", st_clear);

    /* The send lands. The medium held its completion and delivers
     * nothing else meanwhile, so this is the frame leaving the air.
     */
    if (! stub_release_tx_done(s))
	return "the held completion was not delivered and handled";
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_TXFRS, &st_txfrs))
	return REASON("no TXFRS for the held send once it was released"
		      " (status 0x%08" PRIx32 ")", st_txfrs);
    printf("    status at the completion    : 0x%08" PRIx32 "\n", st_txfrs);

    /* The driver side: the completion's pass, carrying the stale word. */
    dw1000_process_events(dw);
    st_pass2 = sys_status(dw);
    printf("    status after that pass      : 0x%08" PRIx32
	   " (%u rx_ok, %u tx_done)\n",
	   st_pass2, stale_probe.rx_ok, stale_probe.tx_done);

    if (stale_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times: the completion's pass took the"
		      " stale RXFCG for a frame and read the host's buffer"
		      " out again (frame %d, first %d)", stale_probe.rx_ok,
		      stale_probe.id_again, stale_probe.id_ok);
    if (stale_probe.tx_done != 1)
	return REASON("tx_done ran %u times, want 1", stale_probe.tx_done);

    /* And the enable is what resets the flags, as the bench has it. */
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0)
	return REASON("dw1000_rx_start() after the completion answered %d,"
		      " not 0", rc);
    st_enabled = sys_status(dw);
    printf("    status once enabled again   : 0x%08" PRIx32 "\n", st_enabled);
    if (st_enabled & swing)
	return REASON("the receiver enable left 0x%08" PRIx32 ": it is what"
		      " resets the chip's flags", st_enabled);

    return NULL;
}

static const char *
step_stale_frame_told_apart(dw1000_t *dw, struct stub *s)
{
    /* RXAUTR clear for this step only, which is how the bench measured
     * it: the receiver that comes back by itself resets the flags at
     * once and there is no stale word to read. The file's other steps
     * need the burst, and the burst needs RXAUTR.
     */
    g_config->rxauto = 0;
    const char *why = step_stale_frame_told_apart_body(dw, s);
    g_config->rxauto = 1;

    stale_probe.active = false;
    pthread_mutex_lock(&s->lock);
    s->hold_for_step = false;
    s->held          = false;
    pthread_mutex_unlock(&s->lock);

    return why;
}


/* The frame whose LDE run a TRXOFF cut.
 *
 * DW1000.md, "A TRXOFF between RXFCG and LDEDONE leaves the frame
 * without its timestamp, and the IC pointer where it was" (5 of 4482
 * and 11 of 4415 deliveries over two duplex soaks). UM 7.2.17 has
 * LDEDONE say "LDE processing done" and UM table 7 swings it with
 * RXDFR, RXFCG and RXFCE; the LDE is what writes RX_TIME, and UM
 * 4.3.2 moves ICRBP for a frame with a good CRC. A
 * TRXOFF that terminates a reception after its payload and CRC are in
 * and before the run leaves the frame with RXFCG and without LDEDONE:
 * RX_TIME still holds the previous frame's stamp, and ICRBP is where it
 * was. The bit never comes afterwards, so there is nothing for the
 * driver to wait for and it waits for nothing: 46 waits of up to 1 ms,
 * 0 of them ever seeing the bit.
 *
 * A receive plan's lde_delay is what makes the window reachable here:
 * it gives the run a length so that a TRXOFF has somewhere to fall
 * inside it. One step, for what the driver does with such a frame.
 *
 * What the driver does is report it through rx_error and offer no
 * payload for it. A survey of every consumer found none
 * that tests LDEDONE in its rx_ok, and in SPANK the status word never
 * reaches the place the timestamp is read, so a frame handed over
 * as a good one is a wrong distance or clock offset in every ranging
 * host and nothing says so. The status word rx_error is handed is the
 * one the pass was entered with, RXFCG set and LDEDONE clear beside a
 * detect bit, which is what a host that wants to count these tests.
 *
 * What the step falsifies is that re-route: with the cut left to the
 * good-frame branch the frame reaches rx_ok and no rx_error runs, and
 * the two assertions below on those two counts both fail.
 */

/* The run is timed on the model's clock from the reception. The step
 * runs on the frozen clock, so the run is not due until the step moves
 * the clock past it: LDEDONE cannot stand at RXFCG, and the TRXOFF falls
 * inside the run however long the host takes.
 */
#define LDE_RUN_LONG_US         20000

static const char *
step_lde_cut_frame_is_an_error_body(dw1000_t *dw, struct stub *s)
{
    const uint64_t run    = DW1000_TX_DELAYED_US(LDE_RUN_LONG_US);
    const uint32_t good   = DW1000_MSK_SYS_STATUS_ALL_RX_GOOD;
    const uint32_t detect = DW1000_FLG_SYS_STATUS_RXPRD  |
			    DW1000_FLG_SYS_STATUS_RXSFDD |
			    DW1000_FLG_SYS_STATUS_RXPHD;
    unsigned    first, second;
    int         host, ic, host_before, ic_before;
    uint32_t    st_frame, st_off, st_pass;
    uint64_t    stamp;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    memset(&lde_probe, 0, sizeof(lde_probe));

    /* The run, armed so that the TRXOFF below falls inside it: that is
     * the cut, which is the case the driver has to report without
     * toggling.
     */
    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .lde_delay = DW1000_TX_DELAYED_US(LDE_RUN_LONG_US) });

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);

    lde_probe.active = true;

    if (! deliver_and_catch(dw, s, DW1000_FLG_SYS_STATUS_RXFCG, &st_frame))
	return REASON("no RXFCG for the frame once handled"
		      " (status 0x%08" PRIx32 ")", st_frame);
    printf("    status at RXFCG            : 0x%08" PRIx32 "\n", st_frame);

    if (st_frame & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE is already set at RXFCG (0x%08" PRIx32 "),"
		      " with the run not yet due", st_frame);
    buffer_pointers(dw, &host_before, &ic_before);
    if (host_before != ic_before)
	return REASON("HSRBP is %d and ICRBP is %d before LDEDONE",
		      host_before, ic_before);

    /* The cut. dw1000_txrx_idle() and not dw1000_txrx_off(): the TRXOFF
     * is the same one, and it is the one the driver's own send path
     * issues (dw1000_tx_send() through _dw1000_tx_idle()), but
     * dw1000_txrx_off() clears ALL_RX_GOOD with it and takes the frame's
     * RXPRD, RXSFDD and RXPHD away. The pass would then read RXFCG with
     * the pointers aligned and no detect bit, which is the stale word of
     * DW1000.md, "With the buffer pointers aligned", and the strip above
     * the good-frame branch would eat it: nothing to report, and nothing
     * to test. A host that means to keep the frame it has been told
     * about uses this call, which is what its @details says.
     */
    dw1000_txrx_idle(dw);
    st_off = sys_status(dw);
    printf("    status after the TRXOFF    : 0x%08" PRIx32 "\n", st_off);
    if (st_off & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE came up across the TRXOFF (0x%08" PRIx32 "),"
		      " issued with the run not yet due: the run was not"
		      " cut", st_off);

    /* The clock then runs through the whole run: a run that was not
     * cut would complete here.
     */
    if ((why = advance(run)) != NULL)
	return why;
    st_off = sys_status(dw);
    if (st_off & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE came up once the cut run's time had passed"
		      " (0x%08" PRIx32 "): the run was not cancelled", st_off);

    dw1000_process_events(dw);
    st_pass = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    printf("    status after the pass      : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_pass, host, ic);
    printf("    the word rx_error got      : 0x%08" PRIx32 "\n",
	   lde_probe.st_error);

    if (lde_probe.rx_ok != 0)
	return REASON("rx_ok ran %u times for the cut frame, want 0: the"
		      " frame has no timestamp of its own and no consumer"
		      " tests LDEDONE, so it is not offered as a good one",
		      lde_probe.rx_ok);
    if (lde_probe.rx_error != 1)
	return REASON("rx_error ran %u times for the cut frame, want 1",
		      lde_probe.rx_error);
    if (! (lde_probe.st_error & DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("rx_error was handed 0x%08" PRIx32 " with RXFCG clear:"
		      " the pass must hand over the word it was entered"
		      " with, not the one it stripped", lde_probe.st_error);
    if (lde_probe.st_error & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("rx_error was handed 0x%08" PRIx32 " with LDEDONE set:"
		      " RXFCG beside a clear LDEDONE is the whole mark of a"
		      " cut run", lde_probe.st_error);
    if (! (lde_probe.st_error & detect))
	return REASON("rx_error was handed 0x%08" PRIx32 " with no detect"
		      " bit: without one the word is the stale aligned"
		      " record and no frame at all", lde_probe.st_error);
    if ((host != ic) || (host != host_before) || (ic != ic_before))
	return REASON("the pass left HSRBP at %d and ICRBP at %d, and they"
		      " were %d and %d before it: ICRBP never moved, so"
		      " nothing may move HSRBP either",
		      host, ic, host_before, ic_before);
    /* The bits the pass could take away are gone: the drop clears the
     * detect bits and LDEDONE, which are single instances. RXFCG and
     * RXDFR are not among them and are not expected to be: with the two
     * pointers on one buffer they read as the chip's own record of its
     * last reception, which no status write clears and which the next
     * receiver enable resets (DW1000.md, "With the buffer pointers
     * aligned, the swinging status bits are the chip's flags, not the
     * buffer's"; modelled in port/emulation, dw/osal/src/status.c,
     * e_rx_live_set_locked()). What that leaves in SYS_STATUS
     * is exactly the stale aligned word the driver's own strip
     * discards, RXFCG with no detect bit beside it, and the two further
     * passes below are what show it discarded.
     */
    if (st_pass & (good & ~(DW1000_FLG_SYS_STATUS_RXFCG |
			    DW1000_FLG_SYS_STATUS_RXDFR)))
	return REASON("0x%08" PRIx32 " still carries a detect bit or"
		      " LDEDONE after the pass: the drop takes the bits"
		      " that are the frame's own", st_pass);

    /* And the next frame is a frame like any other. */
    dw1000_emulation_rx_default(g_emulation, NULL);

    pthread_mutex_lock(&s->lock);
    second = s->next_id;
    pthread_mutex_unlock(&s->lock);

    /* deliver() runs the dw1000_rx_start() this needs: the error route
     * re-arms nothing on its own, no more than it does after an RXPHE,
     * and the host asks for the receiver as it always does.
     */
    if ((why = deliver(dw, s)) != NULL)
	return why;
    stamp = stub_last_stamp(s);
    dw1000_process_events(dw);

    /* The first rx_ok of the step, the cut frame having had none. */
    if (lde_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times over the two frames, want 1",
		      lde_probe.rx_ok);
    if (lde_probe.id_first != (int)second)
	return REASON("rx_ok was handed frame %d, want %u: the cut frame"
		      " (%u) was delivered after all",
		      lde_probe.id_first, second, first);
    if (! (lde_probe.st_first & DW1000_FLG_SYS_STATUS_LDEDONE))
	return REASON("the second frame reached rx_ok as 0x%08" PRIx32
		      " with LDEDONE clear", lde_probe.st_first);
    if (lde_probe.rmarker_first != stamp)
	return REASON("the second frame's rx_ok read RX_TIME 0x%010" PRIx64
		      ", and the medium stamped it 0x%010" PRIx64,
		      lde_probe.rmarker_first, stamp);
    if (lde_probe.rx_error != 1)
	return REASON("rx_error ran %u times over the two frames, want 1",
		      lde_probe.rx_error);

    dw1000_process_events(dw);
    dw1000_process_events(dw);
    if (lde_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times over two further passes, the"
		      " second being frame %d", lde_probe.rx_ok,
		      lde_probe.id_later);
    if (lde_probe.rx_error != 1)
	return REASON("rx_error ran %u times over two further passes",
		      lde_probe.rx_error);

    return NULL;
}

static const char *
step_lde_cut_frame_is_an_error(dw1000_t *dw, struct stub *s)
{
    g_config->rxauto = 0;
    const char *why = frozen(step_lde_cut_frame_is_an_error_body, dw, s);
    g_config->rxauto = 1;

    lde_probe.active = false;
    dw1000_emulation_rx_default(g_emulation, NULL);

    return why;
}

/* A TRXOFF that lands after the model's thread has taken the LDE run
 * off its slot and before the run's action has the mutex.
 *
 * The thread runs every action with the mutex dropped, so the cut of
 * the step above has two places to fall: before the run comes due,
 * where disarming the slot is enough, and in that gap, where the slot
 * is already empty and only the stamp the action carries can say the
 * run was cancelled. dw1000_emulation_timer_hold() keeps the gap open
 * so the TRXOFF lands in it every time. A run that completes anyway
 * writes LDEDONE, the frame's RX_TIME and moves ICRBP after the cut,
 * and a host is then shown a timestamp for a frame the chip dropped.
 *
 * What the action did is read only once it has run: the model counts
 * the actions its thread completes, and the step waits for that count
 * to move past the held one. A sleep instead would read the registers
 * before a thread scheduled late had done anything, and pass whatever
 * the action then went on to write.
 *
 * Both steps run on the frozen clock: the deadline comes due when the
 * step moves the clock to it, and the thread is held from then until the
 * step lets it go. The model is never settled while a deadline is held,
 * since a held action is not done (advance() is not used here).
 */
#define LDE_RUN_SHORT_US        1000

/* Let the held deadline go, and wait for its action to have run. */
static bool
release_held_action(void)
{
    unsigned ran = dw1000_emulation_timer_actions(g_emulation);

    dw1000_emulation_timer_hold(g_emulation, false);
    return dw1000_emulation_timer_wait_actions(g_emulation, ran + 1,
					       HOLD_WAIT_MS);
}

static const char *
step_trxoff_cancels_lde_on_its_way_body(dw1000_t *dw, struct stub *s)
{
    int         host, ic, host_before, ic_before;
    uint32_t    st_frame, st_after;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .lde_delay = DW1000_TX_DELAYED_US(LDE_RUN_SHORT_US) });
    dw1000_emulation_timer_hold(g_emulation, true);

    if (! deliver_and_catch(dw, s, DW1000_FLG_SYS_STATUS_RXFCG, &st_frame))
	return REASON("no RXFCG for the frame once handled"
		      " (status 0x%08" PRIx32 ")", st_frame);

    /* The run's time, to the tick: the thread takes it and is held. */
    dw1000_emulation_clock_advance(DW1000_TX_DELAYED_US(LDE_RUN_SHORT_US));
    if (! dw1000_emulation_timer_wait_held(g_emulation, HOLD_WAIT_MS))
	return REASON("the model's thread took no deadline within %d ms"
		      " of RXFCG: the LDE run never came due", HOLD_WAIT_MS);

    /* The run is taken and waiting: nothing of it is written yet. */
    st_frame = sys_status(dw);
    buffer_pointers(dw, &host_before, &ic_before);
    printf("    status, run held           : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_frame, host_before, ic_before);
    if (st_frame & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE is set while the run is held (0x%08" PRIx32
		      "): the hold is not in the gap", st_frame);

    /* The cut, as in the step above, then the run let go. */
    dw1000_txrx_idle(dw);
    if (! release_held_action())
	return REASON("the held LDE run's action did not run within %d ms"
		      " of its release", HOLD_WAIT_MS);

    st_after = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    printf("    status, run let go         : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_after, host, ic);
    if (st_after & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE came up after the TRXOFF (0x%08" PRIx32 "):"
		      " a run already on its way was not cancelled",
		      st_after);
    if ((host != host_before) || (ic != ic_before))
	return REASON("HSRBP %d and ICRBP %d after the run was let go, and"
		      " they were %d and %d before the TRXOFF: the cut run"
		      " moved the IC pointer", host, ic, host_before,
		      ic_before);
    return NULL;
}

/* A frame arriving while the previous frame's LDE run is still pending:
 * a receive plan whose lde_delay is longer than the gap between two
 * frames, double buffered with RXAUTR. The second frame is dropped and
 * the first completes with its own values: its payload in the buffer,
 * its plan's FP_INDEX at LDEDONE, one ICRBP move and no RXOVRR (UM 4.3.5
 * raises an overrun only with both buffers held). On the frozen clock
 * the burst's two frames both land inside the first frame's run.
 */
#define LDE_FIRST_FP_INDEX      0x111
#define LDE_SECOND_FP_INDEX     0x222

static const char *
step_frame_during_lde_dropped_body(dw1000_t *dw, struct stub *s)
{
    const uint64_t run = DW1000_TX_DELAYED_US(LDE_RUN_LONG_US);
    unsigned    first;
    int         id, host, ic, host_before, ic_before;
    uint16_t    fp_index;
    uint32_t    st;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    dw1000_emulation_rx_next(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .lde_delay = run, .diag.fp_index = LDE_FIRST_FP_INDEX });
    dw1000_emulation_rx_next(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .lde_delay = run, .diag.fp_index = LDE_SECOND_FP_INDEX });

    pthread_mutex_lock(&s->lock);
    first = s->next_id;
    pthread_mutex_unlock(&s->lock);
    buffer_pointers(dw, &host_before, &ic_before);

    start_burst(dw, s, 2);
    if (!frames_landed(s))
	return "the two frames the medium was asked for were not handled";

    id = buffered_frame_id(dw);
    if (id != (int)first)
	return REASON("the buffer holds frame %d during the first frame's"
		      " LDE run, want %u: the second frame overwrote it",
		      id, first);

    if ((why = advance(run)) != NULL)
	return why;
    st = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    fp_index = _dw1000_reg_read16(dw, DW1000_REG_RX_TIME,
				  DW1000_OFF_RX_TIME_FP_INDEX);
    printf("    status after the run       : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d, FP_INDEX 0x%03x)\n", st, host, ic,
	   (unsigned)fp_index);

    if (!(st & DW1000_FLG_SYS_STATUS_LDEDONE))
	return REASON("no LDEDONE once the first frame's run was due"
		      " (0x%08" PRIx32 "): its run was replaced", st);
    if (fp_index != LDE_FIRST_FP_INDEX)
	return REASON("FP_INDEX is 0x%03x at LDEDONE, want the first"
		      " frame's 0x%03x", (unsigned)fp_index,
		      LDE_FIRST_FP_INDEX);
    if (st & DW1000_FLG_SYS_STATUS_RXOVRR)
	return REASON("RXOVRR stands (0x%08" PRIx32 ") with one buffer"
		      " held", st);
    if ((host != host_before) || (ic == ic_before))
	return REASON("HSRBP %d and ICRBP %d after the run, from %d and"
		      " %d: want one ICRBP move, for the first frame",
		      host, ic, host_before, ic_before);
    if ((id = buffered_frame_id(dw)) != (int)first)
	return REASON("the host's buffer holds frame %d after the run,"
		      " want %u", id, first);

    /* The run's second length: the dropped frame armed nothing. */
    if ((why = advance(run)) != NULL)
	return why;
    buffer_pointers(dw, &host, &ic);
    if (ic == ic_before)
	return REASON("ICRBP moved again (%d) a run later: the dropped"
		      " frame completed after all", ic);
    return NULL;
}

static const char *
step_frame_during_lde_dropped(dw1000_t *dw, struct stub *s)
{
    const char *why = frozen(step_frame_during_lde_dropped_body, dw, s);

    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_trxoff_cancels_lde_on_its_way(dw1000_t *dw, struct stub *s)
{
    g_config->rxauto = 0;
    const char *why = frozen(step_trxoff_cancels_lde_on_its_way_body, dw, s);
    g_config->rxauto = 1;

    dw1000_emulation_timer_hold(g_emulation, false);
    dw1000_emulation_rx_default(g_emulation, NULL);

    return why;
}

/* The same gap, for the frame wait timeout: a receive with RX_FWTO set
 * cancelled by a TRXOFF after the model's thread has taken its timeout
 * off the slot, and an untimed receive enabled at once in its place.
 * Both sessions read RX in the model's state, so only the stamp the
 * action carries can tell it that its receive is gone. A timeout that
 * fires anyway raises RXRFTO in the new session and turns its receiver
 * off: a host listening with no timeout set stops hearing anything.
 */
#define RX_FWTO_SHORT_UNITS     1000    /* of about 1.026 us */

#define RX_FWTO_SHORT_TICKS     ((uint64_t)RX_FWTO_SHORT_UNITS * 512 * 128)

static const char *
step_trxoff_cancels_rxto_on_its_way_body(dw1000_t *dw, struct stub *s)
{
    const char *why;
    uint32_t    st;
    unsigned    pmsc;

    (void)s;
    if ((why = restart(dw)) != NULL)
	return why;

    dw1000_rx_set_timeout(dw, RX_FWTO_SHORT_UNITS);
    dw1000_emulation_timer_hold(g_emulation, true);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE | DW1000_RX_NO_DBLBUFF_SYNC);

    /* The timeout's time, to the tick: the thread takes it and is held. */
    dw1000_emulation_clock_advance(RX_FWTO_SHORT_TICKS);
    if (! dw1000_emulation_timer_wait_held(g_emulation, HOLD_WAIT_MS)) {
	why = REASON("the model's thread took no deadline within %d ms:"
		     " the frame wait timeout never came due", HOLD_WAIT_MS);
	goto done;
    }

    /* The cut, a fresh untimed session, then the timeout let go. */
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE | DW1000_RX_NO_DBLBUFF_SYNC);
    if (! release_held_action()) {
	why = REASON("the held timeout's action did not run within %d ms"
		     " of its release", HOLD_WAIT_MS);
	goto done;
    }

    st   = sys_status(dw);
    pmsc = pmsc_state(dw);
    printf("    status, timeout let go     : 0x%08" PRIx32
	   " (PMSC_STATE %u)\n", st, pmsc);
    if ((st & DW1000_FLG_SYS_STATUS_RXRFTO) || (pmsc != 5))
	why = REASON("the cancelled receive's timeout fired into the new"
		     " one (status 0x%08" PRIx32 ", PMSC_STATE %u, want 5)",
		     st, pmsc);

done:
    dw1000_emulation_timer_hold(g_emulation, false);
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);
    return why;
}

static const char *
step_trxoff_cancels_rxto_on_its_way(dw1000_t *dw, struct stub *s)
{
    return frozen(step_trxoff_cancels_rxto_on_its_way_body, dw, s);
}


#if DW1000_WITH_PROPRIETARY_LONG_FRAME
/* Errata 1.4 3.2 (RX-1): a long transmit while a frame is held.
 *
 * "The 129th octet (i.e. buffer offset index[128]) of the second RX
 * buffer ... gets corrupted when the user writes TX data at offsets
 * greater than index 127, and issues a TX send command, before reading
 * the received frame." The send functions refuse that send rather than
 * corrupt the held frame.
 *
 * This step exists only in a long frame build, and that is the finding
 * as much as the guard is: without proprietary long frames
 * dw1000_tx_get_frame_maxsize() is 127, the largest payload is 125, and
 * no host can write past TX index 124 however hard it tries. The
 * erratum is unreachable in the configuration everything here ships in.
 */
static const char *
step_errata_rx1(dw1000_t *dw, struct stub *s)
{
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    if ((why = deliver(dw, s)) != NULL)
	return why;

    memset(&rx_probe, 0, sizeof(rx_probe));
    rx_probe.active   = true;
    rx_probe.rx1_mode = true;
    bool processed    = dw1000_process_events(dw);
    rx_probe.active   = false;

    if (! processed || ! rx_probe.called)
	return "the rx_ok callback never ran, so nothing was held";

    if (rx_probe.rx1_long_rc != DW1000_TX_ERR_BUFFER_HELD)
	return REASON("a 129 byte payload while a frame was held answered"
		      " %d, not DW1000_TX_ERR_BUFFER_HELD (%d): that write"
		      " reaches TX index 128",
		      rx_probe.rx1_long_rc, DW1000_TX_ERR_BUFFER_HELD);
    if (rx_probe.rx1_short_rc != 0)
	return REASON("a 128 byte payload was refused while a frame was"
		      " held (%d): the guard is one byte too eager",
		      rx_probe.rx1_short_rc);
    return NULL;
}

/* Errata 1.4 3.2 (RX-1), before the pass: a frame has landed and no
 * dw1000_process_events() has reported it, so the driver holds nothing
 * (rx_held is the pass's own) while the chip holds a frame the host has
 * not read. A 200 octet send then reaches TX index 128 just the same,
 * and must be refused just the same. The model does not corrupt the
 * buffer as the chip would, so the refusal is what is checked.
 */
static const char *
step_errata_rx1_unreported(dw1000_t *dw, struct stub *s)
{
    static uint8_t big[200];
    const char *why;
    uint32_t    st;

    if ((why = restart(dw)) != NULL)
	return why;

    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! ((st = sys_status(dw)) & DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("no frame stands before the send (SYS_STATUS"
		      " 0x%08" PRIx32 ")", st);
    if (dw->rx_held)
	return "rx_held is set with no pass run: not the unreported case";

    memset(big, 0x33, sizeof(big));
    const int rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_BUFFER_HELD)
	return REASON("a 200 byte payload with an unreported frame standing"
		      " answered %d, not DW1000_TX_ERR_BUFFER_HELD (%d):"
		      " that write reaches TX index 128",
		      rc, DW1000_TX_ERR_BUFFER_HELD);
    return NULL;
}
#endif


/*----------------------------------------------------------------------*/
/* Harness                                                              */
/*----------------------------------------------------------------------*/

static bool
stub_start(struct stub *s, const char *path, pthread_t *thread)
{
    struct sockaddr_un addr;

    memset(s, 0, sizeof(*s));
    s->fd      = -1;
    s->corrupt = -1;
    pthread_mutex_init(&s->lock, NULL);
    pthread_cond_init(&s->changed, NULL);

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

/* The carrier integrator is not in the swinging set (UM table 7), so a
 * frame that lands in the other buffer while rx_ok reads this one out
 * overwrites it. The driver samples it in the pass, as it does
 * DRX_RXPACC_NOSAT, and what rx_ok is handed must be this frame's.
 *
 * Two values the model reports for two frames, the first negative so
 * the 21-bit sign extension is exercised: rx_ok of the first asks for
 * the second and waits for it, then reads the integrator again. The
 * live register must by then hold the second value (else the step proves
 * nothing), and the driver must still report the first, converted by
 * UM 7.2.40.11 with this file's radio, channel 5 at 6.8 Mbps. The pass
 * after it must report the second.
 *
 * Run with rxauto clear, the one configuration in which the chip's
 * integrator can be read at all (RXAUTR clears it: DW1000.md); the
 * driver re-enables early itself, double buffered, which is what lets
 * the second frame land during rx_ok. With rxauto set again the drift
 * must be NAN, not a 0 that reads as no offset.
 */
static const char *
carrier_integrator_is_the_frames(dw1000_t *dw, struct stub *s)
{
    const int32_t first  = -1000;
    const int32_t second =  2000;
    uint32_t    st;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    memset(&car_probe, 0, sizeof(car_probe));
    car_probe.next = second;
    g_stub = s;

    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .carrier_integrator = first });
    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st))
	return REASON("no RXFCG for the first frame once handled"
		      " (status 0x%08" PRIx32 ")", st);

    car_probe.active = true;
    dw1000_process_events(dw);
    dw1000_process_events(dw);
    car_probe.active = false;
    dw1000_emulation_rx_default(g_emulation, NULL);

    printf("    integrator: entry %" PRId32 ", after %" PRId32
	   ", live %" PRId32 ", next pass %" PRId32 "\n",
	   car_probe.cint_entry, car_probe.cint_after,
	   car_probe.cint_live, car_probe.cint_second);

    if (car_probe.rx_ok == 0)
	return "the rx_ok callback never ran for the first frame";
    if (car_probe.cint_entry != first)
	return REASON("rx_ok was handed integrator %" PRId32 ", want %" PRId32,
		      car_probe.cint_entry, first);
    if (! car_probe.next_taken)
	return "the model did not complete a second frame after"
	       " rx_ok asked for one";
    if (car_probe.cint_live != second)
	return REASON("the live register holds %" PRId32 ", want %" PRId32
		      ": the second frame did not overwrite it, and the step"
		      " proves nothing", car_probe.cint_live, second);
    if (car_probe.cint_after != first)
	return REASON("once the second frame was in, rx_ok was handed %"
		      PRId32 ", the next frame's, want %" PRId32,
		      car_probe.cint_after, first);

    /* -Cint * 2^-17 / (2 * 1024 / 998.4e6) / 6489.6e6 */
    double want = -(double)first / 131072.0 / (2.0 * 1024.0 / 998.4e6)
		  / 6489.6e6;
    /* Written so that a NAN fails it rather than passing: every
     * comparison with a NAN is false. */
    if (! (fabs(car_probe.drift - want) <= 1e-15))
	return REASON("dw1000_rx_get_carrier_drift() gave %.6e, want %.6e",
		      car_probe.drift, want);
    if (! (car_probe.drift > 0.0))
	return "a negative integrator (local slower) gave a non-positive"
	       " drift: the sign is not the time tracking's";

    if (car_probe.rx_ok < 2)
	return "the pass after it never reported the second frame";
    if (car_probe.cint_second != second)
	return REASON("the second frame was handed %" PRId32 ", want %" PRId32,
		      car_probe.cint_second, second);

    return NULL;
}

/* The step proper runs with rxauto clear from start to finish: the
 * driver reads the flag at call time, through the config it keeps a
 * pointer to, so clearing it for the restart alone would leave every
 * drift in the step NAN. Restored on every path, then the NAN itself
 * is asked for, rxauto set and double buffered.
 */
static const char *
step_carrier_integrator_is_the_frames(dw1000_t *dw, struct stub *s)
{
    const char *why;

    g_config->rxauto = 0;
    why = carrier_integrator_is_the_frames(dw, s);
    g_config->rxauto = 1;
    if (why != NULL)
	return why;

    if ((why = restart(dw)) != NULL)
	return why;
    if (! isnan(dw1000_rx_get_carrier_drift(dw)))
	return "with rxauto set, double buffered, the carrier drift is a"
	       " number, not NAN";
    return NULL;
}

/* Whether the driver's eight values are the model's, field by field. */
static bool
diag_is(const dw1000_rxdiag_t *got,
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

#define DIAG_FMT "rxpacc %u nosat %u fp_index %u ampl %u/%u/%u"	\
		 " noise %u cir %u"
#define DIAG_ARGS(d)							\
    (unsigned)(d).rxpacc, (unsigned)(d).rxpacc_nosat,			\
    (unsigned)(d).fp_index, (unsigned)(d).fp_ampl1,			\
    (unsigned)(d).fp_ampl2, (unsigned)(d).fp_ampl3,			\
    (unsigned)(d).std_noise, (unsigned)(d).cir_pwr

/* The eight raw receive values dw1000_rx_get_diagnostics() reads are the
 * frame's, double buffered: a first frame is given one set, and from
 * inside its rx_ok a second frame is given another and lands in the
 * other buffer. Six of the eight swing with the buffer (RX_FINFO,
 * RX_FQUAL, RX_TIME: UM table 7); DRX_RXPACC_NOSAT does not, the second
 * frame overwrites it, and the driver must hand back the value it
 * sampled for the first. Every field differs between the two sets, so
 * a value read from the wrong frame cannot pass for the right one. The
 * pass after it must report the second set.
 */
static const char *
step_rx_diagnostics_are_the_frames(dw1000_t *dw, struct stub *s)
{
    static const struct dw1000_emulation_rx_diagnostics first = {
	.rxpacc   = 0x101, .rxpacc_nosat = 0x102,
	.fp_index = 0x1103, .fp_ampl1 = 0x1104, .fp_ampl2 = 0x1105,
	.fp_ampl3 = 0x1106, .std_noise = 0x1107, .cir_pwr = 0x1108,
    };
    static const struct dw1000_emulation_rx_diagnostics second = {
	.rxpacc   = 0x201, .rxpacc_nosat = 0x202,
	.fp_index = 0x2203, .fp_ampl1 = 0x2204, .fp_ampl2 = 0x2205,
	.fp_ampl3 = 0x2206, .std_noise = 0x2207, .cir_pwr = 0x2208,
    };
    uint32_t    st;
    const char *why;

    if ((why = restart(dw)) != NULL)
	return why;

    memset(&diag_probe, 0, sizeof(diag_probe));
    diag_probe.next = second;
    g_stub = s;

    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .diag = first });
    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st))
	return REASON("no RXFCG for the first frame once handled"
		      " (status 0x%08" PRIx32 ")", st);

    diag_probe.active = true;
    dw1000_process_events(dw);
    dw1000_process_events(dw);
    diag_probe.active = false;
    dw1000_emulation_rx_default(g_emulation, NULL);

    printf("    entry: " DIAG_FMT "\n", DIAG_ARGS(diag_probe.entry));
    printf("    after: " DIAG_FMT "\n", DIAG_ARGS(diag_probe.after));
    printf("    next pass: " DIAG_FMT "\n", DIAG_ARGS(diag_probe.second));

    if (diag_probe.rx_ok == 0)
	return "the rx_ok callback never ran for the first frame";
    if (! diag_is(&diag_probe.entry, &first))
	return REASON("rx_ok was handed " DIAG_FMT ", want " DIAG_FMT,
		      DIAG_ARGS(diag_probe.entry), DIAG_ARGS(first));
    if (! diag_probe.next_taken)
	return "the model did not complete a second frame after"
	       " rx_ok asked for one";
    if (diag_probe.nosat_live != second.rxpacc_nosat)
	return REASON("the live DRX_RXPACC_NOSAT holds %u, want %u: the"
		      " second frame did not overwrite it, and the step"
		      " proves nothing", (unsigned)diag_probe.nosat_live,
		      (unsigned)second.rxpacc_nosat);
    if (! diag_is(&diag_probe.after, &first))
	return REASON("once the second frame was in, rx_ok was handed "
		      DIAG_FMT ", want " DIAG_FMT,
		      DIAG_ARGS(diag_probe.after), DIAG_ARGS(first));
    if (diag_probe.rx_ok < 2)
	return "the pass after it never reported the second frame";
    if (! diag_is(&diag_probe.second, &second))
	return REASON("the second frame was handed " DIAG_FMT ", want "
		      DIAG_FMT, DIAG_ARGS(diag_probe.second),
		      DIAG_ARGS(second));
    return NULL;
}

/* A frame that fails its CRC is handed to rx_bad_frame, whole, and
 * rx_error follows with the same status. One damaged frame, then the
 * pass, with the callback registered and then with it NULL: the second
 * run is rx_error alone, with the word the first run saw.
 */
static const char *
bad_frame_run(dw1000_t *dw, struct stub *s, bool with_cb, uint32_t *word)
{
    uint8_t     want[BURST_FRAME_LEN];
    uint32_t    st;
    unsigned    first;
    const char *why;

    /* Without RXAUTR: the next receiver enable undoes the chip's own
     * record of the frame (port/emulation/README.md), and a status
     * read after the re-enable would no longer carry RXFCE.
     */
    g_config->rxauto = 0;
    if ((why = restart(dw)) != NULL)
	return why;

    memset(&bad_probe, 0, sizeof(bad_probe));
    g_stub = s;
    g_config->cb.rx_bad_frame = with_cb ? cb_rx_bad_probe : NULL;

    pthread_mutex_lock(&s->lock);
    first      = s->next_id;
    s->corrupt = 0;
    pthread_mutex_unlock(&s->lock);

    if ((why = deliver(dw, s)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCE, &st))
	return REASON("no RXFCE for the damaged frame once handled"
		      " (status 0x%08" PRIx32 ")", st);

    bad_probe.active = true;
    dw1000_process_events(dw);
    bad_probe.active = false;

    if (bad_probe.error_count != 1)
	return REASON("rx_error ran %u times, want 1", bad_probe.error_count);
    if (! (bad_probe.error_status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the rx_error status (0x%08" PRIx32 ")",
		      bad_probe.error_status);
    *word = bad_probe.error_status;

    if (! with_cb) {
	if (bad_probe.bad_count != 0)
	    return "rx_bad_frame ran with the callback NULL";
	return NULL;
    }

    if (bad_probe.bad_count != 1)
	return REASON("rx_bad_frame ran %u times, want 1",
		      bad_probe.bad_count);
    if (bad_probe.bad_seq >= bad_probe.error_seq)
	return "rx_bad_frame did not run before rx_error";
    if (bad_probe.bad_status != bad_probe.error_status)
	return REASON("rx_bad_frame got 0x%08" PRIx32 ", rx_error got"
		      " 0x%08" PRIx32, bad_probe.bad_status,
		      bad_probe.error_status);
    if (bad_probe.length != BURST_FRAME_LEN)
	return REASON("rx_bad_frame reports %zu bytes, want %d",
		      bad_probe.length, BURST_FRAME_LEN);

    burst_frame(want, first);
    want[BURST_FRAME_LEN - 1] ^= 0xFF;
    if (memcmp(bad_probe.data, want, BURST_FRAME_LEN) != 0)
	return "the frame read in rx_bad_frame is not the damaged frame"
	       " the medium sent";
    if (bad_probe.stamp != s->last_rx_stamp)
	return REASON("RX_STAMP read in rx_bad_frame is 0x%010" PRIx64
		      ", the medium sent 0x%010" PRIx64, bad_probe.stamp,
		      s->last_rx_stamp);
    if (bad_probe.host != bad_probe.ic)
	return REASON("HSRBP %d and ICRBP %d differ at a bad frame",
		      bad_probe.host, bad_probe.ic);
    return NULL;
}

static const char *
step_rx_bad_frame(dw1000_t *dw, struct stub *s)
{
    uint32_t    with, without;
    const char *why;

    why = bad_frame_run(dw, s, true, &with);
    if (why == NULL)
	why = bad_frame_run(dw, s, false, &without);
    g_config->cb.rx_bad_frame = NULL;
    g_config->rxauto = 1;
    if (why != NULL)
	return why;
    if (with != without)
	return REASON("rx_error got 0x%08" PRIx32 " with rx_bad_frame and"
		      " 0x%08" PRIx32 " without", with, without);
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

    static struct dw1000_ioline ioline_irq   = { .line = DW1000_IOLINE_IRQ   };
    static struct dw1000_ioline ioline_reset = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t spi;

    /* Double buffered, and with the receiver re-enabling itself: UM
     * 4.3.1 recommends the pair, and without the second the burst the
     * medium sends would be one frame followed by silence.
     */
    static dw1000_config_t config = {
	.spi              = &spi,
	.irq              = &ioline_irq,
	.reset            = &ioline_reset,
	.wakeup           = NULL,
	.leds             = 0,
	.lde_loading      = 1,
	.dblbuff          = 1,
	.rxauto           = 1,
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	/* Present but empty. Nothing here waits on a callback (the steps
	 * read registers), but dw1000_initialise() unmasks only the
	 * events it has somewhere to report, and one step needs RXFCG
	 * unmasked to have an IRQS worth checking.
	 */
	.cb.tx_done       = cb_tx_done_probe,
	.cb.rx_ok         = cb_rx_probe,
	.cb.rx_error      = cb_rx_error_probe,
	.cb.rx_timeout    = cb_nothing,
    };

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
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
	.proprietary.long_frames = 1,
#endif
    };

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(60);

    if (!make_socket_dir("dblbuff", dir, sizeof(dir), sockpath, sizeof(sockpath))) {
	fprintf(stderr, "dblbuff: cannot make a socket directory\n");
	return 1;
    }
    if (!stub_start(&stub, sockpath, &stub_thread)) {
	fprintf(stderr, "dblbuff: cannot start the stub medium: %s\n",
		strerror(errno));
	return 1;
    }
    if ((rsvc = rsvc_open(sockpath, (char *)"dblbuff", NULL)) == NULL) {
	fprintf(stderr, "dblbuff: rsvc_open failed\n");
	return 1;
    }

    /* Before any model exists, which is when a clock may be installed.
     * It runs as real time does until a step freezes it. */
    dw1000_emulation_clock_set(dw1000_emulation_clock_test());

    emulation = dw1000_emulation_create(rsvc, line_cb, NULL);
    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    if (rsvc_o(rsvc, RSVC_SEED_GET, &seed, &seedlen) < 0) {
	fprintf(stderr, "dblbuff: RSVC_SEED_GET failed\n");
	return 1;
    }

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0) {
	fprintf(stderr, "dblbuff: dw1000_initialise failed\n");
	return 1;
    }
    if (dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "dblbuff: dw1000_configure failed\n");
	return 1;
    }

    /* No receive timeout: a step that waits for a burst must not have
     * the receiver switch itself off underneath it.
     */
    dw1000_rx_set_timeout(&dw, 0);
    dw1000_rx_set_timeout_preamble(&dw, 0);

    g_config    = &config;
    g_radio     = radio;
    g_emulation = emulation;
    g_rsvc      = rsvc;

    step("aligned at reset",        step_aligned_at_reset(&dw, &stub));
    step("one frame moves ICRBP",   step_one_frame_moves_ic(&dw, &stub));
    step("two frames, two sets",    step_two_frames_two_sets(&dw, &stub));
    step("second frame interrupts", step_second_frame_interrupts(&dw, &stub));
    step("bad crc keeps buffer",    step_bad_crc_keeps_buffer(&dw, &stub));
    step("three frames overrun",    step_overrun(&dw, &stub));
    step("single buffered",         step_single_buffered(&dw, &stub));
    step("dblbuff needs rx_error",  step_dblbuff_needs_rx_error(&dw, &stub));
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
    step("errata RX-1 long send",   step_errata_rx1(&dw, &stub));
    step("errata RX-1 long send before the pass",
                                    step_errata_rx1_unreported(&dw, &stub));
#endif
    step("frame held across txrx_off",
                                    step_hold_survives_txrx_off(&dw, &stub));
    step("a queued frame survives rx_start",
                                    step_rx_start_keeps_a_queued_frame(&dw, &stub));
    step("an error beside a good frame",
                                    step_error_beside_a_good_frame(&dw, &stub));
    step("the receiver is back before rx_error",
                                    step_receiver_back_before_rx_error(&dw, &stub));
    step("a stale frame is told apart",
                                    step_stale_frame_told_apart(&dw, &stub));
    step("a cut LDE run is an error",
                                    step_lde_cut_frame_is_an_error(&dw, &stub));
    step("a TRXOFF cancels an LDE run already on its way",
                                    step_trxoff_cancels_lde_on_its_way(&dw, &stub));
    step("a frame during an LDE run is dropped",
                                    step_frame_during_lde_dropped(&dw, &stub));
    step("a TRXOFF cancels a frame wait timeout already on its way",
                                    step_trxoff_cancels_rxto_on_its_way(&dw, &stub));
    step("the carrier integrator is the frame's",
                                    step_carrier_integrator_is_the_frames(&dw, &stub));
    step("the receive diagnostics are the frame's",
                                    step_rx_diagnostics_are_the_frames(&dw, &stub));

    step("a bad frame reaches rx_bad_frame before rx_error",
                                    step_rx_bad_frame(&dw, &stub));

    dw1000_txrx_off(&dw);
    /* The three steps, in the order dw1000/emulation.h insists on:
     * stop the model's thread, close the connection (which joins the
     * reader), and only then free the model.
     */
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
