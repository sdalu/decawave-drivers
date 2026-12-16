/*
 * Copyright (c) 2019
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>
#include <stdio.h>
#include <poll.h>
#include <signal.h>
#include <string.h>
#include <inttypes.h>
#include <time.h>

#include <bitters.h>
#include <dw1000/dw1000_validate.h>

#include "config.h"
#include "cmdline.h"
#include "uwb.h"
#include "eth.h"
#include "capture.h"
#include "wire.h"
#include "pcapng.h"
#include "dissect.h"
#include "drain.h"
#include "forward.h"
#include "log.h"

#ifndef __arraycount
#define	__arraycount(__x)	(sizeof(__x) / sizeof(__x[0]))
#endif

/* A bound on how long a missed interrupt edge can go unnoticed, and
 * nothing else: every real wake-up arrives on the interrupt's file
 * descriptor. The same one second probe/app/unix/main.c uses, for the
 * same reason and with the same reasoning behind it. A loop that
 * waited forever would, if an edge were ever missed, sit in poll(2)
 * with frames arriving and never look.
 */
#define POLL_TIMEOUT_MS		1000

/* The compile-time dissector route.
 *
 * build.sh defines this to the registration symbol exported by the tree
 * named in DISSECTORS=, and defines it to nothing at all when there is no
 * such tree, which is why every use of it is inside #ifdef rather than
 * behind a runtime test. The macro is the symbol's NAME, so the extern
 * below declares whatever that tree calls its entry point and this file
 * needs to know nothing about it.
 */
#ifdef SNIFFER_DISSECT_INIT
extern void SNIFFER_DISSECT_INIT(void);
#endif



/* Producer half of the ring, and nothing else.
 *
 * Under double buffering this runs with the receiver already armed and the
 * next frame landing in the other buffer, so it does the one thing that
 * cannot wait (the read-outs, inside capture_put()) and returns. The
 * per-frame line and the blocking sendmsg(2) and write(2) happen on the
 * forwarding thread (_forwarder() below), on what the ring holds. It
 * must not re-enable the receiver: the driver already did. See
 * capture.c.
 *
 * The ranging bit is passed on rather than dropped: it is one bit the
 * chip knows about the frame and a consumer cannot recover.
 */
static void
_rx_ok(uint32_t status, size_t length, bool ranging) {
    (void)status;

    capture_put(length, ranging);
}


/* The same, for a frame that failed its CRC: taken off the chip here and
 * flagged, and not counted with the good ones. Always registered: there
 * is no option to leave bad frames out, because what the sniffer cannot
 * verify is still what was on the air. */
static void
_rx_bad_frame(uint32_t status, size_t length) {
    (void)status;

    capture_put_bad(length);
}


/* The one stop flag, set by SIGINT and SIGTERM and by the forwarder
 * (--count reached, no output left), read by the reader's loop().
 *
 * A signal must not kill the program outright: that would throw away the
 * whole reception account, how many frames were captured, how many were
 * lost where, and how close the ring came to overflowing. Those numbers
 * are the answer to "is this capture complete?", so the one keystroke
 * every run ends with must not be the one that discards them.
 *
 * A C11 atomic rather than a volatile sig_atomic_t, because it is shared
 * by two threads as well as written from a signal handler: sig_atomic_t
 * is atomic against a handler only, not between threads, and the handler
 * cannot take a mutex. A lock-free atomic is the one kind of object both
 * a handler and another thread may touch, hence the assertion.
 */
static_assert(ATOMIC_BOOL_LOCK_FREE == 2,
	      "the stop flag is written from a signal handler");
static atomic_bool stop_requested;

/* The second SIGINT or SIGTERM gives up the drain. The first only asks
 * for the stop above, and the run then waits for the forwarder to send
 * what the ring holds; a reader that is slow, or has stopped reading,
 * would hold that wait for as long as it likes. The count is of both
 * signals together; the flag is set by the second and stays set, and a
 * third changes nothing. Lock-free for the same reason as the stop flag.
 */
static_assert(ATOMIC_INT_LOCK_FREE == 2,
	      "the signal count is written from a signal handler");
static atomic_uint signal_count;
static atomic_bool abandon_requested;

/* Set by the forwarding thread as its last act, so that the main thread
 * can wait for it without a join, which has no timeout. */
static atomic_bool forwarder_done;

static void
_on_signal(int sig) {
    (void)sig;
    atomic_store(&stop_requested, true);
    if (atomic_fetch_add(&signal_count, 1) >= 1)
	atomic_store(&abandon_requested, true);
}




struct config config = {
    .ifname_default = "eth0",
    .ifname         = config.ifname_default,
    .verbose        = 0,
    .proto          = 9999,
    .tx_antd        = -1,
    .rx_antd        = -1,
    .channel        = 5,
    .bitrate        = 6800,
    .prf            = 64,
    .tx_pcode       = 10,
    .rx_pcode       = 10,
    .tx_plen        = 128,
    .rx_pac         = 8,
    .sfd_decawave   = 0,	/* the Decawave SFD only on --sfd=decawave */
    .pcapng         = NULL,
    .count          = 0,
    .stats          = 0,
    .no_metadata    = 0,
    .no_dblbuff     = 0,
};




/* Radio configuration of the DW1000
 *
 * UM §9.3  : Data rate, preamble length, PRF
 * UM §4.1.1: Preamble detection
 * UM §10.5 : UWB channels and preamble codes
 *
 * Recommanded preamble length for the following bitrates:
 *  6800 kbps :   64 or  128 or  256
 *   850 kbps :  256 or  512 or 1024
 *   110 kbps : 2048 or 4096
 *
 * PLEN (Preamble length) / PAC (Preamble Acquisition Chunk)
 *   tx_plen: 64 | 128 | 256 | 512 | 1024 | 1536 | 2048 | 4096
 *   rx_pac : 8  | 8   | 16  | 16  | 32   | 64   | 64   | 64
 *
 * Recommanded preamble codes according to selected channel and PRF:
 *  Channel | Preamble codes | Preamble codes
 *          | for 16MHz PRF  | for 64 MHz PRF
 * ---------+----------------+----------------
 *     1    |     1, 2       |  9, 10, 11, 12
 *     2    |     3, 4       |  9, 10, 11, 12
 *     3    |     5, 6       |  9, 10, 11, 12
 *     4    |     7, 8       | 17, 18, 19, 20
 *     5    |     3, 4       |  9, 10, 11, 12
 *     7    |     7, 8       | 17, 18, 19, 20
 */
static struct dw1000_radio dw1000_radio = {
    .channel          = 5, // Possible to use 2 or 5 with the same parameters
    .bitrate          = DW1000_BITRATE_6800KBPS,
    .prf              = DW1000_PRF_64MHZ,
    .tx_plen          = DW1000_PLEN_128, // UM §9.3
    .rx_pac           = DW1000_PAC8,     // UM §4.1
    .tx_pcode         = 10,              // UM §10.5
    .rx_pcode         = 10,              // UM §10.5
#if DW1000_WITH_PROPRIETARY_SFD || DW1000_WITH_PROPRIETARY_LONG_FRAME
    .proprietary      = {
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
       .long_frames  = 0,
#endif
#if DW1000_WITH_PROPRIETARY_SFD
       .sfd          = 0,
#endif
    },
#endif
#if DW1000_WITH_SFD_TIMEOUT
    .sfd_timeout      = DW1000_SFD_TIMEOUT_MAX
#endif
};


/* UWB hardware configuration
 * Antenna delay (-1 -> using default value)
 */
static struct uwb_config uwb_config = {
    .antenna        = { .tx_delay = -1, .rx_delay = -1 },
    .frame_delivery = _rx_ok,
    .bad_frame_delivery = _rx_bad_frame,
    .dblbuff        = true,
};




/*======================================================================*/
/* Reporting                                                            */
/*======================================================================*/

/* One line per frame, only with -v. It stays out of the callback for the
 * reason the whole ring exists; here it costs the forwarding loop time
 * and nothing else. Without -v the program is quiet once running, which
 * is what you want at any real frame rate.
 */
static void
_report_frame(const struct capture_frame *frame, const char *note)
{
    char meta[160];

    meta[0] = '\0';
    if (frame->flags & CAPTURE_F_METADATA) {
	const struct capture_meta *m = &frame->meta;
	int  n = snprintf(meta, sizeof(meta), " rx_time=%" PRIu64, m->rx_time);

	if ((n > 0) && ((size_t)n < sizeof(meta))) {
	    if (m->power_signal == CAPTURE_POWER_NONE) {
		snprintf(meta + n, sizeof(meta) - n, " signal=n/a");
	    } else {
		snprintf(meta + n, sizeof(meta) - n, " signal=%.1fdBm",
			 m->power_signal / 1000.0);
	    }
	}
    }

    INFO("rx seq=%" PRIu32 " len=%zu/%zu%s%s%s%s%s%s",
	 frame->seq, frame->length, frame->reported,
	 (frame->flags & CAPTURE_F_BAD_FCS)   ? " BAD-FCS"   : "",
	 (frame->flags & CAPTURE_F_TRUNCATED) ? " TRUNCATED" : "",
	 (frame->flags & CAPTURE_F_RANGING)   ? " ranging"   : "",
	 meta,
	 (note != NULL) ? " | " : "", (note != NULL) ? note : "");
}


/*======================================================================*/
/* The loop                                                             */
/*======================================================================*/

/* The sinks forward.c hands each frame to, in the order they run: the
 * -v line, the pcapng file, the ethernet link. Built by _sinks_init()
 * from the command line, once, before the loop starts. The -v line is a
 * sink rather than a callback so that forward.c needs no
 * knowledge of this file's reporting and stays portable. */
#define SINKS_MAX	3

static struct forward_sink sinks[SINKS_MAX];
static size_t              nsinks;

/* The ethernet sink's context: where to send. */
struct eth_sink {
    const uint8_t *dst;
    bool           warned;	/* the busy link has been reported */
};

/* Context of the ethernet sink. forward.c counts its drops. */
static struct eth_sink     eth_ctx;

/* The forwarding thread's arguments. What it counts it publishes into
 * capture.c (forward_run()), and the account reads it from there. */
struct forwarder {
    struct forward_opts opts;
    unsigned long       count;	/* --count, 0 for no limit */
};

static struct forwarder    fwd;

/* The dissector --dissect-filter named, for the account: set once in
 * main() after it is selected, valid until dissect_close_all(). */
static struct dissect_info filter_info;
static bool                filter_set;

static_assert(SINKS_MAX <= CAPTURE_SINKS_MAX,
	      "capture_forwarded() carries every sink's counts");

/* The reception account, on the way out and on --stats.
 *
 * Both halves of it, which is the point: the ring's overrun is the
 * forwarder failing to keep up, the chip's is the reader failing to read
 * out fast enough, and they are fixed by different things. high_water
 * against the ring's depth is what says whether a dissector or an output
 * is too slow for the traffic.
 *
 * Called from the reader thread only, during the run and after the join
 * alike, so the periodic line and the total cannot disagree. Everything
 * but the chip's error counts comes from one snapshot taken under the
 * ring's lock, the forwarder's last published counts included: a
 * forwarder blocked in an output still gets its account printed. The
 * chip's error counts are written and read by this thread alone. The
 * sinks' names and output flags, and the dissector count, are set before
 * the forwarder starts and never change.
 */
static void
_report_stats(const char *what)
{
    const struct capture_stats      cs = capture_stats();
    const struct capture_forwarded *fw = &cs.fwd;
    const struct uwb_rx_errors     *re = uwb_rx_errors();

    WARN("%s: captured %" PRIu64 " good and %" PRIu64
	 " bad (FCS failed), taken from the ring %" PRIu64
	 ", ring high-water %" PRIu64 "/%u",
	 what, cs.captured, cs.captured_bad, cs.consumed, cs.high_water,
	 CAPTURE_RING_DEPTH);

    WARN("%s: delivered %" PRIu64, what, fw->delivered);

    /* The one place the filter's drops are counted: dissect.c's. */
    if (filter_set)
	WARN("%s: filter '%s' (%s): dropped %" PRIu64, what, filter_info.name,
	     filter_info.loaded ? "loaded" : "compiled-in",
	     fw->dissect.dropped);

    /* fw->nsinks is 0 only before the forwarder's first publish. */
    for (size_t i = 0; i < fw->nsinks; i++) {
	const struct capture_sink_stats *ss = &fw->sink[i];

	if (sinks[i].output)
	    WARN("%s: %s: %" PRIu64 " written%s", what, sinks[i].name,
		 ss->written, ss->failed ? ", FAILED" : "");
	if (ss->dropped)
	    WARN("%s: %s: %" PRIu64 " dropped (link busy)", what, sinks[i].name,
		 ss->dropped);
    }

    if (cs.captured_after_stop)
	WARN("%s: captured after the stop %" PRIu64, what,
	     cs.captured_after_stop);

    if (cs.overrun || cs.truncated)
	WARN("%s: lost %" PRIu64 " to the ring (forwarding fell behind),"
	     " truncated %" PRIu64,
	     what, cs.overrun, cs.truncated);

    if (dissect_count() > 0) {
	/* described and unrecognised only move when a line was actually
	 * wanted (that is, under -v or -w): a run with neither never asks
	 * a dissector to describe anything, so they stay at zero. */
	WARN("%s: dissected %" PRIu64 ", unrecognised %" PRIu64,
	     what, fw->dissect.described, fw->dissect.unrecognised);
    }

    if (re->total)
	WARN("%s: chip errors %lu"
	     " (overrun %lu, phy %lu, fcs %lu, sync %lu, lde %lu,"
	     " sfd-timeout %lu, rejected %lu, unexplained %lu)",
	     what, re->total,
	     re->overrun, re->phy, re->fcs, re->sync, re->lde,
	     re->sfd_timeout, re->rejected, re->unexplained);
}


static int
_sink_report(void *ctx, const struct capture_frame *frame, const char *note)
{
    (void)ctx;
    _report_frame(frame, note);
    return 0;
}

static int
_sink_pcapng(void *ctx, const struct capture_frame *frame, const char *note)
{
    const char *path = ctx;
    int         werr = pcapng_write(frame, note);

    if (werr < 0) {
	WARN("failed writing to %s (%s)", path, strerror(-werr));
	return -1;
    }
    return 0;
}

static int
_sink_pcapng_close(void *ctx)
{
    if (pcapng_close() < 0) {
	WARN_ERRNO("failed closing %s", (const char *)ctx);
	return -1;
    }
    return 0;
}

static int
_sink_eth(void *ctx, const struct capture_frame *frame, const char *note)
{
    struct eth_sink *es = ctx;
    uint8_t hdr[WIRE_MAX_SIZE];
    size_t  hdrlen;

    (void)note;

    hdrlen = wire_encode(hdr, sizeof(hdr), frame);
    if (hdrlen == 0) {
	/* Cannot happen: hdr is WIRE_MAX_SIZE, which is the largest
	 * header there is. Reported rather than ignored because the
	 * alternative is sending a frame with no header to a receiver
	 * that is expecting one. */
	WARN("internal error: the wire header did not fit");
	return -1;
    }

    int serr = eth_send(es->dst, hdr, hdrlen, frame->data, frame->length);
    if ((serr == -ENOBUFS) || (serr == -EAGAIN) || (serr == -EINTR)) {
	/* A full queue or an interrupted call passes; the sink stays
	 * open and the frame is only counted as dropped. */
	if (!es->warned) {
	    es->warned = true;
	    WARN("ethernet link busy (%s): dropping frames (counted)",
		 strerror(-serr));
	}
	return FORWARD_SINK_DROPPED;
    }
    if (serr < 0) {
	WARN("failed sending ethernet frame (%s)", strerror(-serr));
	return -1;
    }
    return 0;
}

static void
_sinks_init(void)
{
    struct eth_sink *es = &eth_ctx;

    nsinks = 0;

    if (config.verbose)
	sinks[nsinks++] = (struct forward_sink){
	    .name = "verbose", .output = false,
	    .ctx = NULL, .write = _sink_report, .close = NULL };

    if (config.pcapng != NULL)
	sinks[nsinks++] = (struct forward_sink){
	    .name = "pcapng", .output = true,
	    .ctx = config.pcapng, .write = _sink_pcapng,
	    .close = _sink_pcapng_close };

    if (config.dst_valid) {
	es->dst = config.dst_addr;
	sinks[nsinks++] = (struct forward_sink){
	    .name = "ethernet", .output = true,
	    .ctx = es, .write = _sink_eth, .close = NULL };
    }
}


/* The forwarding thread: forward.c's loop, at normal priority.
 *
 * It inherits SCHED_FIFO from the process bitters_reduced_latency() made
 * real-time, and drops it first thing: the dissectors, write(2) and
 * sendmsg(2) it runs are exactly the work that must not compete with the
 * reader for the CPU. Failing to drop it is reported and survived, since
 * the run still works, only with the forwarder at the reader's priority.
 * It never calls into the driver or bitters.
 */
static void *
_forwarder(void *arg)
{
    struct forwarder  *fw = arg;
    struct sched_param sp = { .sched_priority = 0 };

    int err = pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    if (err != 0)
	WARN("forwarder: unable to leave real-time scheduling (%s)",
	     strerror(err));

    if (forward_run(&fw->opts, sinks, nsinks, fw->count,
		    &stop_requested, &abandon_requested) ==
	FORWARD_END_NO_OUTPUT)
	WARN("every output has failed: ending the run");

    atomic_store(&forwarder_done, true);
    return NULL;
}


/* How often the main thread looks at the forwarder's done flag and the
 * abandon flag while the forwarder drains: the delay a finished drain or
 * a second signal can cost. */
#define FORWARDER_WAIT_NS	50000000L

/* How long the logger is given to write what it holds: on a run that
 * ended, and on an abandoned one, whose point is to end now. */
#define LOG_STOP_MS		5000
#define LOG_ABANDON_MS		1000

/* The end of a run whose drain was given up. The forwarder may be
 * blocked inside a write to a reader that stopped reading, holding the
 * stdio lock of its output, so nothing here joins it, takes a sink's
 * lock or closes anything: the account comes from the one snapshot the
 * ring publishes (the forwarder's last counts included), and the process
 * ends with _exit(), which flushes no stdio stream. The account goes
 * through the logger like every other line, and the logger is given
 * LOG_ABANDON_MS to write it: a stderr that is itself stalled loses the
 * account rather than holding the exit. A pcapng file may end in a cut
 * block.
 *
 * What was left is what the chip delivered, neither taken by the
 * consumer nor lost to an overrun: captured and captured_bad, less
 * consumed and overrun. That is at most the ring's depth, since the
 * producer books an overrun as it writes over a frame.
 *
 * The status is the one a finished run gives: EXIT_ERROR when the
 * reader's loop had failed (@p run_failed, said as DIE would) or an
 * output had failed by the forwarder's last publish.
 */
_Noreturn static void
_abandon(bool run_failed)
{
    _report_stats("total");

    const struct capture_stats cs = capture_stats();
    const uint64_t             in = cs.captured + cs.captured_bad;
    const uint64_t             gone = cs.consumed + cs.overrun;

    WARN("abandoned: %" PRIu64 " frame(s) left in the ring",
	 (in > gone) ? in - gone : UINT64_C(0));

    bool failed = run_failed;
    for (size_t i = 0; i < nsinks; i++) {
	if (sinks[i].output && cs.fwd.sink[i].failed)
	    failed = true;
    }

    if (run_failed)
	WARN("failed to run");

    (void)log_stop(LOG_ABANDON_MS);	/* _exit() whatever it returns */
    _exit(failed ? EXIT_ERROR : EXIT_OK);
}


/* The reader: the main thread, at the real-time priority, runs the chip.
 *
 * Each wake-up drains the chip's events, whose rx_ok callback puts frames
 * in the ring, and does nothing else that could take long: the frames
 * leave the program on the forwarding thread. It ends when the stop flag
 * is set, by a signal or by the forwarder, at the next wake-up, which
 * POLL_TIMEOUT_MS bounds.
 */
int loop(void) {
    struct pollfd pollfd[1];
    uwb_fill_pollfd(&pollfd[0]);

    /* Armed once, here, and not again per iteration. Under double
     * buffering the driver re-enables the receiver itself in the
     * good-frame path, and with rx_keep_on it re-enables it after an
     * error too (uwb_dw1000.c), so there is nothing left for this loop
     * to arm. An
     * unconditional re-arm around the wait would turn the receiver off
     * for exactly the window a frame arrives in.
     */
    uwb_rx_start();

    uint64_t      reported_lost_ring = 0;
    uint64_t      reported_lost_chip = 0;
    time_t        next_loss_warning  = 0;
    struct timespec next_stats;

    clock_gettime(CLOCK_MONOTONIC, &next_stats);
    next_stats.tv_sec += config.stats;

    while (!atomic_load(&stop_requested)) {
	int n = poll(pollfd, __arraycount(pollfd), POLL_TIMEOUT_MS);
	if (n < 0) {
	    if (errno == EINTR)
		continue;		/* a signal; stop_requested says */
	    WARN_ERRNO("poll failed");
	    return -1;
	}

	/* On a timeout too, not only on an edge. See drain.h. */
	drain_events((n > 0) && pollfd[0].revents);

	/* The read-out met a state the driver's contract rules out, and
	 * has logged which: the run ends through the failure path. */
	if (capture_failed())
	    return -1;

	/* Frames lost, reported when a count moves rather than per frame,
	 * so a burst of losses does not itself cost time in this loop.
	 * Two counts, because they mean different things: the ring
	 * overran because forwarding fell behind the radio, the chip
	 * overran because the read-out fell behind it. Both come from one
	 * snapshot of the ring's counters, taken under its lock.
	 */
	struct capture_stats cs = capture_stats();

	/* At most one line a second for each loss, carrying every frame
	 * lost since the last one: losses are booked frame by frame as
	 * they happen, and a stalled output loses the radio's whole rate,
	 * which one line per wake-up would turn into a flood on stderr.
	 * The total account counts whatever the last second left. */
	struct timespec mono;
	clock_gettime(CLOCK_MONOTONIC, &mono);
	if ((mono.tv_sec >= next_loss_warning) &&
	    ((cs.overrun != reported_lost_ring) ||
	     (cs.lost_chip != reported_lost_chip))) {
	    next_loss_warning = mono.tv_sec + 1;

	    if (cs.overrun != reported_lost_ring) {
		WARN("lost %" PRIu64 " frame(s): forwarding fell behind the radio",
		     cs.overrun - reported_lost_ring);
		reported_lost_ring = cs.overrun;
	    }
	    if (cs.lost_chip != reported_lost_chip) {
		WARN("lost %" PRIu64 " frame(s): the chip overran (both buffers held)",
		     cs.lost_chip - reported_lost_chip);
		reported_lost_chip = cs.lost_chip;
	    }
	}

	if (config.stats > 0) {
	    struct timespec now;
	    clock_gettime(CLOCK_MONOTONIC, &now);
	    if ((now.tv_sec > next_stats.tv_sec) ||
		((now.tv_sec == next_stats.tv_sec) &&
		 (now.tv_nsec >= next_stats.tv_nsec))) {
		_report_stats("stats");
		next_stats = now;
		next_stats.tv_sec += config.stats;
	    }
	}
    }

    return 0;
}


int main(int argc, const char* argv[]) {
    uint8_t hwaddr[ETH_HWADDR_SIZE];

    /* Parse command line
     */
    if (cmdline_parse(&config, argc, argv) < 0) {
	DIE("Failed to parse command line");
    }

    /* Initialize bitters library
     */
    if (bitters_init() < 0) {
	DIE_ERRNO("bitters library initialisation failed");
    }

    /* Try to tune program for reduced latency
     */
    if (bitters_reduced_latency() < 0) {
	WARN_ERRNO("unable to tune program for reduced latency");
    }

    /* Dissectors, before anything touches the chip.
     *
     * Early for three reasons. --list-dissectors can then print and exit
     * without a radio. A dlopen() here is after bitters_reduced_latency()
     * (so mlockall(MCL_FUTURE) covers the new mappings) and well before
     * the receiver is armed, so no file is opened and nothing is mapped
     * on a SCHED_FIFO thread while frames are arriving. And a bad
     * --dissector is reported before a capture has been started and
     * abandoned.
     */
    if (!config.no_dissect) {
#ifdef SNIFFER_DISSECT_INIT
	SNIFFER_DISSECT_INIT();
#endif
	for (int i = 0; i < config.dissectors; i++) {
	    int rc = dissect_load(config.dissector[i]);
	    if (rc == -E2BIG)
		DIE("dissector %s: arguments are longer than the %u bytes"
		    " allowed", config.dissector[i], DISSECT_ARGS_MAX);
	    if (rc < 0) {
		DIE("failed to load dissector: %s", config.dissector[i]);
	    }
	}
    }

    /* The filter's dissector, named by the operator. After loading, so a
     * loaded dissector can be named, and before the listing, so that it
     * can say which one is selected. With --no-dissect nothing is
     * registered and every name is unknown. */
    if (config.dissect_filter != NULL) {
	switch (dissect_filter_select(config.dissect_filter)) {
	case 0:
	    break;
	case -ENOTSUP:
	    DIE("'%s' has no accept() and cannot filter", config.dissect_filter);
	default:
	    DIE("no dissector named '%s' (see --list-dissectors)",
		config.dissect_filter);
	}
	for (unsigned i = 0; dissect_info(i, &filter_info); i++) {
	    if (filter_info.filter) {
		filter_set = true;
		break;
	    }
	}
    }

    if (config.list_dissectors) {
	struct dissect_info di;

	if (dissect_count() == 0) {
	    INFO("no dissectors");
	}
	for (unsigned i = 0; dissect_info(i, &di); i++) {
	    char marks[96] = "";

	    if (di.filter)
		snprintf(marks, sizeof(marks), "  filter");
	    else if (di.shadowed_by != NULL)
		snprintf(marks, sizeof(marks), "  shadowed by %s",
			 di.shadowed_by);
	    INFO("%-24s %-10s %-11s %s%s%s%s", di.name, di.version,
		 di.loaded ? "loaded" : "compiled-in",
		 di.accept ? "accept" : "",
		 (di.accept && di.describe) ? "," : "",
		 di.describe ? "describe" : "", marks);
	}
	return EXIT_OK;
    }

    if (filter_set) {
	INFO("only the frames the %s dissector '%s' accepts are forwarded",
	     filter_info.loaded ? "loaded" : "compiled-in", filter_info.name);
    }

    /* The radio, before anything is brought up. Each field was checked,
     * with its message, in cmdline_parse(); this is the pass that writes
     * the encoded values. The combination is the driver's to judge, by
     * the check dw1000_configure() itself makes, asked here rather than
     * there so that a refused radio stops the program before the chip
     * (or the network) is touched. The probe asks the same question the
     * same way (probe/src/radio.c) and says the same thing.
     */
    dw1000_validate_channel(config.channel,  &dw1000_radio.channel,  NULL);
    dw1000_validate_bitrate(config.bitrate,  &dw1000_radio.bitrate,  NULL);
    dw1000_validate_prf    (config.prf,      &dw1000_radio.prf,      NULL);
    dw1000_validate_pcode  (config.tx_pcode, &dw1000_radio.tx_pcode, NULL);
    dw1000_validate_pcode  (config.rx_pcode, &dw1000_radio.rx_pcode, NULL);
    dw1000_validate_plen   (config.tx_plen,  &dw1000_radio.tx_plen,  NULL);
    dw1000_validate_pac    (config.rx_pac,   &dw1000_radio.rx_pac,   NULL);
#if DW1000_WITH_PROPRIETARY_SFD
    dw1000_radio.proprietary.sfd = config.sfd_decawave ? 1 : 0;
#endif
    if (!dw1000_radio_is_valid(&dw1000_radio)) {
	DIE("the driver refuses this combination: a preamble code must suit"
	    " the PRF (1..8 at 16 MHz, 9..24 at 64 MHz, UM 10.5), and the"
	    " preamble length the bit rate (64 at 6.8M, 128 to 1024 at 850k"
	    " and 6.8M, above 1024 at 110k, UM table 32)");
    }

    /* Initialize network interface
     *
     * Only when there is somewhere to forward to. With -w and no
     * destination address the capture goes to the pcapng file and the
     * program opens no socket at all, which is what makes
     * `uwb-sniffer -w - | wireshark -k -i -` a one-host affair.
     */
    if (config.dst_valid) {
	/* The default interface is looked up only here, once a
	 * destination wants one and no -i named it (an -i leaves ifname
	 * pointing at its own copy): looked up any earlier, a host with no
	 * wired interface up could not even run -w -, -V or --help.
	 */
	if ((config.ifname == config.ifname_default) &&
	    (eth_get_first_interface(config.ifname_default) < 0)) {
	    DIE("No valid ethernet interface available");
	}
	if (eth_init(config.ifname, config.proto, hwaddr) < 0) {
	    DIE_ERRNO("failed to initialize ethernet interface");
	}
    }

    /* Initialize UWB
     */
    /* Device ticks, one way, as the chip holds them and as the probe
     * takes them. -1, the default, leaves the driver's own (uwb_dw1000.c)
     * alone. */
    uwb_config.antenna.tx_delay = (int32_t)config.tx_antd;
    uwb_config.antenna.rx_delay = (int32_t)config.rx_antd;

    uwb_config.dblbuff = config.no_dblbuff ? false : true;

    if (uwb_init(&uwb_config) < 0) {
	DIE("failed to initialise dw1000 driver");
    }

    /* Point the ring at the chip before the receiver is armed.
     *
     * The metadata read-out is part of this choice rather than a runtime
     * test per frame: with --no-metadata the ops carry no read_meta and
     * the callback never looks at RX_TIME, RX_FQUAL or the clock
     * tracking. That is about ten register reads a frame bought back
     * (one for the RMARKER, five behind the power estimate, two for the
     * clock tracking and two for the quality figures), for a capture
     * that then cannot say when anything arrived or how strongly.
     */
    int cerr = capture_init(uwb_capture_ops(config.no_metadata ? false
								: true));
    if (cerr < 0) {
	DIE("failed to create the frame ring's lock (%s)", strerror(-cerr));
    }

    if (uwb_config_dw1000_radio(&dw1000_radio) < 0) {
	DIE("selected UWB configuration is invalid");
    }

    /* Frame filtering off, said out loud.
     *
     * It was off before only because that is how the chip comes up after
     * a hard reset, and it is the one setting that, if it were ever on,
     * would make this program silently deaf to every frame not addressed
     * to it: a sniffer reporting nothing and no error, which is the worst
     * failure a capture tool has. Written after dw1000_configure(), which
     * writes SYS_CFG itself.
     *
     * There is deliberately no switch for the other way round. Hardware
     * filtering matches against the PAN id and the addresses in
     * PANADR/EUI (UM §5.2.1), and this program never writes them, so
     * turning it on would reject everything: a flag whose only effect is
     * to make the sniffer deaf is not an option worth offering.
     */
    uwb_rx_set_frame_filtering(0);

    /* Open the capture file before the receiver is armed, so that a path
     * that cannot be written is found out now rather than after the
     * first frame has been captured and dropped.
     */
    if (config.pcapng != NULL) {
	if (pcapng_open(config.pcapng,
			(uint32_t)DW1000_FRAME_MAXSIZE) < 0) {
	    DIE_ERRNO("failed to open %s for writing", config.pcapng);
	}
    }

    /* Last, after the radio is configured and the capture file is open,
     * so that a plugin's open() runs with everything else already in
     * place and is the only thing left that can refuse.
     */
    if (dissect_open_all() < 0) {
	DIE("a dissector refused to open");
    }

    _sinks_init();

    /* Stop on a signal rather than dying on one, so that the reception
     * account survives the Ctrl-C every run ends with. Deliberately
     * without SA_RESTART: poll(2) returning EINTR is how the loop gets
     * to look at the flag promptly.
     */
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = _on_signal;
    sigaction(SIGINT,  &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    /* A reader that went away (`-w - | wireshark`, then wireshark
     * closed) must surface as EPIPE from write(2), which the pcapng sink
     * reports and the run survives, not kill the process before the
     * account is printed. */
    struct sigaction ign;
    memset(&ign, 0, sizeof(ign));
    ign.sa_handler = SIG_IGN;
    sigaction(SIGPIPE, &ign, NULL);

    /*
     */
    if (config.dst_valid) {
	INFO("To capture packets on the remote side you can use:");
	INFO("# tcpdump ether proto 0x%04x"
	     " and ether src %02x:%02x:%02x:%02x:%02x:%02x",
	     config.proto,
	     hwaddr[0], hwaddr[1], hwaddr[2], hwaddr[3], hwaddr[4], hwaddr[5]);
    }

    /* The forwarding thread, created with SIGINT and SIGTERM blocked so
     * that it inherits a mask without them: a signal is then delivered
     * to the reader, whose poll(2) returning EINTR is how it notices.
     * SIGPIPE, ignored above, stays ignored in both threads, since a
     * disposition is the process's.
     */
    fwd.opts = (struct forward_opts){
	.filter    = (config.dissect_filter != NULL),
	.want_line = config.verbose || (config.pcapng != NULL),
    };
    fwd.count = (config.count > 0) ? (unsigned long)config.count : 0;

    sigset_t stop_signals, prev_mask;
    sigemptyset(&stop_signals);
    sigaddset(&stop_signals, SIGINT);
    sigaddset(&stop_signals, SIGTERM);

    int terr = pthread_sigmask(SIG_BLOCK, &stop_signals, &prev_mask);
    if (terr != 0) {
	DIE("failed to block signals for the forwarder (%s)",
	    strerror(terr));
    }

    /* The logger first, under the same mask: from here every INFO and
     * WARN is queued for it, and neither thread below waits on stderr. */
    terr = -log_start();
    if (terr != 0) {
	DIE("failed to start the logging thread (%s)", strerror(terr));
    }

    pthread_t forwarder;
    terr = pthread_create(&forwarder, NULL, _forwarder, &fwd);
    if (terr != 0) {
	DIE("failed to start the forwarding thread (%s)", strerror(terr));
    }

    terr = pthread_sigmask(SIG_SETMASK, &prev_mask, NULL);
    if (terr != 0) {
	DIE("failed to unblock signals for the reader (%s)",
	    strerror(terr));
    }

    /* This thread becomes the reader. Whichever way its loop ends, the
     * forwarder is told nothing more is coming, empties the ring (or has
     * already returned, when it ended the run itself), and is joined
     * before the total, so the total carries its last publish and
     * forward_close() below runs with no other thread in the sinks.
     */
    int rc = loop();

    capture_finish();

    /* Wait for the forwarder to finish the drain, or for the second
     * signal, whichever comes first. A signal landing here interrupts
     * the sleep, which is fine: both flags are looked at again. */
    while (!atomic_load(&forwarder_done) &&
	   !atomic_load(&abandon_requested)) {
	const struct timespec nap = { .tv_sec = 0,
				      .tv_nsec = FORWARDER_WAIT_NS };
	nanosleep(&nap, NULL);
    }

    if (!atomic_load(&forwarder_done))
	_abandon(rc < 0);		/* does not return */

    terr = pthread_join(forwarder, NULL);
    if (terr != 0) {
	DIE("failed to join the forwarding thread (%s)", strerror(terr));
    }

    /* What the run saw. On stderr, so that `-w -` piping pcapng into
     * wireshark is unaffected by it.
     */
    _report_stats("total");

    bool failed = (forward_close(sinks, nsinks) < 0);

    for (size_t i = 0; i < nsinks; i++) {
	if (sinks[i].failed)
	    failed = true;
    }

    dissect_close_all();

    /* Every thread but the logger has ended: what it holds is written
     * before the exit, unless stderr stays stalled for LOG_STOP_MS. */
    (void)log_stop(LOG_STOP_MS);

    if (rc < 0)
	DIE("failed to run");

    return failed ? EXIT_ERROR : EXIT_OK;
}




/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
