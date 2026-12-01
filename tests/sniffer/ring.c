/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The frame ring (sniffer/app/unix/capture.c) across two threads, the way
 * the sniffer runs it: a producer thread calling capture_put() with a fake
 * chip, as the reader does from rx_ok, and a consumer calling
 * capture_wait() and capture_get(), as the forwarder does. Written against
 * what capture.h says, not against its body, and meant to be run under
 * ThreadSanitizer as well as without it: the read-out happens outside the
 * ring's lock, and a slot the consumer could be copying while the producer
 * fills it is exactly the race TSan reports.
 *
 * Covers:
 *  - a consumer slower than the ring's depth: the ring overruns (overrun
 *    > 0) and the producer is never held back (every put completes);
 *    every frame got is whole, its payload carrying its own seq; seqs
 *    strictly increase; each frame's lost_ring steps by exactly the gap
 *    in seq before it; the last frame put is the last got; high_water
 *    reaches the depth and no further; consumed + overrun == captured;
 *  - a consumer that keeps up (the producer never more than half the
 *    ring ahead of it) loses nothing: every seq in order, lost_ring 0
 *    throughout, overrun 0;
 *  - both sides flat out, so copies land inside read-outs: no torn
 *    frame, and the same accounting;
 *  - throughout, the consumer publishes its count with
 *    capture_forwarded() after every frame while the producer takes
 *    capture_stats() snapshots, as the forwarder and the reader's
 *    --stats do: the count never goes back, and ends at what was got.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-sniffer.sh.
 */

#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "capture.h"

#include "../common/check.h"


/*----------------------------------------------------------------------*/
/* The fake chip							*/
/*----------------------------------------------------------------------*/

#define FRAME_LEN	64u

/* Frames read so far, touched by the producer thread only: capture_put()
 * calls read_frame_data() exactly once per frame, so this is the seq of
 * the frame being read. */
static uint32_t chip_seq;

/* Byte i of frame seq s: the seq itself in the first four bytes, then a
 * pattern keyed to both, so a frame torn between two writes fails. */
static uint8_t
_byte(uint32_t s, size_t i)
{
    if (i < 4)
	return (uint8_t)(s >> (8 * i));
    return (uint8_t)((s * 7u + (uint32_t)i) & 0xffu);
}

/* A byte at a time, on purpose: the read-out takes time, which is the
 * window in which a consumer copying the same slot would be caught. */
static void
_read_frame_data(uint8_t *data, size_t length, size_t offset)
{
    (void)offset;
    for (size_t i = 0; i < length; i++)
	data[i] = _byte(chip_seq, i);
    chip_seq++;
}

static const struct capture_ops ops = {
    .read_frame_data = _read_frame_data,
    .read_meta       = NULL,
};

static void
_sleep_us(long us)
{
    struct timespec ts = {
	.tv_sec  = us / 1000000,
	.tv_nsec = (us % 1000000) * 1000,
    };

    while (nanosleep(&ts, &ts) != 0 && errno == EINTR)
	;
}


/*----------------------------------------------------------------------*/
/* The two threads							*/
/*----------------------------------------------------------------------*/

struct producer {
    unsigned frames;
    long     gap_us;	/* between two puts */
    unsigned put;	/* puts completed   */
    unsigned ahead;	/* if not 0, never more than this many
			   frames ahead of the consumer's count */
    bool     went_back;	/* a snapshot's delivered count decreased */
};

static void *
_producer(void *arg)
{
    struct producer *p = arg;

    uint64_t      seen = 0;

    for (unsigned i = 0; i < p->frames; i++) {
	/* A consumer that keeps up, made so by construction rather than
	 * by hoping the scheduler runs it in time on a loaded host. */
	while ((p->ahead > 0) &&
	       (i - capture_stats().fwd.delivered >= p->ahead))
	    _sleep_us(100);

	capture_put(FRAME_LEN, false);
	p->put++;

	/* The reader's --stats snapshot, taken while the consumer
	 * publishes: the publish is under the same lock, so the count
	 * only moves forward. */
	struct capture_stats st = capture_stats();
	if (st.fwd.delivered < seen)
	    p->went_back = true;
	seen = st.fwd.delivered;

	if (p->gap_us > 0)
	    _sleep_us(p->gap_us);
    }
    capture_finish();
    return NULL;
}

struct consumed {
    unsigned      got;
    uint32_t      last_seq;
    uint64_t      last_lost;
};

/* Takes frames until the producer has finished and the ring is empty,
 * sleeping @p gap_us after each, and checks each as it comes. */
static const char *
_consume(long gap_us, struct consumed *c)
{
    struct capture_frame f;
    bool   first = true;

    memset(c, 0, sizeof(*c));

    for (;;) {
	int rc = capture_wait(1000);
	if (rc == -ESHUTDOWN)
	    return NULL;
	if (rc == -ETIMEDOUT)
	    continue;
	if (rc != 0) {
	    return REASON("capture_wait() = %d", rc);
	}

	while (capture_get(&f)) {
	    if (f.length != FRAME_LEN) {
		return REASON("seq %u: length %zu, want %u",
			 f.seq, f.length, FRAME_LEN);
	    }
	    for (size_t i = 0; i < f.length; i++) {
		if (f.data[i] != _byte(f.seq, i)) {
		    return REASON("seq %u: byte %zu is %u, want %u (torn frame)",
			     f.seq, i, f.data[i], _byte(f.seq, i));
		}
	    }

	    uint32_t      prev_seq  = first ? UINT32_MAX : c->last_seq;
	    uint64_t      prev_lost = first ? 0 : c->last_lost;
	    uint32_t      gap       = f.seq - prev_seq - 1u;

	    if (!first && (f.seq <= c->last_seq)) {
		return REASON("seq %u after seq %u",
			 f.seq, c->last_seq);
	    }
	    if (f.lost_ring - prev_lost != gap) {
		return REASON("seq %u: lost_ring stepped by %" PRIu64 ", the gap is %u",
			 f.seq, f.lost_ring - prev_lost, gap);
	    }

	    first        = false;
	    c->got++;

	    /* As forward_run() does after each frame. */
	    struct capture_forwarded fw = { .delivered = c->got };
	    capture_forwarded(&fw);

	    c->last_seq  = f.seq;
	    c->last_lost = f.lost_ring;

	    if (gap_us > 0)
		_sleep_us(gap_us);
	}
    }
}

/* Runs one producer against this thread as the consumer. */
static const char *
_run(struct producer *p, long consumer_gap_us, struct consumed *c)
{
    pthread_t   t;
    int         err;

    chip_seq = 0;
    if ((err = capture_init(&ops)) != 0) {
	return REASON("capture_init() = %d", err);
    }
    if ((err = pthread_create(&t, NULL, _producer, p)) != 0) {
	return REASON("pthread_create: %s", strerror(err));
    }

    const char *res = _consume(consumer_gap_us, c);

    if ((err = pthread_join(t, NULL)) != 0) {
	return REASON("pthread_join: %s", strerror(err));
    }
    return res;
}


/*----------------------------------------------------------------------*/
/* Cases								*/
/*----------------------------------------------------------------------*/

static const char *
slow_consumer(void)
{
    struct producer p = { .frames = 200, .gap_us = 20 };
    struct consumed c;
    const char     *why;

    /* 2 ms a frame against 20 us: the consumer falls behind by far
     * more than the ring holds. */
    if ((why = _run(&p, 2000, &c)) != NULL)
	return why;

    struct capture_stats st = capture_stats();

    if (p.put != p.frames)
	return REASON("producer put %u of %u", p.put, p.frames);
    if (p.went_back)
	return "the published delivered count went backwards";
    if (st.fwd.delivered != c.got)
	return REASON("published delivered %" PRIu64 ", got %u",
		      st.fwd.delivered, c.got);
    if (st.overrun == 0)
	return "a slow consumer saw no overrun";
    if (st.captured != p.frames)
	return REASON("captured %" PRIu64 ", want %u", st.captured, p.frames);
    if (st.consumed + st.overrun != st.captured)
	return REASON("consumed(%" PRIu64 ") + overrun(%" PRIu64 ") != captured(%" PRIu64 ")",
		      st.consumed, st.overrun, st.captured);
    if (c.got != st.consumed)
	return REASON("got %u, consumed says %" PRIu64, c.got, st.consumed);
    if (c.last_seq != p.frames - 1)
	return REASON("last seq got %u, want %u", c.last_seq, p.frames - 1);
    if (c.last_lost != st.overrun)
	return REASON("last lost_ring %" PRIu64 ", overrun %" PRIu64,
		      c.last_lost, st.overrun);
    if (st.high_water != CAPTURE_RING_DEPTH)
	return REASON("high_water %" PRIu64 ", want %u",
		      st.high_water, CAPTURE_RING_DEPTH);
    return NULL;
}

static const char *
fast_consumer(void)
{
    struct producer p = {
	.frames = 100, .gap_us = 200, .ahead = CAPTURE_RING_DEPTH / 2,
    };
    struct consumed c;
    const char     *why;

    /* The producer never gets more than half the ring ahead of what the
     * consumer has published, so a ring that loses a frame here loses
     * it to its own accounting, not to the scheduler. */
    if ((why = _run(&p, 0, &c)) != NULL)
	return why;

    struct capture_stats st = capture_stats();

    if (st.overrun != 0)
	return REASON("a fast consumer lost %" PRIu64, st.overrun);
    if (c.got != p.frames)
	return REASON("got %u of %u", c.got, p.frames);
    if (c.last_lost != 0)
	return REASON("lost_ring %" PRIu64 " on the last frame", c.last_lost);
    return NULL;
}

static const char *
contended(void)
{
    struct producer p = { .frames = 20000, .gap_us = 0 };
    struct consumed c;
    const char     *why;

    /* Both sides flat out, so the consumer's copies keep landing while
     * the producer is inside a read-out: the case that catches a slot
     * being copied while it is written, as a torn frame here or as a
     * race under ThreadSanitizer. Whether it overruns is up to the
     * scheduler, so only the accounting is checked. */
    if ((why = _run(&p, 0, &c)) != NULL)
	return why;

    struct capture_stats st = capture_stats();

    if (st.consumed + st.overrun != st.captured)
	return REASON("consumed(%" PRIu64 ") + overrun(%" PRIu64 ") != captured(%" PRIu64 ")",
		      st.consumed, st.overrun, st.captured);
    if (c.last_seq != p.frames - 1)
	return REASON("last seq got %u, want %u", c.last_seq, p.frames - 1);
    return NULL;
}


int
main(void)
{
    step("slow consumer: overrun, whole frames, lost_ring = the gap",
	 slow_consumer());
    step("fast consumer: nothing lost", fast_consumer());
    step("both flat out: no torn frame, the account adds up", contended());

    return failures == 0 ? 0 : 1;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
