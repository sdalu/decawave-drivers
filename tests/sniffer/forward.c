/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The sniffer's forwarding policy (sniffer/app/unix/forward.c), against
 * fake sinks that record what they were handed, and the real dissector
 * registry. Written against what forward.h says, not against its body.
 *
 * Covers:
 *  - with no dissector registered every sink is called, in array order,
 *    with no line, and the frame counts as delivered, even with the filter
 *    on;
 *  - a frame the filter refuses reaches no sink and is filtered, and
 *    the same frame goes through when the filter is off;
 *  - a dissector's line reaches every sink when a line is wanted, and
 *    not at all when none is (describe() is then not even called);
 *  - a sink that fails makes the frame not delivered while the sinks
 *    after it are still called; the failed sink is closed once and never
 *    written again, the others go on;
 *  - forward_outputs_open() counts output sinks that have not failed, and
 *    reaches 0 when the only output fails while the -v sink remains;
 *  - a filtered frame is neither delivered nor failed;
 *  - the loss counts reach each sink unchanged;
 *  - forward_close() closes every sink that has a close, returns -1 when
 *    one fails and still closes the rest;
 *  - forward_run(), against a ring filled before it is called: after
 *    capture_finish() it forwards everything left and ends drained, even
 *    with the stop flag already set (a signal), and leaves a clear flag
 *    clear; with the abandon flag set it ends as abandoned before the
 *    first frame and leaves the whole ring; --count ends it at that many delivered frames (frames an output
 *    dropped do not count), sets the flag
 *    and leaves the rest in the ring; with every output failed it ends at
 *    once and sets the flag; and it publishes, before any frame and after
 *    each, the delivered count, each sink's written,
 *    failed and dropped, and the dissectors' stats.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-sniffer.sh.
 */

#include <stdatomic.h>
#include <stdbool.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "forward.h"
#include "dissect.h"

#include "../common/check.h"


/*----------------------------------------------------------------------*/
/* Fixtures								*/
/*----------------------------------------------------------------------*/

#define NSINKS 3

struct rec {
    int           calls;
    int           order;		/* position in the global call order */
    int           result;	/* what write() returns              */
    char          note[64];
    bool          had_note;
    uint64_t ring, chip;
    int           closed;
    int           close_result;
};

/* Sinks 0 and 1 are outputs; sink 2 stands for the -v line. */
static const char *names[NSINKS] = { "a", "b", "v" };

static struct rec recs[NSINKS];
static int        order;	/* calls made so far, all sinks */

static int
_write(void *ctx, const struct capture_frame *f, const char *note)
{
    struct rec *r = ctx;

    r->calls++;
    r->order = ++order;
    r->had_note = (note != NULL);
    snprintf(r->note, sizeof(r->note), "%s", note != NULL ? note : "");
    r->ring = f->lost_ring;
    r->chip = f->lost_chip;
    return r->result;
}

static int
_close(void *ctx)
{
    struct rec *r = ctx;

    r->closed++;
    return r->close_result;
}

static struct forward_sink sinks[NSINKS];

/* The abandon flag forward_run() is given; _reset() clears it. */
static atomic_bool abandon;

static void
_reset(void)
{
    memset(recs, 0, sizeof(recs));
    order = 0;
    atomic_init(&abandon, false);
    for (int i = 0; i < NSINKS; i++) {
	memset(&sinks[i], 0, sizeof(sinks[i]));
	sinks[i].name   = names[i];
	sinks[i].output = (i < 2);
	sinks[i].ctx   = &recs[i];
	sinks[i].write = _write;
	sinks[i].close = _close;
    }
}

static int accept_calls, describe_calls;

/* Accepts a frame whose first byte is 1, claims every frame. */
static bool
_accept(const struct dissect_frame *f)
{
    accept_calls++;
    return (f->length > 0) && (f->data[0] == 1);
}

static size_t
_describe(const struct dissect_frame *f, char *out, size_t outsz)
{
    describe_calls++;
    return (size_t)snprintf(out, outsz, "D len=%zu", f->length);
}

static const struct dissector dis = {
    .abi      = DISSECT_ABI,
    .name     = "fwd-test",
    .version  = "0",
    .accept   = _accept,
    .describe = _describe,
};

static struct capture_frame
_frame(uint8_t first)
{
    struct capture_frame f;

    memset(&f, 0, sizeof(f));
    f.data[0] = first;
    f.length = f.reported = 4;
    return f;
}

static const char *
_all_called(int want)
{
    for (int i = 0; i < NSINKS; i++)
	if (recs[i].calls != want)
	    return REASON("sink %d called %d times, wanted %d",
			  i, recs[i].calls, want);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* Cases								*/
/*----------------------------------------------------------------------*/

static const char *
no_dissectors(void)
{
    struct forward_opts o = { .filter = true, .want_line = true };
    struct capture_frame f = _frame(9);
    const char *why;
    enum forward_result rc;

    _reset();
    rc = forward_frame(&o, sinks, NSINKS, &f);
    if (rc != FORWARD_DELIVERED)
	return REASON("returned %d, wanted delivered", rc);
    if ((why = _all_called(1)) != NULL)
	return why;
    for (int i = 0; i < NSINKS; i++) {
	if (recs[i].had_note)
	    return REASON("sink %d got a line with no dissector", i);
	if (recs[i].order != i + 1)
	    return REASON("sink %d ran at position %d", i, recs[i].order);
    }
    return NULL;
}

static const char *
filter_drops(void)
{
    struct forward_opts o = { .filter = true, .want_line = true };
    struct capture_frame f = _frame(2);
    enum forward_result rc;

    _reset();
    accept_calls = describe_calls = 0;
    rc = forward_frame(&o, sinks, NSINKS, &f);
    if (rc != FORWARD_FILTERED)
	return REASON("returned %d, wanted filtered", rc);
    if (forward_outputs_open(sinks, NSINKS) != 2)
	return "a refused frame counted as a failure";
    if (_all_called(0) != NULL)
	return "a sink was called for a refused frame";
    if (accept_calls != 1)
	return REASON("accept() ran %d times", accept_calls);
    if (describe_calls != 0)
	return "describe() ran for a refused frame";
    return NULL;
}

static const char *
filter_off_passes(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(2);
    const char *why;

    _reset();
    accept_calls = describe_calls = 0;
    if (forward_frame(&o, sinks, NSINKS, &f) != FORWARD_DELIVERED)
	return "not delivered with the filter off";
    if ((why = _all_called(1)) != NULL)
	return why;
    if (accept_calls != 0)
	return "accept() ran with the filter off";
    return NULL;
}

static const char *
accepted_frame_passes(void)
{
    struct forward_opts o = { .filter = true, .want_line = false };
    struct capture_frame f = _frame(1);

    _reset();
    if (forward_frame(&o, sinks, NSINKS, &f) != FORWARD_DELIVERED)
	return "an accepted frame is not delivered";
    return _all_called(1);
}

static const char *
line_reaches_sinks(void)
{
    struct forward_opts o = { .filter = false, .want_line = true };
    struct capture_frame f = _frame(1);

    _reset();
    forward_frame(&o, sinks, NSINKS, &f);
    for (int i = 0; i < NSINKS; i++) {
	if (!recs[i].had_note)
	    return REASON("sink %d got no line", i);
	if (strcmp(recs[i].note, "D len=4") != 0)
	    return REASON("sink %d got \"%s\"", i, recs[i].note);
    }
    return NULL;
}

static const char *
no_line_unless_wanted(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);

    _reset();
    describe_calls = 0;
    forward_frame(&o, sinks, NSINKS, &f);
    if (describe_calls != 0)
	return "describe() ran though no line was wanted";
    for (int i = 0; i < NSINKS; i++)
	if (recs[i].had_note)
	    return REASON("sink %d got a line nobody asked for", i);
    return NULL;
}

static const char *
failing_sink(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);
    enum forward_result rc;

    _reset();
    recs[0].result = -5;
    rc = forward_frame(&o, sinks, NSINKS, &f);
    if (rc != FORWARD_NOT_DELIVERED)
	return REASON("returned %d, wanted not delivered", rc);
    if (!sinks[0].failed || sinks[1].failed)
	return "the wrong sinks are marked failed";
    return _all_called(1);
}

/* A sink failing on frame 2 of 4: closed once, not written for frames 3
 * and 4, while the others are. */
static const char *
fail_midway(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);
    static const enum forward_result want[4] = {
	FORWARD_DELIVERED, FORWARD_NOT_DELIVERED,
	FORWARD_DELIVERED, FORWARD_DELIVERED };

    _reset();
    for (int n = 0; n < 4; n++) {
	enum forward_result rc;

	recs[0].result = (n == 1) ? -5 : 0;
	rc = forward_frame(&o, sinks, NSINKS, &f);
	if (rc != want[n])
	    return REASON("frame %d: returned %d, wanted %d", n + 1, rc,
			  want[n]);
    }
    if (recs[0].calls != 2)
	return REASON("the failed sink was called %d times, wanted 2",
		      recs[0].calls);
    if (recs[0].closed != 1)
	return REASON("the failed sink was closed %d times", recs[0].closed);
    if ((recs[1].calls != 4) || (recs[2].calls != 4))
	return "a healthy sink missed a frame";
    if (sinks[0].written != 1)
	return REASON("written counts %" PRIu64 ", wanted 1", sinks[0].written);
    if (sinks[1].written != 4)
	return "a healthy sink's written count is wrong";
    if (forward_close(sinks, NSINKS) != 0)
	return "close reported a failure";
    if (recs[0].closed != 1)
	return "forward_close() closed a failed sink again";
    if ((recs[1].closed != 1) || (recs[2].closed != 1))
	return "forward_close() skipped an open sink";
    return NULL;
}

static const char *
outputs_open(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);

    _reset();
    if (forward_outputs_open(sinks, NSINKS) != 2)
	return "two outputs are not counted as two";
    recs[0].result = -5;
    forward_frame(&o, sinks, NSINKS, &f);
    if (forward_outputs_open(sinks, NSINKS) != 1)
	return "one failed output is not counted out";
    recs[1].result = -5;
    forward_frame(&o, sinks, NSINKS, &f);
    if (forward_outputs_open(sinks, NSINKS) != 0)
	return "the -v sink kept the outputs count above 0";
    if (sinks[2].failed)
	return "the -v sink failed";
    return NULL;
}

static const char *
close_failure_reported(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);

    _reset();
    recs[0].result = -5;
    recs[0].close_result = -1;
    forward_frame(&o, sinks, NSINKS, &f);
    if (forward_close(sinks, NSINKS) != -1)
	return "a close failure made when the sink failed is lost";
    return NULL;
}

static const char *
loss_counts(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);

    _reset();
    f.lost_chip = 11;
    f.lost_ring = 7;
    forward_frame(&o, sinks, NSINKS, &f);
    for (int i = 0; i < NSINKS; i++)
	if ((recs[i].ring != 7) || (recs[i].chip != 11))
	    return REASON("sink %d got ring %" PRIu64 " chip %" PRIu64,
			  i, recs[i].ring, recs[i].chip);
    return NULL;
}

static const char *
close_all(void)
{
    int rc;

    _reset();
    sinks[2].close = NULL;
    recs[0].close_result = -1;
    rc = forward_close(sinks, NSINKS);
    if (rc != -1)
	return REASON("returned %d with a failing close, wanted -1", rc);
    if ((recs[0].closed != 1) || (recs[1].closed != 1))
	return "a sink was not closed after an earlier one failed";

    _reset();
    rc = forward_close(sinks, NSINKS);
    if (rc != 0)
	return REASON("returned %d, wanted 0", rc);
    if ((recs[0].closed != 1) || (recs[2].closed != 1))
	return "not every sink was closed";
    return NULL;
}


/*----------------------------------------------------------------------*/
/* forward_run(), against a ring filled beforehand			*/
/*----------------------------------------------------------------------*/

/* The fake chip: the frame's first byte 2, which the test dissector
 * refuses, so a filter left on would show as frames not delivered. */
static void
_read_frame_data(uint8_t *data, size_t length, size_t offset)
{
    (void)offset;
    memset(data, 2, length);
}

static const struct capture_ops ops = {
    .read_frame_data = _read_frame_data,
    .read_meta       = NULL,
};

/* n frames put in a fresh ring. */
static const char *
_fill(unsigned n)
{
    if (capture_init(&ops) != 0)
	return "capture_init() failed";
    for (unsigned i = 0; i < n; i++)
	capture_put(8, false);
    return NULL;
}

/* The second signal: the flag is set before the first frame is taken,
 * and the frames, finished ring or not, stay where they are. */
static const char *
run_abandons(void)
{
    struct forward_opts      o = { .filter = false, .want_line = false };
    struct capture_forwarded c;
    struct capture_frame     f;
    atomic_bool              stop;
    const char              *why;
    unsigned                 left = 0;

    _reset();
    if ((why = _fill(5)) != NULL)
	return why;
    atomic_init(&stop, true);
    capture_finish();
    atomic_store(&abandon, true);

    if (forward_run(&o, sinks, NSINKS, 0, &stop, &abandon) !=
	FORWARD_END_ABANDONED)
	return "did not end as abandoned";
    c = capture_stats().fwd;
    if (c.delivered != 0)
	return REASON("delivered %" PRIu64 " after the abandon flag", c.delivered);
    if ((why = _all_called(0)) != NULL)
	return why;
    while (capture_get(&f))
	left++;
    if (left != 5)
	return REASON("%u frames left in the ring, want 5", left);
    return NULL;
}

static const char *
run_drains_on_finish(void)
{
    struct forward_opts      o = { .filter = false, .want_line = false };
    struct capture_forwarded c;
    struct capture_frame     f;
    atomic_bool              stop;
    const char              *why;

    /* A signal sets the flag, then the reader finishes the ring: what
     * is left must still go out, the flag notwithstanding. */
    _reset();
    if ((why = _fill(5)) != NULL)
	return why;
    atomic_init(&stop, true);
    capture_finish();

    if (forward_run(&o, sinks, NSINKS, 0, &stop, &abandon) !=
	FORWARD_END_DRAINED)
	return "did not end as drained after capture_finish()";
    c = capture_stats().fwd;
    if (c.delivered != 5)
	return REASON("delivered %" PRIu64 " of 5", c.delivered);
    if ((why = _all_called(5)) != NULL)
	return why;
    if (capture_get(&f))
	return "the ring was not emptied";
    if (!atomic_load(&stop))
	return "the flag was cleared";

    /* And a drained ending is not one this side caused: the flag it
     * found clear stays clear. */
    _reset();
    if ((why = _fill(2)) != NULL)
	return why;
    atomic_init(&stop, false);
    capture_finish();
    if (forward_run(&o, sinks, NSINKS, 0, &stop, &abandon) !=
	FORWARD_END_DRAINED)
	return "did not end as drained (flag clear)";
    if (atomic_load(&stop))
	return "set the flag on a drained ending";
    return NULL;
}

static const char *
run_honours_count(void)
{
    struct forward_opts      o = { .filter = false, .want_line = false };
    struct capture_forwarded c;
    struct capture_frame     f;
    atomic_bool              stop;
    const char              *why;

    _reset();
    if ((why = _fill(5)) != NULL)
	return why;
    atomic_init(&stop, false);

    if (forward_run(&o, sinks, NSINKS, 3, &stop, &abandon) !=
	FORWARD_END_COUNT)
	return "did not end on the count";
    c = capture_stats().fwd;
    if (c.delivered != 3)
	return REASON("delivered %" PRIu64 ", wanted 3", c.delivered);
    if (!atomic_load(&stop))
	return "the count did not set the stop flag";
    if (!capture_get(&f) || (f.seq != 3))
	return "returned without leaving the rest in the ring";
    return NULL;
}

static const char *
run_dropped_not_counted(void)
{
    struct forward_opts      o = { .filter = false, .want_line = false };
    struct capture_forwarded c;
    atomic_bool              stop;
    const char              *why;

    /* Both outputs drop every frame without failing: nothing is
     * written, so --count 3 over 5 frames is never reached. */
    _reset();
    recs[0].result = FORWARD_SINK_DROPPED;
    recs[1].result = FORWARD_SINK_DROPPED;
    if ((why = _fill(5)) != NULL)
	return why;
    capture_finish();
    atomic_init(&stop, false);

    if (forward_run(&o, sinks, NSINKS, 3, &stop, &abandon) !=
	FORWARD_END_DRAINED)
	return "a run of dropped frames reached the count";
    c = capture_stats().fwd;
    if ((c.delivered != 0) || (c.sink[0].written != 0) ||
	(c.sink[0].dropped != 5) || (c.sink[1].dropped != 5) ||
	c.sink[0].failed)
	return REASON("delivered %" PRIu64 ", sink 0 written %" PRIu64 " dropped %" PRIu64 " failed"
		      " %d; want 0, 0, 5, 0", c.delivered,
		      c.sink[0].written, c.sink[0].dropped, c.sink[0].failed);

    /* One output drops, the other writes: not delivered either. */
    _reset();
    recs[0].result = FORWARD_SINK_DROPPED;
    {
	struct capture_frame f = _frame(9);

	if (forward_frame(&o, sinks, NSINKS, &f) != FORWARD_DROPPED)
	    return "a frame dropped by one output was not FORWARD_DROPPED";
    }
    if ((sinks[0].dropped != 1) || (sinks[0].written != 0) ||
	(sinks[1].written != 1))
	return "per-sink drop and write counts are wrong";
    return NULL;
}

static const char *
run_stops_with_no_output(void)
{
    struct forward_opts      o = { .filter = false, .want_line = false };
    struct capture_forwarded c;
    atomic_bool              stop;
    const char              *why;

    _reset();
    recs[0].result = -1;
    recs[1].result = -1;
    if ((why = _fill(3)) != NULL)
	return why;
    atomic_init(&stop, false);

    if (forward_run(&o, sinks, NSINKS, 0, &stop, &abandon) !=
	FORWARD_END_NO_OUTPUT)
	return "did not end with every output failed";
    c = capture_stats().fwd;
    if (!atomic_load(&stop))
	return "no output left did not set the stop flag";
    if ((c.delivered != 0) || (recs[2].calls != 1))
	return REASON("delivered %" PRIu64 ", -v sink called %d times; wanted 0, 1",
		      c.delivered, recs[2].calls);
    return NULL;
}


/* After the run ends on the count or on no output, the reader may still
 * put frames until it sees the stop flag: they are not ring loss. */
static const char *
_after_stop(unsigned long count, bool fail_outputs, enum forward_end want)
{
    struct forward_opts  o = { .filter = false, .want_line = false };
    struct capture_stats st;
    atomic_bool          stop;
    const char          *why;

    _reset();
    if (fail_outputs) {
	recs[0].result = -1;
	recs[1].result = -1;
    }
    if ((why = _fill(CAPTURE_RING_DEPTH)) != NULL)
	return why;
    atomic_init(&stop, false);

    if (forward_run(&o, sinks, NSINKS, count, &stop, &abandon) != want)
	return "the run did not end as expected";
    capture_put(8, false);
    capture_put(8, false);

    st = capture_stats();
    if (st.overrun != 0)
	return REASON("overrun %" PRIu64 " for frames put after the stop",
		      st.overrun);
    if (st.captured_after_stop != 2)
	return REASON("captured_after_stop %" PRIu64 ", wanted 2",
		      st.captured_after_stop);
    return NULL;
}

static const char *
run_count_then_puts(void)
{
    return _after_stop(1, false, FORWARD_END_COUNT);
}

static const char *
run_no_output_then_puts(void)
{
    return _after_stop(0, true, FORWARD_END_NO_OUTPUT);
}

static const char *
run_publishes(void)
{
    struct forward_opts      o = { .filter = false, .want_line = false };
    struct capture_forwarded c;
    atomic_bool              stop;
    uint64_t                 before_dropped;
    const char              *why;

    /* Nothing forwarded: every sink is still accounted, at zero. */
    _reset();
    if ((why = _fill(0)) != NULL)
	return why;
    atomic_init(&stop, false);
    capture_finish();
    forward_run(&o, sinks, NSINKS, 0, &stop, &abandon);
    c = capture_stats().fwd;
    if (c.nsinks != NSINKS)
	return REASON("published %zu sinks before any frame, want %d",
		      c.nsinks, NSINKS);

    /* Sink 1 fails, sink 0 has let four frames pass: both reach the
     * publish, with the written counts. */
    _reset();
    recs[1].result = -1;
    recs[0].result = FORWARD_SINK_DROPPED;
    if ((why = _fill(4)) != NULL)
	return why;
    capture_finish();
    forward_run(&o, sinks, NSINKS, 0, &stop, &abandon);
    c = capture_stats().fwd;
    if ((c.sink[0].written != 0) || c.sink[0].failed ||
	(c.sink[0].dropped != 4))
	return REASON("sink 0: written %" PRIu64 " failed %d dropped %" PRIu64 ";"
		      " want 0, 0, 4", c.sink[0].written,
		      c.sink[0].failed, c.sink[0].dropped);
    if (!c.sink[1].failed || (c.sink[1].written != 0))
	return "sink 1's failure did not reach the publish";
    /* Frame 1 is not delivered (sink 1 failed on it); the others are
     * dropped by sink 0. */
    if (c.delivered != 0)
	return REASON("delivered %" PRIu64 ", want 0", c.delivered);

    /* The filter on: the test dissector refuses the fake chip's frames,
     * and its own count of them reaches the publish. */
    _reset();
    o.filter = true;
    before_dropped = dissect_stats()->dropped;
    if ((why = _fill(3)) != NULL)
	return why;
    capture_finish();
    forward_run(&o, sinks, NSINKS, 0, &stop, &abandon);
    c = capture_stats().fwd;
    if (c.delivered != 0)
	return REASON("delivered %" PRIu64 " with every frame filtered", c.delivered);
    if (c.dissect.dropped != dissect_stats()->dropped)
	return REASON("dissect dropped %" PRIu64 " published, %" PRIu64 " in dissect.c",
		      c.dissect.dropped, dissect_stats()->dropped);
    if (c.dissect.dropped != before_dropped + 3)
	return REASON("dissect dropped %" PRIu64 ", want %" PRIu64,
		      c.dissect.dropped, before_dropped + 3);
    return NULL;
}


int
main(void)
{
    /* Before any dissector exists. */
    step("no dissectors: every sink is called, in order",
	 no_dissectors());

    if (dissect_register(&dis) < 0) {
	printf("FAIL: the test dissector did not register\n");
	return 1;
    }
    /* What --dissect-filter=fwd-test does in the program; the cases
     * that set opts.filter rely on it. */
    if (dissect_filter_select("fwd-test") != 0) {
	printf("FAIL: the test dissector could not be selected\n");
	return 1;
    }

    step("the filter drops a frame: no sink, filtered", filter_drops());
    step("filter off: the same frame goes through", filter_off_passes());
    step("filter on, frame accepted: delivered", accepted_frame_passes());
    step("a dissector line reaches every sink", line_reaches_sinks());
    step("no line is made when none is wanted", no_line_unless_wanted());
    step("a failing sink: not delivered, the others still called",
	 failing_sink());
    step("a sink failing on frame 2 of 4 is closed once, not written again",
	 fail_midway());
    step("output sinks open reaches 0 beside a -v sink", outputs_open());
    step("a close failure at failure time reaches forward_close()",
	 close_failure_reported());
    step("the loss counts reach each sink", loss_counts());
    step("forward_close() closes all, reports a failure", close_all());
    step("run: a finished ring is drained, a set flag notwithstanding",
	 run_drains_on_finish());
    step("run: the abandon flag leaves the ring as it is",
	 run_abandons());
    step("run: --count ends the run and sets the flag",
	 run_honours_count());
    step("run: dropped frames are not delivered and not counted",
	 run_dropped_not_counted());
    step("run: no output left ends the run and sets the flag",
	 run_stops_with_no_output());
    step("run: frames put after the count are not ring loss",
	 run_count_then_puts());
    step("run: frames put after no output is left are not ring loss",
	 run_no_output_then_puts());
    step("run: its counts, each sink's and the dissectors' are published",
	 run_publishes());

    dissect_close_all();
    return failures != 0;
}
