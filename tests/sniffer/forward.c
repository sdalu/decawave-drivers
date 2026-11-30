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
 *    one fails and still closes the rest.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-sniffer.sh.
 */

#include <stdbool.h>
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
    unsigned long ring, chip;
    int           closed;
    int           close_result;
};

/* Sinks 0 and 1 are outputs; sink 2 stands for the -v line. */
static const char *names[NSINKS] = { "a", "b", "v" };

static struct rec recs[NSINKS];
static int        order;	/* calls made so far, all sinks */

static int
_write(void *ctx, const struct capture_frame *f, const char *note,
       unsigned long ring, unsigned long chip)
{
    struct rec *r = ctx;

    (void)f;
    r->calls++;
    r->order = ++order;
    r->had_note = (note != NULL);
    snprintf(r->note, sizeof(r->note), "%s", note != NULL ? note : "");
    r->ring = ring;
    r->chip = chip;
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

static void
_reset(void)
{
    memset(recs, 0, sizeof(recs));
    order = 0;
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
    rc = forward_frame(&o, sinks, NSINKS, &f, 0, 0);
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
    rc = forward_frame(&o, sinks, NSINKS, &f, 0, 0);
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
    if (forward_frame(&o, sinks, NSINKS, &f, 0, 0) != FORWARD_DELIVERED)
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
    if (forward_frame(&o, sinks, NSINKS, &f, 0, 0) != FORWARD_DELIVERED)
	return "an accepted frame is not delivered";
    return _all_called(1);
}

static const char *
line_reaches_sinks(void)
{
    struct forward_opts o = { .filter = false, .want_line = true };
    struct capture_frame f = _frame(1);

    _reset();
    forward_frame(&o, sinks, NSINKS, &f, 0, 0);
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
    forward_frame(&o, sinks, NSINKS, &f, 0, 0);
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
    rc = forward_frame(&o, sinks, NSINKS, &f, 0, 0);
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
	rc = forward_frame(&o, sinks, NSINKS, &f, 0, 0);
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
	return REASON("written counts %lu, wanted 1", sinks[0].written);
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
    forward_frame(&o, sinks, NSINKS, &f, 0, 0);
    if (forward_outputs_open(sinks, NSINKS) != 1)
	return "one failed output is not counted out";
    recs[1].result = -5;
    forward_frame(&o, sinks, NSINKS, &f, 0, 0);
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
    forward_frame(&o, sinks, NSINKS, &f, 0, 0);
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
    forward_frame(&o, sinks, NSINKS, &f, 7, 11);
    for (int i = 0; i < NSINKS; i++)
	if ((recs[i].ring != 7) || (recs[i].chip != 11))
	    return REASON("sink %d got ring %lu chip %lu",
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

    dissect_close_all();
    return failures != 0;
}
